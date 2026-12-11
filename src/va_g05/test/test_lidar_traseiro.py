# -*- coding: utf-8 -*-
"""
Testes da integração do LiDAR traseiro do G04 (VA-2026-2027/G04_LiDAR_Traseiro) com o G05:
  * leitura de PointCloud2 (NumPy puro) e do JSON /percecao/classificacao do G04;
  * transformação base_footprint (G04) -> base_link (G05, offset_x = +1,2375 m por omissão);
  * seguimento temporal dos objetos do LiDAR (velocidade relativa e TTC medido);
  * fusão objeto a objeto com as câmaras (incluindo desduplicação das duas câmaras);
  * camada do LiDAR na grelha local e impacto nos avisos de mudança de faixa e colisão;
  * expiração de dados antigos do LiDAR e gravação/leitura dos tópicos em MCAP.

    python3 -m pytest -q src/va_g05/test/test_lidar_traseiro.py
"""
import json
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import va_g05  # noqa: F401
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from test_avisos import ALTURA, K, LARGURA, MONTAGEM, UU, VV  # noqa: E402
from va_g05 import decisao, gravacao_online, leitura_bag, lidar_traseiro, outros_sensores  # noqa: E402


def _cloud_msg(pontos, bigendian=False):
    """Cria uma mensagem compatível com sensor_msgs/PointCloud2 (x, y, z float32 + ring uint16)."""
    endian = ">" if bigendian else "<"
    buf = bytearray()
    for x, y, z in pontos:
        buf.extend(struct.pack(endian + "fffH2x", float(x), float(y), float(z), 3))
    fields = [
        SimpleNamespace(name="x", offset=0, datatype=7, count=1),
        SimpleNamespace(name="y", offset=4, datatype=7, count=1),
        SimpleNamespace(name="z", offset=8, datatype=7, count=1),
        SimpleNamespace(name="ring", offset=12, datatype=4, count=1),
    ]
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=500), frame_id="base_footprint"),
        height=1, width=len(pontos), fields=fields, is_bigendian=bigendian,
        point_step=16, row_step=16 * len(pontos), data=bytes(buf), is_dense=False,
    )


def _json_g04(objetos, sec=1_000_000_000, nanosec=0):
    return json.dumps({
        "frame": "base_footprint",
        "stamp": {"sec": sec, "nanosec": nanosec},
        "objetos": objetos,
    })


def _obj_g04(cx, cy, dx=4.0, dy=1.8, h=1.5, yaw=0.0, classe="veiculo", ident=0):
    return {
        "id": ident, "classe": classe,
        "centroide": [cx, cy, h / 2.0],
        "centro_caixa": [cx, cy, h / 2.0],
        "yaw": yaw, "dimensoes": [dx, dy, h],
        "distancia_min": float(np.hypot(cx, cy)), "n_pontos": 45,
    }


def _cena_sem_veiculos(d, t_ns):
    """Câmaras a ver estrada limpa (sem veículos no YOLO), para isolar o contributo do LiDAR."""
    res = None
    for cam in ("5", "8"):
        geo = d.grelha.geometria(cam, K)[0]
        x, y, ok = geo.pixel_para_chao(UU, VV)
        estrada = ok & (np.abs(y) < 5.25)
        res = d.atualizar(cam, K, LARGURA, ALTURA, t_ns, estrada, [], [])
    return res


# ------------------------------------------------------------------ leitura e transformação
@pytest.mark.parametrize("bigendian", [False, True])
def test_ler_pointcloud2_xyz_filtra_nan(bigendian):
    msg = _cloud_msg([(-5.0, 1.5, 0.2), (float("nan"), 0.0, 0.0), (-8.0, -3.5, 1.0)], bigendian=bigendian)
    pts = lidar_traseiro.ler_pointcloud2_xyz(msg)
    assert pts.shape == (2, 3) and pts.dtype == np.float32
    assert np.allclose(pts[0], [-5.0, 1.5, 0.2])
    assert np.allclose(pts[1], [-8.0, -3.5, 1.0])


def test_ler_classificacao_e_transformar_base_footprint_para_base_link():
    texto = _json_g04([_obj_g04(-10.0, 3.5, dx=4.0, dy=1.8, yaw=0.0)], sec=123, nanosec=456)
    objs, frame, t_ns = lidar_traseiro.ler_classificacao_json(texto)
    assert frame == "base_footprint" and t_ns == 123_000_000_456
    assert len(objs) == 1 and objs[0]["classe"] == "car" and objs[0]["categoria"] == "veiculo"

    p = lidar_traseiro.parametros(MONTAGEM)
    assert p["offset_x"] == pytest.approx(1.2375)
    t_objs = lidar_traseiro.transformar_objetos(objs, p)
    # centro em x = -10 + 1.2375 = -8.7625; frente da caixa (dx=4) = -6.7625
    assert t_objs[0]["cx"] == pytest.approx(-8.7625, abs=1e-3)
    assert t_objs[0]["x"] == pytest.approx(-6.7625, abs=1e-3)
    assert t_objs[0]["y"] == pytest.approx(3.5, abs=1e-3)


def test_transformar_pontos_com_rotacao():
    p = {"offset_x": 1.0, "offset_y": 0.0, "offset_z": 0.0, "offset_yaw_graus": 90.0}
    pts = lidar_traseiro.transformar_pontos(np.array([[2.0, 0.0, 0.5]]), p)
    assert np.allclose(pts[0], [1.0, 2.0], atol=1e-5)


# ------------------------------------------------------------------ seguimento e TTC medido
def test_seguidor_lidar_ttc_medido():
    p = lidar_traseiro.parametros(MONTAGEM)
    seg = lidar_traseiro.SeguidorLidar(p, carro=(-0.6, 3.0, 1.5))
    # Veículo atrás a aproximar-se a 10 m/s: x_frente passa de -20 m para -15 m em 0,5 s
    ult = None
    for i in range(6):
        t_s = i * 0.1
        t_ns = 10**18 + int(t_s * 1e9)
        x_frente = -20.0 + 10.0 * t_s
        brutos, _, _ = lidar_traseiro.ler_classificacao_json(
            _json_g04([_obj_g04(x_frente - 2.0 - p["offset_x"], 0.0, dx=4.0)]))
        obj = lidar_traseiro.transformar_objetos(brutos, p)
        ult = seg.atualizar(obj, t_ns)
    assert len(ult) == 1
    assert ult[0]["vx_m_s"] == pytest.approx(10.0, abs=0.2)
    # em t = 0.5 s: x_frente = -15.0, carro_tras = -0.6 -> dist = 14.4 m, v = 10 m/s -> TTC = 1.44 s
    assert ult[0]["ttc_s"] == pytest.approx(1.44, abs=0.1)


def test_seguidor_lidar_afastamento_sem_ttc():
    p = lidar_traseiro.parametros(MONTAGEM)
    seg = lidar_traseiro.SeguidorLidar(p, carro=(-0.6, 3.0, 1.5))
    ult = None
    for i in range(5):
        t_s = i * 0.1
        t_ns = 10**18 + int(t_s * 1e9)
        x_frente = -10.0 - 5.0 * t_s
        brutos, _, _ = lidar_traseiro.ler_classificacao_json(
            _json_g04([_obj_g04(x_frente - 2.0 - p["offset_x"], 0.0, dx=4.0)]))
        obj = lidar_traseiro.transformar_objetos(brutos, p)
        ult = seg.atualizar(obj, t_ns)
    assert ult[0]["vx_m_s"] == pytest.approx(-5.0, abs=0.2)
    assert ult[0]["ttc_s"] is None


# ------------------------------------------------------------------ fusão câmaras + LiDAR
def test_fusao_associa_e_desduplica_duas_camaras():
    cam_objs = [
        {"id": 1, "classe": "truck", "categoria": "veiculo", "camara": "5", "x": -11.5, "y": 0.4,
         "ttc_s": 3.5, "caixa": [0, 0, 50, 50], "stamp_ns": 100},
        {"id": 2, "classe": "car", "categoria": "veiculo", "camara": "8", "x": -12.2, "y": -0.3,
         "ttc_s": 4.2, "caixa": [10, 10, 60, 60], "stamp_ns": 100},
        {"id": 3, "classe": "car", "categoria": "veiculo", "camara": "5", "x": -18.0, "y": 3.5,
         "ttc_s": None, "caixa": [5, 5, 30, 30], "stamp_ns": 100},
    ]
    lidar_objs = [
        {"id": "L1", "classe": "car", "classe_lidar": "veiculo", "categoria": "veiculo", "fonte": "lidar",
         "camara": "lidar_traseiro", "x": -11.0, "y": 0.1, "cx": -13.0, "cy": 0.1, "yaw": 0.0,
         "dimensoes": [4.0, 2.0, 2.2], "distancia_min": 11.0, "vx_m_s": 8.0, "vy_m_s": 0.0,
         "ttc_s": 1.3, "n": 5, "confirmado": True, "stamp_ns": 100},
        {"id": "L2", "classe": "person", "classe_lidar": "peao", "categoria": "peao", "fonte": "lidar",
         "camara": "lidar_traseiro", "x": -4.0, "y": -3.2, "cx": -4.3, "cy": -3.2, "yaw": 0.0,
         "dimensoes": [0.6, 0.5, 1.7], "distancia_min": 5.0, "vx_m_s": None, "vy_m_s": None,
         "ttc_s": None, "n": 3, "confirmado": True, "stamp_ns": 100},
        # falso positivo isolado (1 frame, sem câmara associada): filtrado
        {"id": "L3", "classe": "car", "classe_lidar": "veiculo", "categoria": "veiculo", "fonte": "lidar",
         "camara": "lidar_traseiro", "x": -9.0, "y": -3.5, "cx": -11.0, "cy": -3.5, "yaw": 0.0,
         "dimensoes": [3.5, 1.8, 1.5], "distancia_min": 9.6, "vx_m_s": None, "vy_m_s": None,
         "ttc_s": None, "n": 1, "confirmado": False, "stamp_ns": 100},
    ]
    fundidos = lidar_traseiro.fundir_objetos(cam_objs, lidar_objs)
    # 2 câmaras no mesmo carro atrás -> fundidas num único objeto camara+lidar; + 1 só câmara + 1 só LiDAR
    # confirmado (L2); L3 (n=1 sem câmara) é ignorado -> 3 objetos
    assert len(fundidos) == 3
    por_fonte = {o["fonte"]: o for o in fundidos}
    assert set(por_fonte) == {"camara+lidar", "camara", "lidar"}
    assert por_fonte["lidar"]["id"] == "L2"
    comb = por_fonte["camara+lidar"]
    assert comb["classe"] == "truck"                 # preserva classe detalhada da câmara mais próxima
    assert comb["x"] == -11.0 and comb["ttc_s"] == 1.3 and comb["vx_m_s"] == 8.0


def test_fusao_confirma_lidar_no_primeiro_frame_quando_camara_ve():
    """No 1.º frame (n=1, confirmado=False), se uma câmara também vê o objeto, a fusão confirma-o logo."""
    cam_objs = [{"id": 1, "classe": "car", "categoria": "veiculo", "camara": "5", "x": -9.5, "y": 3.4,
                 "ttc_s": 2.5, "caixa": [0, 0, 50, 50], "stamp_ns": 100}]
    lidar_objs = [{"id": "L1", "classe": "car", "classe_lidar": "veiculo", "categoria": "veiculo",
                   "fonte": "lidar", "camara": "lidar_traseiro", "x": -9.0, "y": 3.5, "cx": -11.0, "cy": 3.5,
                   "yaw": 0.0, "dimensoes": [4.0, 1.8, 1.5], "distancia_min": 9.6, "vx_m_s": None,
                   "vy_m_s": None, "ttc_s": None, "n": 1, "confirmado": False, "stamp_ns": 100}]
    fundidos = lidar_traseiro.fundir_objetos(cam_objs, lidar_objs)
    assert len(fundidos) == 1
    assert fundidos[0]["fonte"] == "camara+lidar" and fundidos[0]["confirmado"] is True
    assert fundidos[0]["x"] == -9.0 and fundidos[0]["ttc_s"] == 2.5   # sem vx ainda: mantém TTC visual
    assert len(lidar_traseiro.objetos_para_grelha(lidar_objs, cam_objs)) == 1
    assert len(lidar_traseiro.objetos_para_grelha(lidar_objs, [])) == 0


def test_falso_positivo_isolado_lidar_nao_ocupa_faixa():
    """Um objeto só-LiDAR que aparece apenas 1 ou 2 frames (< min_frames_confirmacao=3) não põe a faixa
    OCUPADA quando as câmaras a veem livre; ao 3.º frame consecutivo já é confirmado."""
    d = decisao.DecisaoLocal(MONTAGEM)
    off = d.p_lidar["offset_x"]
    t0 = 10**18
    for i in range(3):
        t_ns = t0 + int(i * 0.1e9)
        objs, _, _ = lidar_traseiro.ler_classificacao_json(_json_g04([_obj_g04(-7.0 - off, 3.5, dx=4.0, dy=1.8)]))
        d.atualizar_lidar_objetos(objs, t_ns)
        r = _cena_sem_veiculos(d, t_ns)
        if i < 2:
            assert r["faixa"]["esquerda"]["estado"] == "LIVRE"
        else:
            assert r["faixa"]["esquerda"]["estado"] == "OCUPADA"


# ------------------------------------------------------------------ DecisaoLocal: grelha + avisos
def test_decisao_lidar_ocupa_faixa_e_avisa_colisao():
    """Sem objetos nas câmaras, o LiDAR traseiro marca a faixa esquerda OCUPADA e dispara PERIGO atrás."""
    d = decisao.DecisaoLocal(MONTAGEM)
    off = d.p_lidar["offset_x"]
    t0 = 10**18
    r = None
    for i in range(6):
        t_s = i * 0.1
        t_ns = t0 + int(t_s * 1e9)
        # 1) carro parado no ângulo morto à esquerda (x_frente = -5 m, y = +3.5 m)
        # 2) carro diretamente atrás a aproximar-se a 10 m/s (x_frente de -16 para -11 m)
        x_atras = -16.0 + 10.0 * t_s
        objs, _, _ = lidar_traseiro.ler_classificacao_json(_json_g04([
            _obj_g04(-7.0 - off, 3.5, dx=4.0, dy=1.8, ident=0),
            _obj_g04(x_atras - 2.0 - off, 0.0, dx=4.0, dy=1.8, ident=1),
        ]))
        d.atualizar_lidar_objetos(objs, t_ns)
        d.atualizar_lidar_estrada(np.array([[-3.0 - off, 0.0, 0.0], [-5.0 - off, 0.0, 0.0]]), t_ns)
        r = _cena_sem_veiculos(d, t_ns)

    assert r["grelha"].dtype == np.int8 and set(np.unique(r["grelha"])) <= {-1, 0, 100}
    assert r["faixa"]["esquerda"]["estado"] == "OCUPADA"
    assert r["faixa"]["esquerda"]["angulo_morto"] is True
    assert r["colisao"]["estado"] == "PERIGO"
    assert r["colisao"]["zona"] == "atras"
    assert r["colisao"]["objeto"]["fonte"] == "lidar"
    assert r["colisao"]["objeto"]["ttc_s"] < 1.5

    # 3 segundos depois sem mensagens novas do LiDAR: camada expira e volta a LIVRE
    r_depois = _cena_sem_veiculos(d, t0 + 4 * 10**9)
    assert r_depois["faixa"]["esquerda"]["estado"] == "LIVRE"
    assert r_depois["colisao"]["estado"] == "LIVRE"


# ------------------------------------------------------------------ outros_sensores e gravação MCAP
def test_outros_sensores_lidar_configurados():
    assert set(outros_sensores.lidar_configurados("")) == {
        "/percecao/classificacao", "/percecao/obstaculos", "/percecao/estrada"}
    assert outros_sensores.lidar_configurados("nenhum") == {}
    todos = outros_sensores.todos_configurados("", "")
    assert "/fix" in todos and "/percecao/classificacao" in todos and "/percecao/obstaculos" in todos


def test_gravacao_mcap_lidar_classificacao_e_nuvem(tmp_path):
    mcap_ros2 = pytest.importorskip("mcap_ros2")
    from mcap_ros2._dynamic import serialize_dynamic
    assert mcap_ros2 is not None

    topicos = {
        outros_sensores.TOPICO_LIDAR_CLASSIFICACAO: "std_msgs/msg/String",
        outros_sensores.TOPICO_LIDAR_OBSTACULOS: "sensor_msgs/msg/PointCloud2",
    }
    bag = tmp_path / "lidar_0.mcap"
    g = gravacao_online.GravadorTrechos(bag, ["5"], outros_sensores.canais_para_gravar(topicos))
    g.iniciar_trecho()
    t0 = g.inicio_ns + 1_000_000_000

    ser_pc2 = serialize_dynamic("sensor_msgs/msg/PointCloud2",
                                outros_sensores.DEFINICAO_POINTCLOUD2)["sensor_msgs/msg/PointCloud2"]
    g.mensagem(outros_sensores.chave(outros_sensores.TOPICO_LIDAR_CLASSIFICACAO),
               gravacao_online.cdr_string(_json_g04([_obj_g04(-8.0, 3.5)])), t0)
    g.mensagem(outros_sensores.chave(outros_sensores.TOPICO_LIDAR_OBSTACULOS),
               ser_pc2(_cloud_msg([(-8.0, 3.5, 0.5)])), t0)
    g.imagem("5", gravacao_online.cdr_imagem_comprimida(
        t0 // 10**9, t0 % 10**9, "camara5", gravacao_online.FORMATO_JPEG, b"\xff\xd8\xff\xd9"))
    g.fechar()

    tipos = leitura_bag.tipos_do_bag(bag)
    assert tipos[outros_sensores.TOPICO_LIDAR_CLASSIFICACAO] == "std_msgs/msg/String"
    assert tipos[outros_sensores.TOPICO_LIDAR_OBSTACULOS] == "sensor_msgs/msg/PointCloud2"

    msgs_obs = list(leitura_bag.ler_mensagens(bag, [outros_sensores.TOPICO_LIDAR_OBSTACULOS], True))
    assert len(msgs_obs) == 1
    pts = lidar_traseiro.ler_pointcloud2_xyz(msgs_obs[0].ros_msg)
    assert pts.shape == (1, 3) and np.allclose(pts[0], [-8.0, 3.5, 0.5])
