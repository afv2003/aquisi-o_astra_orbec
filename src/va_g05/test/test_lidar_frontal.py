# -*- coding: utf-8 -*-
"""
Testes da integração do LiDAR 3D frontal do G01 (VA-2026-2027/G01_LiDAR_3D_Frontal) com as câmaras laterais
do G05 para ultrapassagens:
  * leitura de PointCloud2 (NumPy puro) e MarkerArray (/g01/caixas_obstaculos e /g01/limites_estrada);
  * seguimento temporal frontal (velocidade relativa, TTC medido e filtro min_frames_confirmacao);
  * grelha local com cobertura frontal (x até +20 m) e traseira (-30 m);
  * colisão frontal (zona 'frente');
  * decisão combinada de ultrapassagem (aviso_ultrapassagem.py): NAO_PRECISA, PODE_ULTRAPASSAR,
    BLOQUEADA_FRENTE, BLOQUEADA_ATRAS, NAO_PODE_LINHA e expiração sem G01;
  * gravação e leitura em MCAP de PointCloud2 e MarkerArray (outros_sensores.py).

    python3 -m pytest -q src/va_g05/test/test_lidar_frontal.py
"""
import math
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

from test_avisos import ALTURA, K, LARGURA, MONTAGEM, _cena  # noqa: E402
from va_g05 import (  # noqa: E402
    aviso_ultrapassagem,
    decisao,
    gravacao_online,
    leitura_bag,
    lidar_frontal,
    outros_sensores,
)


def _cloud_msg(pontos, bigendian=False):
    endian = ">" if bigendian else "<"
    buf = bytearray()
    for x, y, z in pontos:
        buf.extend(struct.pack(endian + "fff", float(x), float(y), float(z)))
    fields = [
        SimpleNamespace(name="x", offset=0, datatype=7, count=1),
        SimpleNamespace(name="y", offset=4, datatype=7, count=1),
        SimpleNamespace(name="z", offset=8, datatype=7, count=1),
    ]
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=500), frame_id="base_link"),
        height=1, width=len(pontos), fields=fields, is_bigendian=bigendian,
        point_step=12, row_step=12 * len(pontos), data=bytes(buf), is_dense=True,
    )


def _marker_cube(cx, cy, cz=0.8, dx=4.0, dy=1.8, dz=1.5, yaw=0.0, ameaca="high", ident=0, sec=100, nsec=0):
    cores = {
        "high": (1.0, 0.15, 0.15, 0.55),
        "medium": (1.0, 0.55, 0.10, 0.50),
        "low": (0.55, 0.55, 0.55, 0.35),
    }
    r, g, b, a = cores[ameaca]
    hdr = SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nsec), frame_id="base_link")
    return SimpleNamespace(
        header=hdr, ns="obstacles", id=ident, type=1, action=0,
        pose=SimpleNamespace(
            position=SimpleNamespace(x=float(cx), y=float(cy), z=float(cz)),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)),
        ),
        scale=SimpleNamespace(x=float(dx), y=float(dy), z=float(dz)),
        color=SimpleNamespace(r=r, g=g, b=b, a=a),
        lifetime=SimpleNamespace(sec=0, nanosec=0),
        frame_locked=False, points=[], colors=[],
        texture_resource="",
        texture=SimpleNamespace(header=hdr, format="", data=b""),
        uv_coordinates=[], text="", mesh_resource="",
        mesh_file=SimpleNamespace(filename="", data=b""),
        mesh_use_embedded_materials=False,
    )


def _marker_array(caixas_specs, sec=100, nsec=0):
    hdr = SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nsec), frame_id="base_link")
    clear = SimpleNamespace(
        header=hdr, ns="", id=0, type=0, action=3,
        pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                             orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)),
        scale=SimpleNamespace(x=1.0, y=1.0, z=1.0),
        color=SimpleNamespace(r=0.0, g=0.0, b=0.0, a=0.0),
        lifetime=SimpleNamespace(sec=0, nanosec=0),
        frame_locked=False, points=[], colors=[],
        texture_resource="",
        texture=SimpleNamespace(header=hdr, format="", data=b""),
        uv_coordinates=[], text="", mesh_resource="",
        mesh_file=SimpleNamespace(filename="", data=b""),
        mesh_use_embedded_materials=False,
    )
    return SimpleNamespace(markers=[clear] + [_marker_cube(*s, ident=i, sec=sec, nsec=nsec)
                                              for i, s in enumerate(caixas_specs)])


# ------------------------------------------------------------------ leitura PointCloud2 e MarkerArray
@pytest.mark.parametrize("bigendian", [False, True])
def test_ler_pointcloud2_xyz(bigendian):
    msg = _cloud_msg([(8.0, 0.2, 0.5), (float("nan"), 0.0, 0.0), (12.0, 3.5, 1.0)], bigendian=bigendian)
    pts = lidar_frontal.ler_pointcloud2_xyz(msg)
    assert pts.shape == (2, 3) and pts.dtype == np.float32
    assert np.allclose(pts[0], [8.0, 0.2, 0.5])
    assert np.allclose(pts[1], [12.0, 3.5, 1.0])


def test_ler_caixas_e_limites_g01():
    msg = _marker_array([(10.0, 0.0, 0.8, 4.0, 1.8, 1.5, 0.0, "high"),
                         (9.0, 5.5, 0.9, 6.0, 0.5, 1.5, 0.0, "low")], sec=42, nsec=100)
    caixas, frame, t_ns = lidar_frontal.ler_caixas_markers(msg)
    assert frame == "base_link" and t_ns == 42_000_000_100
    assert len(caixas) == 2
    assert caixas[0]["ameaca"] == "high" and caixas[1]["ameaca"] == "low"
    t_caixas = lidar_frontal.transformar_caixas(caixas, lidar_frontal.parametros(MONTAGEM))
    assert t_caixas[0]["x"] == pytest.approx(8.0, abs=1e-3)     # centro 10 - dx/2 = 8 m à frente

    hdr = SimpleNamespace(stamp=SimpleNamespace(sec=42, nanosec=100), frame_id="base_link")
    lim_msg = SimpleNamespace(markers=[SimpleNamespace(
        header=hdr, ns="road_center", id=2, type=4, action=0,
        points=[SimpleNamespace(x=2.0, y=0.0, z=0.0), SimpleNamespace(x=12.0, y=0.5, z=0.0)],
    )])
    res = lidar_frontal.ler_centro_estrada_markers(lim_msg)
    assert res is not None and res[0] == [2.0, 12.0] and res[1] == [0.0, 0.5]


# ------------------------------------------------------------------ seguimento frontal e TTC medido
def test_seguidor_frontal_ttc_e_confirmacao():
    p = lidar_frontal.parametros(MONTAGEM)
    seg = lidar_frontal.SeguidorLidarFrontal(p, carro=(-0.6, 3.0, 1.5))
    ult = None
    for i in range(6):
        t_s = i * 0.1
        t_ns = 10**18 + int(t_s * 1e9)
        # veículo à frente a aproximar-se a 10 m/s: x_tras passa de 15 m para 10 m em 0,5 s
        x_tras = 15.0 - 10.0 * t_s
        caixas, _, _ = lidar_frontal.ler_caixas_markers(_marker_array([(x_tras + 2.0, 0.0, 0.8, 4.0, 1.8, 1.5, 0.0, "high")]))
        ult = seg.atualizar(lidar_frontal.transformar_caixas(caixas, p), t_ns)
        if i == 0:
            assert ult[0]["confirmado"] is False       # 1.º frame ainda não confirmado (min_frames=2)
        else:
            assert ult[0]["confirmado"] is True
    assert ult[0]["vx_m_s"] == pytest.approx(-10.0, abs=0.2)
    # em t = 0.5 s: x_tras = 10.0, carro_frente = 3.0 -> dist = 7.0 m, vel = 10 m/s -> TTC = 0.7 s
    assert ult[0]["ttc_s"] == pytest.approx(0.7, abs=0.1)


# ------------------------------------------------------------------ decisão de ultrapassagem (G01 + G05)
def _passo_conjunto(d, t_ns, caixas_g01=(), veiculos_atras=(), pintura=None, estrada_frente=True):
    if estrada_frente:
        pts_e = np.array([[x, y, 0.0] for x in (4.0, 8.0, 12.0) for y in (-3.5, 0.0, 3.5)], dtype=np.float32)
        d.atualizar_lidar_frontal_estrada(pts_e, t_ns)
    caixas, _, _ = lidar_frontal.ler_caixas_markers(_marker_array(caixas_g01))
    d.atualizar_lidar_frontal_caixas(caixas, t_ns)
    return _cena(d, t_ns, veiculos=veiculos_atras, pintura=pintura)


def test_ultrapassagem_via_livre_a_frente():
    d = decisao.DecisaoLocal(MONTAGEM)
    r = None
    for i in range(3):
        r = _passo_conjunto(d, 10**18 + int(i * 0.1e9), caixas_g01=[])
    assert r["ultrapassagem"]["lidar_ativo"] is True
    assert r["ultrapassagem"]["estado"] == "NAO_PRECISA"
    # grelha frontal preenchida pelo /g01/estrada (x = 12 m é > 10 m antigo)
    ii, jj = d.grelha.celulas(12.0, 0.0)
    assert r["grelha"][int(ii), int(jj)] == 0


def test_ultrapassagem_pode_ultrapassar_com_linha_tracejada():
    """Obstáculo à frente (G01), faixa esquerda livre à frente (G01) e atrás (G05), linha tracejada -> PODE."""
    d = decisao.DecisaoLocal(MONTAGEM)
    r = None
    for i in range(4):
        r = _passo_conjunto(
            d, 10**18 + int(i * 0.2e9),
            caixas_g01=[(11.0, 0.0, 0.8, 4.0, 1.8, 1.5, 0.0, "high")],   # x_tras = 9 m à frente na própria faixa
            veiculos_atras=[],
            pintura={"esquerda": "tracejada", "direita": "continua"},
        )
    u = r["ultrapassagem"]
    assert u["estado"] == "PODE_ULTRAPASSAR"
    assert u["lado_sugerido"] == "esquerda"
    assert u["esquerda"]["linha_confirmada"] is True
    assert u["obstaculo_frente"]["distancia_m"] == pytest.approx(6.0, abs=0.2)
    assert "PODE ULTRAPASSAR" in aviso_ultrapassagem.texto(u)


def test_ultrapassagem_bloqueada_atras_pelas_camaras_g05():
    """Obstáculo à frente (G01), mas carro na faixa esquerda atrás (G05) -> BLOQUEADA_ATRAS."""
    d = decisao.DecisaoLocal(MONTAGEM)
    r = None
    for i in range(3):
        r = _passo_conjunto(
            d, 10**18 + int(i * 0.1e9),
            caixas_g01=[(11.0, 0.0, 0.8, 4.0, 1.8, 1.5, 0.0, "high")],
            veiculos_atras=[(-6.0, 3.5)],
            pintura={"esquerda": "tracejada"},
        )
    assert r["ultrapassagem"]["esquerda"]["estado"] == "BLOQUEADA_ATRAS"
    assert r["faixa"]["esquerda"]["estado"] == "OCUPADA"


def test_ultrapassagem_bloqueada_a_frente_pelo_g01():
    """Obstáculo à frente na nossa faixa E outro na faixa esquerda à frente (G01) -> BLOQUEADA_FRENTE."""
    d = decisao.DecisaoLocal(MONTAGEM)
    r = None
    for i in range(3):
        r = _passo_conjunto(
            d, 10**18 + int(i * 0.1e9),
            caixas_g01=[
                (11.0, 0.0, 0.8, 4.0, 1.8, 1.5, 0.0, "high"),
                (12.0, 3.5, 0.8, 4.0, 1.8, 1.5, 0.0, "high"),
            ],
            veiculos_atras=[],
        )
    assert r["ultrapassagem"]["esquerda"]["estado"] == "BLOQUEADA_FRENTE"
    assert r["ultrapassagem"]["esquerda"]["frente_livre"] is False


def test_ultrapassagem_bloqueada_por_linha_continua_g05():
    """Obstáculo à frente (G01) e faixa livre, mas linha esquerda contínua (G05) -> NAO_PODE_LINHA."""
    d = decisao.DecisaoLocal(MONTAGEM)
    r = None
    for i in range(4):
        r = _passo_conjunto(
            d, 10**18 + int(i * 0.2e9),
            caixas_g01=[(11.0, 0.0, 0.8, 4.0, 1.8, 1.5, 0.0, "high")],
            veiculos_atras=[],
            pintura={"esquerda": "continua"},
        )
    assert r["ultrapassagem"]["esquerda"]["estado"] == "NAO_PODE_LINHA"


def test_colisao_frontal_e_expiracao_g01():
    """Obstáculo à frente a aproximar-se depressa dispara PERIGO na zona 'frente'; sem dados expira."""
    d = decisao.DecisaoLocal(MONTAGEM)
    t0 = 10**18
    r = None
    for i in range(6):
        t_s = i * 0.1
        t_ns = t0 + int(t_s * 1e9)
        x_tras = 14.0 - 10.0 * t_s
        r = _passo_conjunto(d, t_ns, caixas_g01=[(x_tras + 2.0, 0.0, 0.8, 4.0, 1.8, 1.5, 0.0, "high")])
    assert r["colisao"]["estado"] == "PERIGO"
    assert r["colisao"]["zona"] == "frente"
    assert r["colisao"]["objeto"]["fonte"] == "lidar_frontal"
    assert r["colisao"]["objeto"]["ttc_s"] < 1.5

    # 3 s depois sem mensagens novas do G01: camada expira e volta ao comportamento só-câmaras
    r_depois = _cena(d, t0 + 4 * 10**9)
    assert r_depois["ultrapassagem"]["lidar_ativo"] is False
    assert r_depois["colisao"]["estado"] == "LIVRE"


# ------------------------------------------------------------------ outros_sensores e gravação MCAP
def test_outros_sensores_lidar_frontal():
    assert set(outros_sensores.lidar_frontal_configurados("")) == {
        "/g01/estrada", "/g01/obstaculos", "/g01/caixas_obstaculos", "/g01/limites_estrada", "/g01/estado"}
    assert outros_sensores.lidar_frontal_configurados("nenhum") == {}
    todos = outros_sensores.todos_configurados("", "")
    assert "/fix" in todos and "/g01/caixas_obstaculos" in todos and "/g01/obstaculos" in todos


def test_gravacao_mcap_g01_nuvem_e_markers(tmp_path):
    mcap_ros2 = pytest.importorskip("mcap_ros2")
    from mcap_ros2._dynamic import serialize_dynamic
    assert mcap_ros2 is not None

    topicos = {
        outros_sensores.TOPICO_LIDAR_FRONTAL_OBSTACULOS: "sensor_msgs/msg/PointCloud2",
        outros_sensores.TOPICO_LIDAR_FRONTAL_CAIXAS: "visualization_msgs/msg/MarkerArray",
    }
    bag = tmp_path / "g01_0.mcap"
    g = gravacao_online.GravadorTrechos(bag, ["5"], outros_sensores.canais_para_gravar(topicos))
    g.iniciar_trecho()
    t0 = g.inicio_ns + 1_000_000_000

    ser_pc2 = serialize_dynamic("sensor_msgs/msg/PointCloud2",
                                outros_sensores.DEFINICAO_POINTCLOUD2)["sensor_msgs/msg/PointCloud2"]
    ser_ma = serialize_dynamic("visualization_msgs/msg/MarkerArray",
                               outros_sensores.DEFINICAO_MARKER_ARRAY)["visualization_msgs/msg/MarkerArray"]
    g.mensagem(outros_sensores.chave(outros_sensores.TOPICO_LIDAR_FRONTAL_OBSTACULOS),
               ser_pc2(_cloud_msg([(10.0, 0.0, 0.8)])), t0)
    g.mensagem(outros_sensores.chave(outros_sensores.TOPICO_LIDAR_FRONTAL_CAIXAS),
               ser_ma(_marker_array([(10.0, 0.0, 0.8, 4.0, 1.8, 1.5, 0.0, "high")])), t0)
    g.imagem("5", gravacao_online.cdr_imagem_comprimida(
        t0 // 10**9, t0 % 10**9, "camara5", gravacao_online.FORMATO_JPEG, b"\xff\xd8\xff\xd9"))
    g.fechar()

    tipos = leitura_bag.tipos_do_bag(bag)
    assert tipos[outros_sensores.TOPICO_LIDAR_FRONTAL_OBSTACULOS] == "sensor_msgs/msg/PointCloud2"
    assert tipos[outros_sensores.TOPICO_LIDAR_FRONTAL_CAIXAS] == "visualization_msgs/msg/MarkerArray"

    msgs_ma = list(leitura_bag.ler_mensagens(bag, [outros_sensores.TOPICO_LIDAR_FRONTAL_CAIXAS], True))
    assert len(msgs_ma) == 1
    caixas, frame, _ = lidar_frontal.ler_caixas_markers(msgs_ma[0].ros_msg)
    assert frame == "base_link" and len(caixas) == 1 and caixas[0]["ameaca"] == "high"
