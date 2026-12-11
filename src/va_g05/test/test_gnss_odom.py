# -*- coding: utf-8 -*-
"""
Testes da integração do Grupo 07 (GNSS/ESKF 3D, Odometria, CAN direção e Rota) com o G05 + G01:
  * EstadoVeiculo: prioridade ESKF 3D > NovAtel > genérico, curvatura/taxa de viragem pelo CAN, expiração;
  * aviso_saida_faixa: supressão a baixa velocidade (manobras/estacionamento) e deteção de manobra intencional;
  * aviso_colisao e aviso_ultrapassagem: regra dos 2 s adaptativa à velocidade e separação parado vs. em movimento;
  * aviso_faixa: ttc_mudanca_s cresce em autoestrada (v > 10 m/s);
  * leitura_bag.ler_gnss prefere /localizacao/eskf3d sobre /novatel/oem7/fix e /fix;
  * gravação MCAP de AckermannDriveStamped (/can/steering_angle) e PoseStamped (/g07/objetivo).

    python3 -m pytest -q src/va_g05/test/test_gnss_odom.py
"""
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import va_g05  # noqa: F401
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from test_avisos import MONTAGEM, _cena  # noqa: E402
from test_lidar_frontal import _marker_array  # noqa: E402
from va_g05 import (  # noqa: E402
    aviso_colisao,
    aviso_faixa,
    aviso_saida_faixa,
    decisao,
    estado_veiculo,
    gravacao_online,
    leitura_bag,
    lidar_frontal,
    outros_sensores,
)


def _header(sec=100, nsec=0, frame="base_link"):
    return SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nsec), frame_id=frame)


def _odom_msg(vx, vy=0.0, yaw=0.0, x=0.0, y=0.0, sec=100):
    return SimpleNamespace(
        header=_header(sec=sec, frame="enu_local"),
        child_frame_id="base_link",
        pose=SimpleNamespace(
            pose=SimpleNamespace(
                position=SimpleNamespace(x=float(x), y=float(y), z=0.0),
                orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
            ),
            covariance=[0.0] * 36,
        ),
        twist=SimpleNamespace(
            twist=SimpleNamespace(
                linear=SimpleNamespace(x=float(vx), y=float(vy), z=0.0),
                angular=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            ),
            covariance=[0.0] * 36,
        ),
    )


def _steer_msg(graus, sec=100):
    return SimpleNamespace(
        header=_header(sec=sec),
        drive=SimpleNamespace(
            steering_angle=float(math.radians(graus)),
            steering_angle_velocity=0.0, speed=0.0, acceleration=0.0, jerk=0.0,
        ),
    )


def _fix_msg(lat, lon, sigma=0.2, status=0, sec=100):
    return SimpleNamespace(
        header=_header(sec=sec),
        status=SimpleNamespace(status=status, service=1),
        latitude=float(lat), longitude=float(lon), altitude=0.0,
        position_covariance=[sigma ** 2 / 2, 0.0, 0.0, 0.0, sigma ** 2 / 2, 0.0, 0.0, 0.0, 1e6],
        position_covariance_type=2,
    )


# ------------------------------------------------------------------ EstadoVeiculo
def test_estado_veiculo_prioridade_eskf_curvatura_e_expiracao():
    ev = estado_veiculo.EstadoVeiculo(MONTAGEM)
    t0 = 10**18
    # NovAtel bruto + ESKF 3D no mesmo instante: ESKF 3D ganha prioridade
    ev.atualizar_odometria(8.0, 0.0, 0.0, 0.0, 0.0, t0, fonte="novatel")
    ev.atualizar_odometria(10.0, 0.0, 0.2, 1.0, 2.0, t0, fonte="eskf3d")
    ev.atualizar_direcao(math.radians(5.0), t0)
    ev.atualizar_gnss(40.6300, -8.6500, 1.5, t0, fonte="novatel")
    ev.atualizar_gnss(40.6301, -8.6501, 0.19, t0, fonte="eskf3d")

    r = ev.resumo(t0)
    assert r["ativo"] is True
    assert r["fonte_odom"] == "eskf3d" and r["velocidade_m_s"] == 10.0 and r["velocidade_kmh"] == 36.0
    assert r["parado"] is False
    assert r["direcao_graus"] == pytest.approx(5.0, abs=0.1)
    assert r["curvatura_1_m"] > 0 and r["taxa_viragem_rad_s"] > 0
    assert r["gnss"]["fonte"] == "eskf3d" and r["gnss"]["sigma_m"] == 0.19

    # 3 segundos depois sem dados novos: expira
    assert ev.resumo(t0 + 3 * 10**9) == {"ativo": False}


# ------------------------------------------------------------------ saída de faixa (velocidade + CAN)
def test_saida_faixa_suprimida_a_baixa_velocidade_e_manobra_intencional():
    est = SimpleNamespace(_recente=lambda chave, t: (0.95, 0.0) if chave == ("esquerda", "interior") else None)
    aviso = aviso_saida_faixa.AvisoSaida(aviso_saida_faixa.parametros(MONTAGEM), (-0.6, 3.0, 1.5), 3.5)
    p_est = estado_veiculo.parametros(MONTAGEM)
    t0 = 10**18

    # carro a 1 m/s (manobra lenta), perto da linha esquerda (0,2 m), faixa livre -> suprimido para OK
    r_lento = aviso.avaliar(est, t0, mudanca={"esquerda": {"estado": "LIVRE"}},
                            estado_carro={"ativo": True, "velocidade_m_s": 1.0}, p_estado=p_est)
    assert r_lento["esquerda"]["estado"] == "OK" and r_lento["esquerda"]["suprimido"] == "baixa_velocidade"

    # carro a 12 m/s, a virar 6° para a esquerda em direção à linha -> manobra_intencional = True
    # se a faixa estiver OCUPADA, continua perigo = True!
    r_int = aviso.avaliar(est, t0, mudanca={"esquerda": {"estado": "OCUPADA"}},
                          estado_carro={"ativo": True, "velocidade_m_s": 12.0, "direcao_graus": 6.0},
                          p_estado=p_est)
    assert r_int["esquerda"]["estado"] == "PERTO"
    assert r_int["esquerda"]["manobra_intencional"] is True
    assert r_int["esquerda"]["perigo"] is True


# ------------------------------------------------------------------ colisão + ultrapassagem com G01 + G07
def test_colisao_regra_2_segundos_e_obstaculo_parado_vs_em_movimento():
    d = decisao.DecisaoLocal(MONTAGEM)
    t0 = 10**18
    # Carro próprio a 10 m/s; obstáculo parado à frente (x_tras diminui 10 m/s: de 16 m para 11 m)
    r = None
    for i in range(6):
        t_s = i * 0.1
        t_ns = t0 + int(t_s * 1e9)
        d.atualizar_odometria(10.0, 0.0, 0.0, 0.0, 0.0, t_ns, fonte="eskf3d")
        x_tras = 16.0 - 10.0 * t_s
        caixas, _, _ = lidar_frontal.ler_caixas_markers(_marker_array([(x_tras + 2.0, 0.0, 0.8, 4.0, 1.8, 1.5, 0.0, "high")]))
        d.atualizar_lidar_frontal_caixas(caixas, t_ns)
        r = _cena(d, t_ns)
    assert r["estado_veiculo"]["velocidade_m_s"] == 10.0
    assert r["colisao"]["zona"] == "frente" and r["colisao"]["estado"] == "PERIGO"
    assert r["colisao"]["objeto"]["parado"] is True        # v_carro (10) + vx_rel (-10) ≈ 0 -> parado!
    assert r["ultrapassagem"]["obstaculo_frente"]["parado"] is True

    # Sem TTC (obstáculo a acompanhar à mesma velocidade a 12 m): a 10 m/s a regra dos 2 s pede 3+20 = 23 m -> ATENCAO
    col = aviso_colisao.avaliar(
        [{"id": "F1", "classe": "obstaculo", "categoria": "veiculo", "fonte": "lidar_frontal",
          "camara": "lidar_frontal", "x": 12.0, "y": 0.0, "vx_m_s": 0.0, "ttc_s": None}],
        None, d.p_colisao, d.p_faixa, d.grelha.carro,
        estado_carro={"ativo": True, "velocidade_m_s": 10.0}, p_estado=d.p_estado,
    )
    assert col["estado"] == "ATENCAO" and col["zona"] == "frente"
    assert col["objeto"]["parado"] is False                # acompanha a 10 m/s -> em movimento!


def test_faixa_ttc_cresce_em_autoestrada():
    """A 25 m/s (90 km/h), ttc_mudanca_s cresce de 4,0 s para 5,8 s: um carro com TTC 5,0 s já ocupa a faixa."""
    d = decisao.DecisaoLocal(MONTAGEM)
    t0 = 10**18
    r = _cena(d, t0)
    objs = [{"id": 1, "classe": "car", "categoria": "veiculo", "x": -22.0, "y": 3.5, "ttc_s": 5.0}]
    sem_vel = aviso_faixa.avaliar(d.grelha, r["grelha"], d.grelha.veiculos(t0), d.p_faixa, r["faixas"], objs, t0)
    com_vel = aviso_faixa.avaliar(d.grelha, r["grelha"], d.grelha.veiculos(t0), d.p_faixa, r["faixas"], objs, t0,
                                  estado_carro={"ativo": True, "velocidade_m_s": 25.0}, p_estado=d.p_estado)
    assert sem_vel["esquerda"]["estado"] == "LIVRE"
    assert com_vel["esquerda"]["estado"] == "OCUPADA" and com_vel["esquerda"]["aproximacao_rapida"] is True


# ------------------------------------------------------------------ outros_sensores, ler_gnss e MCAP
def test_outros_sensores_g07():
    g07 = outros_sensores.gnss_odom_configurados("")
    assert outros_sensores.TOPICO_G07_FIX in g07
    assert outros_sensores.TOPICO_G07_ODOM in g07
    assert outros_sensores.TOPICO_G07_DIRECAO in g07
    assert outros_sensores.TOPICO_G07_OBJETIVO in g07
    assert outros_sensores.gnss_odom_configurados("nenhum") == {}


def test_gravacao_mcap_g07_eskf_direcao_e_objetivo(tmp_path):
    mcap_ros2 = pytest.importorskip("mcap_ros2")
    from mcap_ros2._dynamic import serialize_dynamic
    assert mcap_ros2 is not None

    topicos = {
        outros_sensores.TOPICO_G07_FIX: "sensor_msgs/msg/NavSatFix",
        outros_sensores.TOPICO_G07_FIX_BRUTO: "sensor_msgs/msg/NavSatFix",
        outros_sensores.TOPICO_G07_DIRECAO: "ackermann_msgs/msg/AckermannDriveStamped",
        outros_sensores.TOPICO_G07_OBJETIVO: "geometry_msgs/msg/PoseStamped",
    }
    bag = tmp_path / "g07_0.mcap"
    g = gravacao_online.GravadorTrechos(bag, ["5"], outros_sensores.canais_para_gravar(topicos))
    g.iniciar_trecho()
    t0 = g.inicio_ns + 1_000_000_000

    ser_fix = serialize_dynamic("sensor_msgs/msg/NavSatFix",
                                outros_sensores.DEFINICAO_NAVSATFIX)["sensor_msgs/msg/NavSatFix"]
    ser_ack = serialize_dynamic("ackermann_msgs/msg/AckermannDriveStamped",
                                outros_sensores.DEFINICAO_ACKERMANN)["ackermann_msgs/msg/AckermannDriveStamped"]
    ser_pose = serialize_dynamic("geometry_msgs/msg/PoseStamped",
                                 outros_sensores.DEFINICAO_POSE_STAMPED)["geometry_msgs/msg/PoseStamped"]

    g.mensagem(outros_sensores.chave(outros_sensores.TOPICO_G07_FIX_BRUTO), ser_fix(_fix_msg(40.60, -8.60)), t0)
    g.mensagem(outros_sensores.chave(outros_sensores.TOPICO_G07_FIX), ser_fix(_fix_msg(40.631, -8.651)), t0)
    g.mensagem(outros_sensores.chave(outros_sensores.TOPICO_G07_DIRECAO), ser_ack(_steer_msg(7.5)), t0)
    pose_msg = SimpleNamespace(
        header=_header(),
        pose=SimpleNamespace(position=SimpleNamespace(x=25.0, y=1.2, z=0.0),
                             orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)),
    )
    g.mensagem(outros_sensores.chave(outros_sensores.TOPICO_G07_OBJETIVO), ser_pose(pose_msg), t0)
    g.imagem("5", gravacao_online.cdr_imagem_comprimida(
        t0 // 10**9, t0 % 10**9, "camara5", gravacao_online.FORMATO_JPEG, b"\xff\xd8\xff\xd9"))
    g.fechar()

    # ler_gnss dá prioridade ao /localizacao/eskf3d (40.631) sobre /novatel/oem7/fix (40.60)
    pos = leitura_bag.ler_gnss(bag)
    assert len(pos) == 1 and pos[0][1] == pytest.approx(40.631)

    msgs_dir = list(leitura_bag.ler_mensagens(bag, [outros_sensores.TOPICO_G07_DIRECAO], True))
    assert len(msgs_dir) == 1
    ang, _ = estado_veiculo.ler_direcao(msgs_dir[0].ros_msg)
    assert math.degrees(ang) == pytest.approx(7.5, abs=0.01)
