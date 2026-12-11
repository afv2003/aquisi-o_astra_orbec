# -*- coding: utf-8 -*-
"""
estado_veiculo.py - Estado cinemático e localização do carro a partir do G07 (GNSS/ESKF 3D, Odometria, CAN).

Consome os tópicos publicados pelo Grupo 07 (VA-2026-2027/G7-GNSS-e-Odometry, branch prod), sem depender
do ROS em runtime (corre igual no online Docker, no offline venv e nos testes unitários):
  * /localizacao/eskf3d/odom  (nav_msgs/Odometry; reserva /novatel/oem7/odom, /odom) -> velocidade real no corpo;
  * /can/steering_angle       (ackermann_msgs/AckermannDriveStamped)                 -> ângulo das rodas (+ esq.);
  * /localizacao/eskf3d       (sensor_msgs/NavSatFix; reserva /novatel/oem7/fix, /fix) -> posição GNSS filtrada.

A partir da velocidade v e do ângulo das rodas δ, estima também a curvatura κ = tan(δ)/L e a taxa de viragem
ω = v·κ, usados nos avisos de mudança de faixa, saída de faixa, colisão e ultrapassagem.
Sem dados recentes do G07, resumo() devolve {"ativo": False} e todos os avisos mantêm o comportamento anterior.
"""
import math

POR_OMISSAO = {
    "ativo": True,
    "validade_s": 1.0,
    "entre_eixos_m": 2.55,
    "vel_parado_m_s": 0.5,
    "vel_min_saida_faixa_m_s": 3.0,
    "direcao_intencional_graus": 4.0,
    "tempo_seguimento_s": 2.0,
    "margem_ttc_mudanca_vel_s": 0.12,
}

# Prioridade das fontes (ESKF 3D > NovAtel bruto > genérico)
PRIORIDADE_ODOM = {"eskf3d": 3, "novatel": 2, "odom": 1}
PRIORIDADE_GNSS = {"eskf3d": 3, "novatel": 2, "fix": 1}


def parametros(montagem):
    p = dict(POR_OMISSAO)
    p.update((montagem or {}).get("estado_veiculo") or {})
    return p


def _stamp_ns(header, alternativa=None):
    if header is None:
        return alternativa
    s = getattr(header, "stamp", None)
    if s is None:
        return alternativa
    t = int(getattr(s, "sec", 0)) * 1_000_000_000 + int(getattr(s, "nanosec", 0))
    return t if t > 0 or alternativa is None else int(alternativa)


def ler_odometria(msg, t_alternativa_ns=None):
    """Extrai (vx_m_s, vy_m_s, yaw_rad, x, y, stamp_ns) de nav_msgs/Odometry, ou None se inválido."""
    try:
        lin = msg.twist.twist.linear
        vx, vy = float(lin.x), float(lin.y)
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        x, y = float(pos.x), float(pos.y)
        yaw = math.atan2(2.0 * (float(q.w) * float(q.z) + float(q.x) * float(q.y)),
                         1.0 - 2.0 * (float(q.y) ** 2 + float(q.z) ** 2))
    except AttributeError:
        return None
    if not all(math.isfinite(v) for v in (vx, vy, yaw, x, y)):
        return None
    return vx, vy, yaw, x, y, _stamp_ns(getattr(msg, "header", None), t_alternativa_ns)


def ler_direcao(msg, t_alternativa_ns=None):
    """Extrai (steering_angle_rad, stamp_ns) de ackermann_msgs/AckermannDriveStamped, ou None."""
    try:
        ang = float(msg.drive.steering_angle)
    except AttributeError:
        return None
    if not math.isfinite(ang):
        return None
    return ang, _stamp_ns(getattr(msg, "header", None), t_alternativa_ns)


def ler_gnss_msg(msg, t_alternativa_ns=None):
    """Extrai (lat, lon, sigma_m, stamp_ns) de sensor_msgs/NavSatFix válido (status >= 0), ou None."""
    try:
        if int(msg.status.status) < 0:
            return None
        lat, lon = float(msg.latitude), float(msg.longitude)
    except AttributeError:
        return None
    if not (math.isfinite(lat) and math.isfinite(lon)) or abs(lat) > 90 or abs(lon) > 180 or (lat == 0 and lon == 0):
        return None
    sigma = None
    cov = getattr(msg, "position_covariance", None)
    if cov is not None and len(cov) >= 5:
        c0, c4 = float(cov[0]), float(cov[4])
        if math.isfinite(c0) and math.isfinite(c4) and (c0 > 0 or c4 > 0):
            sigma = math.sqrt(max(c0, 0.0) + max(c4, 0.0))
    return lat, lon, sigma, _stamp_ns(getattr(msg, "header", None), t_alternativa_ns)


class EstadoVeiculo:
    """Mantém o estado recente do veículo (velocidade, direção CAN, GNSS) com prioridade para o ESKF 3D."""

    def __init__(self, montagem=None):
        self.p = parametros(montagem)
        self._odom = {}          # fonte -> (vx, vy, yaw, x, y, stamp_ns)
        self._direcao = None     # (ang_rad, stamp_ns)
        self._gnss = {}          # fonte -> (lat, lon, sigma_m, stamp_ns)

    def _recente(self, stamp_ns, t_ns):
        if stamp_ns is None or t_ns is None:
            return True
        return abs(int(t_ns) - int(stamp_ns)) / 1e9 <= float(self.p["validade_s"])

    def atualizar_odometria(self, vx, vy, yaw, x, y, t_ns, fonte="eskf3d"):
        if not self.p.get("ativo", True):
            return
        self._odom[str(fonte)] = (float(vx), float(vy), float(yaw), float(x), float(y), int(t_ns))

    def atualizar_direcao(self, steering_rad, t_ns):
        if not self.p.get("ativo", True):
            return
        self._direcao = (float(steering_rad), int(t_ns))

    def atualizar_gnss(self, lat, lon, sigma_m, t_ns, fonte="eskf3d"):
        if not self.p.get("ativo", True):
            return
        self._gnss[str(fonte)] = (float(lat), float(lon),
                                  float(sigma_m) if sigma_m is not None else None, int(t_ns))

    def _melhor(self, tabela, prioridades, t_ns):
        candidatos = []
        for fonte, vals in tabela.items():
            if self._recente(vals[-1], t_ns):
                candidatos.append((prioridades.get(fonte, 0), vals[-1], fonte, vals))
        if not candidatos:
            return None, None
        candidatos.sort(key=lambda item: (item[0], item[1]), reverse=True)
        return candidatos[0][2], candidatos[0][3]

    def resumo(self, t_ns):
        """Estado recente do carro em t_ns (dicionário serializável em JSON)."""
        if not self.p.get("ativo", True):
            return {"ativo": False}
        fonte_o, odom = self._melhor(self._odom, PRIORIDADE_ODOM, t_ns)
        fonte_g, gnss = self._melhor(self._gnss, PRIORIDADE_GNSS, t_ns)
        dir_ok = self._direcao is not None and self._recente(self._direcao[1], t_ns)
        if odom is None and gnss is None and not dir_ok:
            return {"ativo": False}

        res = {"ativo": True}
        v = None
        if odom is not None:
            vx, vy, yaw, _, _, _ = odom
            v = vx
            res.update({
                "velocidade_m_s": round(vx, 2),
                "velocidade_kmh": round(vx * 3.6, 1),
                "vy_m_s": round(vy, 2),
                "yaw_rad": round(yaw, 3),
                "parado": abs(vx) < float(self.p["vel_parado_m_s"]),
                "fonte_odom": fonte_o,
            })
        if dir_ok:
            delta = self._direcao[0]
            l_eixos = max(float(self.p["entre_eixos_m"]), 0.5)
            curv = math.tan(delta) / l_eixos
            res.update({
                "direcao_rad": round(delta, 4),
                "direcao_graus": round(math.degrees(delta), 1),
                "curvatura_1_m": round(curv, 4),
            })
            if v is not None:
                res["taxa_viragem_rad_s"] = round(v * curv, 3)
        if gnss is not None:
            lat, lon, sigma, _ = gnss
            res["gnss"] = {
                "lat": round(lat, 7),
                "lon": round(lon, 7),
                "sigma_m": round(sigma, 2) if sigma is not None else None,
                "fonte": fonte_g,
            }
        return res
