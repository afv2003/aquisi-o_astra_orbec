# -*- coding: utf-8 -*-
"""
lidar_frontal.py - Integração do LiDAR 3D frontal do G01 (Velodyne VLP-16) com as câmaras do G05 (parte 2).

O G01 (repositório VA-2026-2027/G01_LiDAR_3D_Frontal) publica no mesmo referencial base_link do G05
(origem no chão ao centro do eixo traseiro, x para a frente, y para a esquerda):
  * /g01/estrada            (sensor_msgs/PointCloud2)      pontos da superfície da estrada à frente;
  * /g01/obstaculos         (sensor_msgs/PointCloud2)      pontos de obstáculos 3D à frente;
  * /g01/caixas_obstaculos  (visualization_msgs/MarkerArray) caixas orientadas (CUBE, ns="obstacles")
                                                           com nível de ameaça codificado na cor;
  * /g01/limites_estrada    (visualization_msgs/MarkerArray) margens e centro da estrada (ns="road_center");
  * /g01/estado             (std_msgs/String)              estado textual da perceção frontal.

Este módulo trabalha sem dependências do ROS em runtime (só Python + NumPy), correndo igual no online
(Docker), no offline (venv) e nos testes automáticos:
  * leitura rápida de sensor_msgs/PointCloud2 em NumPy puro (sem instalar sensor_msgs_py nem open3d no G05);
  * leitura das caixas orientadas (MarkerArray) e do centro da estrada (road_center) do G01;
  * transformação configurável (offset 0 por omissão, pois ambos usam o mesmo base_link);
  * seguimento temporal dos obstáculos frontais no base_link (velocidade relativa e TTC frontal medido)
    com filtro de persistência (min_frames_confirmacao) contra ruído isolado do DBSCAN.
"""
from collections import deque
import math

import numpy as np

POR_OMISSAO = {
    "ativo": True,
    "frame_origem": "base_link",
    "offset_x": 0.0,
    "offset_y": 0.0,
    "offset_z": 0.0,
    "offset_yaw_graus": 0.0,
    "validade_s": 0.8,
    "usar_nuvem_obstaculos": True,
    "usar_nuvem_estrada": True,
    "usar_caixas": True,
    "usar_limites_estrada": True,
    "raio_ponto_m": 0.15,
    "min_frames_confirmacao": 2,
    "ignorar_ameaca_baixa_ultrapassagem": True,
    "dist_associacao_seguimento_m": 2.5,
    "max_ausencia_s": 0.8,
    "janela_velocidade_s": 1.0,
    "min_amostras_velocidade": 3,
    "min_intervalo_velocidade_s": 0.2,
    "vel_min_aproximacao_m_s": 0.4,
    "ttc_maximo_s": 8.0,
    "x_perto_frente": 7.0,
    "x_frente_max": 20.0,
}

# Tipos de campo de sensor_msgs/PointField (ROS 2)
_DTYPE_POINTFIELD = {
    1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8",
}

_MARKER_CUBE = 1
_MARKER_LINE_STRIP = 4
_MARKER_ADD = 0


def parametros(montagem):
    p = dict(POR_OMISSAO)
    p.update((montagem or {}).get("lidar_frontal") or {})
    return p


# --------------------------------------------------------------------------- leitura das mensagens do G01
def ler_pointcloud2_xyz(msg):
    """Extrai pontos (N, 3) float32 [x, y, z] de uma sensor_msgs/PointCloud2 (ROS 2 ou mcap_ros2), filtrando
    NaN/Inf, sem depender de sensor_msgs_py."""
    point_step = int(getattr(msg, "point_step", 0))
    data = bytes(getattr(msg, "data", b""))
    if point_step <= 0 or len(data) < point_step:
        return np.empty((0, 3), dtype=np.float32)

    n_pts = len(data) // point_step
    width = int(getattr(msg, "width", 0))
    height = int(getattr(msg, "height", 1)) or 1
    if width > 0 and width * height <= n_pts:
        n_pts = width * height
    if n_pts <= 0:
        return np.empty((0, 3), dtype=np.float32)

    campos = {f.name: f for f in getattr(msg, "fields", ())}
    if not all(k in campos for k in ("x", "y", "z")):
        return np.empty((0, 3), dtype=np.float32)

    endian = ">" if getattr(msg, "is_bigendian", False) else "<"
    names, formats, offsets = [], [], []
    for k in ("x", "y", "z"):
        f = campos[k]
        dt = _DTYPE_POINTFIELD.get(int(f.datatype))
        if dt is None:
            return np.empty((0, 3), dtype=np.float32)
        names.append(k)
        formats.append(endian + dt)
        offsets.append(int(f.offset))

    dtype = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": point_step})
    arr = np.frombuffer(data, dtype=dtype, count=n_pts)
    pts = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float32, copy=False)
    ok = np.isfinite(pts).all(axis=1)
    return np.ascontiguousarray(pts[ok], dtype=np.float32)


def _stamp_marker_ns(header, alternativa=None):
    if header is None:
        return alternativa
    s = getattr(header, "stamp", None)
    if s is None:
        return alternativa
    t = int(getattr(s, "sec", 0)) * 1_000_000_000 + int(getattr(s, "nanosec", 0))
    return t if t > 0 or alternativa is None else int(alternativa)


def _quat_para_yaw(q):
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _ameaca_da_cor(cor):
    """Mapeia a cor RGBA do G01 (converter.py: vermelho=high, laranja=medium, cinzento=low) para o nível."""
    if cor is None:
        return "medium"
    r, g, b = float(cor.r), float(cor.g), float(cor.b)
    if r >= 0.8 and g < 0.35 and b < 0.35:
        return "high"
    if r >= 0.8 and g >= 0.35 and b < 0.35:
        return "medium"
    return "low"


def ler_caixas_markers(msg, t_alternativa_ns=None):
    """Lê /g01/caixas_obstaculos (visualization_msgs/MarkerArray). Devolve (caixas, frame_id, stamp_ns)."""
    markers = getattr(msg, "markers", None) or ()
    caixas, frame, t_ns = [], None, t_alternativa_ns
    for m in markers:
        if int(getattr(m, "action", -1)) != _MARKER_ADD:
            if frame is None and getattr(m, "header", None) is not None:
                frame = getattr(m.header, "frame_id", None) or frame
                t_ns = _stamp_marker_ns(m.header, t_ns)
            continue
        if int(getattr(m, "type", -1)) != _MARKER_CUBE:
            continue
        ns = str(getattr(m, "ns", ""))
        if ns and ns != "obstacles":
            continue
        if frame is None and getattr(m, "header", None) is not None:
            frame = getattr(m.header, "frame_id", None) or frame
            t_ns = _stamp_marker_ns(m.header, t_ns)
        pos = m.pose.position
        scl = m.scale
        cx, cy, cz = float(pos.x), float(pos.y), float(pos.z)
        dx, dy, dz = abs(float(scl.x)), abs(float(scl.y)), abs(float(scl.z))
        yaw = _quat_para_yaw(m.pose.orientation)
        if not all(math.isfinite(v) for v in (cx, cy, cz, dx, dy, dz, yaw)):
            continue
        caixas.append({
            "id_g01": int(getattr(m, "id", len(caixas))),
            "ameaca": _ameaca_da_cor(getattr(m, "color", None)),
            "classe": "obstaculo",
            "categoria": "veiculo",
            "cx": cx, "cy": cy, "cz": cz,
            "dimensoes": (max(dx, 0.2), max(dy, 0.2), max(dz, 0.2)),
            "yaw": yaw,
        })
    return caixas, frame, t_ns


def ler_centro_estrada_markers(msg, t_alternativa_ns=None):
    """Lê o marcador ns='road_center' de /g01/limites_estrada (MarkerArray). Devolve (xs, ys, stamp_ns) ou None."""
    markers = getattr(msg, "markers", None) or ()
    for m in markers:
        if int(getattr(m, "action", -1)) != _MARKER_ADD:
            continue
        if int(getattr(m, "type", -1)) != _MARKER_LINE_STRIP or str(getattr(m, "ns", "")) != "road_center":
            continue
        pts = getattr(m, "points", None) or ()
        if len(pts) < 2:
            continue
        xs = [float(p.x) for p in pts]
        ys = [float(p.y) for p in pts]
        return xs, ys, _stamp_marker_ns(getattr(m, "header", None), t_alternativa_ns)
    return None


# --------------------------------------------------------------------------- transformação de referencial
def _transformada(p, tf=None):
    if tf is not None:
        return float(tf[0]), float(tf[1]), float(tf[2]), float(tf[3])
    return (float(p.get("offset_x", 0.0)), float(p.get("offset_y", 0.0)),
            float(p.get("offset_z", 0.0)), math.radians(float(p.get("offset_yaw_graus", 0.0))))


def transformar_pontos(pts, p, tf=None):
    """Transforma pontos (N, 2) ou (N, 3) do frame do G01 para o base_link do G05 (devolve Nx2 float32)."""
    pts = np.asarray(pts, dtype=np.float32)
    if pts.size == 0:
        return np.empty((0, 2), dtype=np.float32)
    pts = pts.reshape(-1, pts.shape[-1])
    tx, ty, _, yaw = _transformada(p, tf)
    x, y = pts[:, 0], pts[:, 1]
    if abs(yaw) > 1e-9:
        c, s = math.cos(yaw), math.sin(yaw)
        xn = c * x - s * y + tx
        yn = s * x + c * y + ty
    else:
        xn = x + tx
        yn = y + ty
    return np.column_stack([xn, yn]).astype(np.float32, copy=False)


def poligono_objeto(obj):
    """Os 4 cantos (x, y) da caixa orientada no chão, já em base_link (array 4x2)."""
    cx, cy = float(obj["cx"]), float(obj["cy"])
    dx, dy = float(obj["dimensoes"][0]) / 2.0, float(obj["dimensoes"][1]) / 2.0
    yaw = float(obj.get("yaw", 0.0))
    c, s = math.cos(yaw), math.sin(yaw)
    loc = np.array([[dx, dy], [dx, -dy], [-dx, -dy], [-dx, dy]], dtype=np.float64)
    rot = np.array([[c, -s], [s, c]], dtype=np.float64)
    return loc @ rot.T + np.array([cx, cy])


def transformar_caixas(caixas, p, tf=None):
    """Passa as caixas do G01 para o base_link do G05. Calcula x (aresta mais próxima da frente do carro:
    min x da caixa orientada), cantos no chão e distância horizontal."""
    tx, ty, tz, yaw_tf = _transformada(p, tf)
    c, s = math.cos(yaw_tf), math.sin(yaw_tf)
    res = []
    for o in caixas or ():
        o = dict(o)
        cx0, cy0, cz0 = float(o["cx"]), float(o["cy"]), float(o.get("cz", 0.0))
        cx = c * cx0 - s * cy0 + tx
        cy = s * cx0 + c * cy0 + ty
        cz = cz0 + tz
        yaw = math.atan2(math.sin(float(o["yaw"]) + yaw_tf), math.cos(float(o["yaw"]) + yaw_tf))
        o.update(cx=cx, cy=cy, cz=cz, yaw=yaw)
        cantos = poligono_objeto(o)
        o["cantos"] = cantos
        # para obstáculos à frente do carro, o ponto mais crítico é a traseira deles (menor x)
        o["x"] = float(cantos[:, 0].min())
        o["x_max"] = float(cantos[:, 0].max())
        o["y"] = float(cy)
        o["y_min"] = float(cantos[:, 1].min())
        o["y_max"] = float(cantos[:, 1].max())
        o["distancia_min"] = float(np.min(np.hypot(cantos[:, 0], cantos[:, 1])))
        res.append(o)
    return res


# --------------------------------------------------------------------------- seguimento e TTC frontal
class _PistaFrontal:
    def __init__(self, ident, obj, t_s):
        self.id = ident
        self.n = 0
        self.hist = deque()             # (t_s, x_perto, y)
        self.atualizar(obj, t_s)

    def atualizar(self, obj, t_s):
        self.obj = dict(obj)
        self.x = float(obj["x"])
        self.y = float(obj["y"])
        self.visto_s = t_s
        self.n += 1
        self.hist.append((t_s, self.x, self.y))

    def velocidade_e_ttc(self, p, agora_s, carro_frente):
        """Velocidade relativa (vx, vy) em m/s no base_link e TTC frontal medido (s) quando o obstáculo à
        frente se aproxima (vx negativo: distância ao para-choques da frente está a diminuir)."""
        janela = float(p["janela_velocidade_s"])
        while self.hist and agora_s - self.hist[0][0] > janela:
            self.hist.popleft()
        if len(self.hist) < int(p["min_amostras_velocidade"]):
            return None, None, None
        t = np.array([h[0] for h in self.hist], dtype=np.float64)
        if t[-1] - t[0] < float(p["min_intervalo_velocidade_s"]):
            return None, None, None
        dt = t - t[0]
        xs = np.array([h[1] for h in self.hist], dtype=np.float64)
        ys = np.array([h[2] for h in self.hist], dtype=np.float64)
        vx = float(np.polyfit(dt, xs, 1)[0])
        vy = float(np.polyfit(dt, ys, 1)[0])

        ttc = None
        dist_frente = self.x - float(carro_frente)   # positivo quando está à frente do para-choques
        vel_aprox = -vx                              # aproximação frontal: x diminui (vx < 0)
        if dist_frente > 0.0 and vel_aprox >= float(p["vel_min_aproximacao_m_s"]):
            val = dist_frente / vel_aprox
            if val <= float(p["ttc_maximo_s"]):
                ttc = val
        return vx, vy, ttc


class SeguidorLidarFrontal:
    """Seguimento temporal das caixas do G01 no base_link (velocidade relativa e TTC frontal medido)."""

    def __init__(self, parametros_lidar=None, carro=(-0.6, 3.0, 1.5)):
        self.p = dict(POR_OMISSAO)
        self.p.update(parametros_lidar or {})
        self.carro_frente = float(carro[1])
        self.pistas = []
        self._proximo = 1

    def atualizar(self, caixas_base_link, t_ns):
        t_s = float(t_ns) / 1e9
        tol = float(self.p["dist_associacao_seguimento_m"])
        novos = list(caixas_base_link or ())

        pares = []
        for i, pista in enumerate(self.pistas):
            for j, obj in enumerate(novos):
                d = math.hypot(pista.x - obj["x"], pista.y - obj["y"])
                if d <= tol:
                    pares.append((d, i, j))
        pares.sort(key=lambda item: item[0])

        usados_p, usados_n, ativos = set(), set(), []
        for _, i, j in pares:
            if i in usados_p or j in usados_n:
                continue
            usados_p.add(i)
            usados_n.add(j)
            self.pistas[i].atualizar(novos[j], t_s)
            ativos.append(self.pistas[i])

        for j, obj in enumerate(novos):
            if j in usados_n:
                continue
            pista = _PistaFrontal(self._proximo, obj, t_s)
            self._proximo += 1
            self.pistas.append(pista)
            ativos.append(pista)

        max_aus = float(self.p["max_ausencia_s"])
        self.pistas = [p for p in self.pistas if 0.0 <= t_s - p.visto_s <= max_aus]

        min_frames = max(1, int(self.p.get("min_frames_confirmacao", 1)))
        res = []
        for pista in ativos:
            vx, vy, ttc = pista.velocidade_e_ttc(self.p, t_s, self.carro_frente)
            o = pista.obj
            res.append({
                "id": f"F{pista.id}",
                "classe": o["classe"],
                "categoria": o["categoria"],
                "ameaca": o["ameaca"],
                "fonte": "lidar_frontal",
                "camara": "lidar_frontal",
                "x": round(pista.x, 2),
                "x_max": round(float(o["x_max"]), 2),
                "y": round(pista.y, 2),
                "y_min": round(float(o["y_min"]), 2),
                "y_max": round(float(o["y_max"]), 2),
                "cx": round(float(o["cx"]), 2),
                "cy": round(float(o["cy"]), 2),
                "yaw": round(float(o["yaw"]), 3),
                "dimensoes": [round(float(v), 2) for v in o["dimensoes"]],
                "cantos": o["cantos"],
                "distancia_min": round(float(o["distancia_min"]), 2),
                "vx_m_s": round(vx, 2) if vx is not None else None,
                "vy_m_s": round(vy, 2) if vy is not None else None,
                "ttc_s": round(ttc, 2) if ttc is not None else None,
                "n": pista.n,
                "confirmado": pista.n >= min_frames,
                "stamp_ns": int(t_ns),
            })
        return res

    def limpar(self):
        self.pistas = []


def confirmados(objetos, ignorar_low=False):
    """Filtra apenas os objetos do G01 confirmados por persistência (e, opcionalmente, sem ameaça 'low')."""
    res = []
    for o in objetos or ():
        if not o.get("confirmado", True):
            continue
        if ignorar_low and o.get("ameaca") == "low":
            continue
        res.append(o)
    return res
