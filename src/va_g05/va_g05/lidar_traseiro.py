# -*- coding: utf-8 -*-
"""
lidar_traseiro.py - Integração do LiDAR traseiro do G04 (Velodyne VLP-16) com as câmaras do G05 (parte 2).

O G04 (repositório VA-2026-2027/G04_LiDAR_Traseiro) publica, no referencial base_footprint:
  * /percecao/classificacao  (std_msgs/String, JSON)   objetos classificados (veiculo, peao), sem seguimento;
  * /percecao/obstaculos     (sensor_msgs/PointCloud2) nuvem de pontos dos obstáculos;
  * /percecao/estrada        (sensor_msgs/PointCloud2) nuvem de pontos da estrada.

Este módulo trabalha sem dependências do ROS em runtime (só Python + NumPy), para correr igual no online
(Docker), no offline (venv) e nos testes automáticos:
  * leitura rápida de sensor_msgs/PointCloud2 em NumPy puro (sem instalar sensor_msgs_py nem scipy na imagem);
  * leitura do JSON de /percecao/classificacao do G04;
  * transformação de coordenadas do referencial do G04 (base_footprint, centro do carro no URDF do ATLASCAR2)
    para o base_link do G05 (eixo traseiro, offset_x = +1,2375 m por omissão em montagem_camaras.yaml);
  * seguimento temporal dos objetos do LiDAR no base_link (velocidade relativa e TTC medido);
  * fusão objeto a objeto com as deteções das câmaras (posição, velocidade e TTC medidos pelo LiDAR, classe
    visual das câmaras, e manutenção de objetos vistos só por um dos sensores).
"""
from collections import deque
import json
import math

import numpy as np

POR_OMISSAO = {
    "ativo": True,
    "frame_origem": "base_footprint",
    "offset_x": 1.2375,                 # rear_axle do URDF do G04 está a -1,2375 m do base_footprint
    "offset_y": 0.0,
    "offset_z": 0.0,
    "offset_yaw_graus": 0.0,
    "validade_s": 0.8,
    "usar_nuvem_obstaculos": True,
    "usar_nuvem_estrada": True,
    "raio_ponto_m": 0.15,
    "min_frames_confirmacao": 3,
    "dist_associacao_seguimento_m": 2.5,
    "max_ausencia_s": 0.8,
    "janela_velocidade_s": 1.0,
    "min_amostras_velocidade": 3,
    "min_intervalo_velocidade_s": 0.2,
    "vel_min_aproximacao_m_s": 0.4,
    "ttc_maximo_s": 8.0,
    "dist_fusao_x_m": 4.5,
    "dist_fusao_y_m": 1.8,
}

# Mapeamento das classes do G04 ("veiculo", "peao") para as convenções do G05 (YOLO / seguimento)
CLASSE_G05 = {"veiculo": "car", "peao": "person"}
CATEGORIA_G04 = {"veiculo": "veiculo", "peao": "peao"}

# Tipos de campo de sensor_msgs/PointField (ROS 2)
_DTYPE_POINTFIELD = {
    1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8",
}


def parametros(montagem):
    p = dict(POR_OMISSAO)
    p.update((montagem or {}).get("lidar_traseiro") or {})
    return p


# --------------------------------------------------------------------------- leitura das mensagens do G04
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


def ler_classificacao_json(texto, t_alternativa_ns=None):
    """Lê o JSON de /percecao/classificacao do G04. Devolve (objetos, frame_id, stamp_ns)."""
    if not texto:
        return [], None, t_alternativa_ns
    try:
        dados = json.loads(texto) if isinstance(texto, str) else texto
    except (ValueError, TypeError):
        return [], None, t_alternativa_ns
    if not isinstance(dados, dict):
        return [], None, t_alternativa_ns

    frame = dados.get("frame")
    stamp = dados.get("stamp") or {}
    t_ns = int(stamp.get("sec") or 0) * 1_000_000_000 + int(stamp.get("nanosec") or 0)
    if t_ns <= 0:
        t_ns = t_alternativa_ns

    res = []
    for raw in dados.get("objetos") or ():
        if not isinstance(raw, dict):
            continue
        classe_lidar = str(raw.get("classe", "")).lower()
        if classe_lidar not in CATEGORIA_G04:
            continue
        centro_caixa = raw.get("centro_caixa") or raw.get("centroide")
        dimensoes = raw.get("dimensoes")
        if not centro_caixa or len(centro_caixa) < 2 or not dimensoes or len(dimensoes) < 2:
            continue
        try:
            cx, cy = float(centro_caixa[0]), float(centro_caixa[1])
            cz = float(centro_caixa[2]) if len(centro_caixa) > 2 else 0.0
            dx, dy = abs(float(dimensoes[0])), abs(float(dimensoes[1]))
            dz = abs(float(dimensoes[2])) if len(dimensoes) > 2 else 1.5
            yaw = float(raw.get("yaw", 0.0))
        except (TypeError, ValueError):
            continue
        if not all(math.isfinite(v) for v in (cx, cy, cz, dx, dy, dz, yaw)):
            continue
        res.append({
            "id_lidar": raw.get("id"),
            "classe_lidar": classe_lidar,
            "classe": CLASSE_G05[classe_lidar],
            "categoria": CATEGORIA_G04[classe_lidar],
            "cx": cx, "cy": cy, "cz": cz,
            "dimensoes": (max(dx, 0.2), max(dy, 0.2), max(dz, 0.2)),
            "yaw": yaw,
            "distancia_min": float(raw["distancia_min"]) if raw.get("distancia_min") is not None else None,
            "n_pontos": int(raw.get("n_pontos", 0)),
        })
    return res, frame, t_ns


# --------------------------------------------------------------------------- transformação de referencial
def _transformada(p, tf=None):
    """(tx, ty, tz, yaw_rad) do referencial do G04 para o base_link do G05. Se tf for fornecido, sobrepõe-se
    aos offsets do montagem_camaras.yaml."""
    if tf is not None:
        return float(tf[0]), float(tf[1]), float(tf[2]), float(tf[3])
    return (float(p.get("offset_x", 1.2375)), float(p.get("offset_y", 0.0)),
            float(p.get("offset_z", 0.0)), math.radians(float(p.get("offset_yaw_graus", 0.0))))


def transformar_pontos(pts, p, tf=None):
    """Transforma pontos (N, 2) ou (N, 3) do referencial do G04 para o base_link do G05 (devolve Nx2 float32)."""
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
    """Os 4 cantos (x, y) da caixa orientada de um objeto do LiDAR, já no base_link (array 4x2)."""
    cx, cy = float(obj["cx"]), float(obj["cy"])
    dx, dy = float(obj["dimensoes"][0]) / 2.0, float(obj["dimensoes"][1]) / 2.0
    yaw = float(obj.get("yaw", 0.0))
    c, s = math.cos(yaw), math.sin(yaw)
    loc = np.array([[dx, dy], [dx, -dy], [-dx, -dy], [-dx, dy]], dtype=np.float64)
    rot = np.array([[c, -s], [s, c]], dtype=np.float64)
    return loc @ rot.T + np.array([cx, cy])


def transformar_objetos(objetos, p, tf=None):
    """Passa os objetos lidos de /percecao/classificacao para o base_link do G05. Calcula x_frente (aresta
    mais próxima da traseira do carro: max x da caixa orientada) e os cantos no chão."""
    tx, ty, tz, yaw_tf = _transformada(p, tf)
    c, s = math.cos(yaw_tf), math.sin(yaw_tf)
    res = []
    for o in objetos or ():
        o = dict(o)
        cx0, cy0, cz0 = float(o["cx"]), float(o["cy"]), float(o.get("cz", 0.0))
        cx = c * cx0 - s * cy0 + tx
        cy = s * cx0 + c * cy0 + ty
        cz = cz0 + tz
        yaw = math.atan2(math.sin(float(o["yaw"]) + yaw_tf), math.cos(float(o["yaw"]) + yaw_tf))
        o.update(cx=cx, cy=cy, cz=cz, yaw=yaw)
        cantos = poligono_objeto(o)
        o["cantos"] = cantos
        # x = ponto mais à frente da caixa (mesma convenção do G05 para veículos atrás: x_frente)
        o["x"] = float(cantos[:, 0].max())
        o["y"] = float(cy)
        o["distancia_min"] = float(np.min(np.hypot(cantos[:, 0], cantos[:, 1])))
        res.append(o)
    return res


# --------------------------------------------------------------------------- seguimento e TTC no base_link
class _PistaLidar:
    def __init__(self, ident, obj, t_s):
        self.id = ident
        self.n = 0
        self.hist = deque()             # (t_s, x_frente, y)
        self.atualizar(obj, t_s)

    def atualizar(self, obj, t_s):
        self.obj = dict(obj)
        self.x = float(obj["x"])
        self.y = float(obj["y"])
        self.visto_s = t_s
        self.n += 1
        self.hist.append((t_s, self.x, self.y))

    def velocidade_e_ttc(self, p, agora_s, carro_tras):
        """Velocidade relativa (vx, vy) em m/s no base_link e TTC medido (s) se o objeto atrás se aproximar."""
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
        dist_atras = float(carro_tras) - self.x     # positivo quando a frente do outro carro está atrás do nosso
        if dist_atras > 0.0 and vx >= float(p["vel_min_aproximacao_m_s"]):
            val = dist_atras / vx
            if val <= float(p["ttc_maximo_s"]):
                ttc = val
        return vx, vy, ttc


class SeguidorLidar:
    """Seguimento temporal dos objetos do G04 no base_link (velocidade relativa e TTC medido)."""

    def __init__(self, parametros_lidar=None, carro=(-0.6, 3.0, 1.5)):
        self.p = dict(POR_OMISSAO)
        self.p.update(parametros_lidar or {})
        self.carro_tras = float(carro[0])
        self.pistas = []
        self._proximo = 1

    def atualizar(self, objetos_base_link, t_ns):
        """Associa novas deteções (já no base_link) às pistas ativas; devolve a lista no formato dos avisos."""
        t_s = float(t_ns) / 1e9
        tol = float(self.p["dist_associacao_seguimento_m"])
        novos = list(objetos_base_link or ())

        pares = []
        for i, pista in enumerate(self.pistas):
            for j, obj in enumerate(novos):
                if pista.obj["categoria"] != obj["categoria"]:
                    continue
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
            pista = _PistaLidar(self._proximo, obj, t_s)
            self._proximo += 1
            self.pistas.append(pista)
            ativos.append(pista)

        max_aus = float(self.p["max_ausencia_s"])
        self.pistas = [p for p in self.pistas if 0.0 <= t_s - p.visto_s <= max_aus]

        res = []
        min_frames = max(1, int(self.p.get("min_frames_confirmacao", 1)))
        for pista in ativos:
            vx, vy, ttc = pista.velocidade_e_ttc(self.p, t_s, self.carro_tras)
            o = pista.obj
            res.append({
                "id": f"L{pista.id}",
                "classe": o["classe"],
                "classe_lidar": o["classe_lidar"],
                "categoria": o["categoria"],
                "fonte": "lidar",
                "camara": "lidar_traseiro",
                "x": round(pista.x, 2),
                "y": round(pista.y, 2),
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


# --------------------------------------------------------------------------- fusão câmaras + LiDAR
def _categorias_compativeis(cat_cam, cat_lidar):
    if cat_cam == cat_lidar:
        return True
    # uma bicicleta/mota vista pelo LiDAR pode aparecer como peão ou veículo
    return cat_cam == "bicicleta" and cat_lidar in ("peao", "veiculo")


def _esta_confirmado(ol, p):
    if "confirmado" in ol:
        return bool(ol["confirmado"])
    return int(ol.get("n", 1)) >= max(1, int(p.get("min_frames_confirmacao", 1)))


def _associar_camaras_lidar(cams, lidars, p):
    """Associa cada objeto da câmara (com posição no chão) ao objeto do LiDAR mais próximo dentro da janela.
    Devolve (associacao: {il: [(dist_norm, ic)]}, usados_cam: set)."""
    tol_x = float(p["dist_fusao_x_m"])
    tol_y = float(p["dist_fusao_y_m"])
    associacao = {}
    usados_cam = set()
    for ic, oc in enumerate(cams):
        if oc.get("x") is None or oc.get("y") is None:
            continue
        melhor_il, melhor_d = None, float("inf")
        for il, ol in enumerate(lidars):
            if not _categorias_compativeis(oc.get("categoria"), ol.get("categoria")):
                continue
            dx = abs(float(oc["x"]) - float(ol["x"]))
            dy = abs(float(oc["y"]) - float(ol["y"]))
            if dx <= tol_x and dy <= tol_y:
                d = math.hypot(dx / max(tol_x, 1e-6), dy / max(tol_y, 1e-6))
                if d < melhor_d:
                    melhor_d, melhor_il = d, il
        if melhor_il is not None:
            associacao.setdefault(melhor_il, []).append((melhor_d, ic))
            usados_cam.add(ic)
    return associacao, usados_cam


def objetos_para_grelha(objetos_lidar, objetos_camaras=None, p=None):
    """Subconjunto dos objetos do LiDAR que entra na grelha local (ocupado + veículos): todos os confirmados
    por persistência (n >= min_frames_confirmacao) e os associados a uma deteção das câmaras (confirmados
    logo no 1.º frame). Evita que falsos positivos isolados do G04 ponham a faixa como OCUPADA."""
    p = {**POR_OMISSAO, **(p or {})}
    lidars = list(objetos_lidar or ())
    if not lidars:
        return []
    cams = list(objetos_camaras or ())
    associacao, _ = _associar_camaras_lidar(cams, lidars, p) if cams else ({}, set())
    return [ol for il, ol in enumerate(lidars) if il in associacao or _esta_confirmado(ol, p)]


def fundir_objetos(objetos_camaras, objetos_lidar, p=None):
    """
    Associa objetos das câmaras aos objetos seguidos do LiDAR no plano XY do base_link:
      * par associado (fonte "camara+lidar"): confirmado logo no 1.º frame; fica com a posição (x, y), a
        velocidade (vx_m_s, vy_m_s) e o TTC medidos pelo LiDAR, mantendo a classe detalhada (car/truck/bus/
        motorcycle/person) da câmara; se as duas câmaras virem o mesmo veículo, ambas associam-se ao mesmo
        objeto do LiDAR (sem duplicar);
      * objeto só da câmara: mantém-se tal como na parte 1 (fonte "camara");
      * objeto só do LiDAR (ex.: diretamente atrás do carro ou fora do campo de visão): entra nos avisos
        (fonte "lidar") apenas depois de confirmado por min_frames_confirmacao frames seguidos.
    """
    p = {**POR_OMISSAO, **(p or {})}
    cams = [dict(o) for o in (objetos_camaras or ())]
    lidars = [{k: v for k, v in o.items() if k != "cantos"} for o in (objetos_lidar or ())]
    if not lidars:
        return cams

    associacao, usados_cam = _associar_camaras_lidar(cams, lidars, p)

    fundidos = []
    for il, ol in enumerate(lidars):
        ligados = associacao.get(il)
        if not ligados:
            if _esta_confirmado(ol, p):
                fundidos.append(ol)
            continue
        # se ambas as câmaras viram o mesmo carro, fica a associação mais próxima (e preserva a classe visual)
        ligados.sort(key=lambda item: item[0])
        oc = cams[ligados[0][1]]
        combinado = dict(oc)
        combinado.update({
            "fonte": "camara+lidar",
            "id_lidar": ol["id"],
            "x": ol["x"],
            "y": ol["y"],
            "cx": ol["cx"],
            "cy": ol["cy"],
            "yaw": ol["yaw"],
            "dimensoes": ol["dimensoes"],
            "distancia_min": ol["distancia_min"],
            "vx_m_s": ol["vx_m_s"],
            "vy_m_s": ol["vy_m_s"],
            "confirmado": True,
        })
        # quando o LiDAR já mediu velocidade (vx_m_s não é None), confia-se no TTC medido pelo LiDAR
        # (evita falsos TTC de caixas a tremer); antes disso, mantém-se o TTC visual da câmara se existir
        if ol["vx_m_s"] is not None:
            combinado["ttc_s"] = ol["ttc_s"]
        fundidos.append(combinado)

    for ic, oc in enumerate(cams):
        if ic not in usados_cam:
            oc.setdefault("fonte", "camara")
            fundidos.append(oc)
    return fundidos
