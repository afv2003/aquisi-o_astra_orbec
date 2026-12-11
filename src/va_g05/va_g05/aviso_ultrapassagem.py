# -*- coding: utf-8 -*-
"""
aviso_ultrapassagem.py - Decisão de ultrapassagem combinando LiDAR 3D frontal (G01) e câmaras laterais (G05).

As duas perspetivas complementam-se diretamente:
  * LiDAR 3D frontal (G01, x > 0):
      1) deteta se há um obstáculo/veículo à frente na nossa faixa (motivo da ultrapassagem) e a que
         distância / TTC está;
      2) verifica se a faixa de ultrapassagem À FRENTE está livre de obstáculos (ex.: trânsito em sentido
         contrário ou obstáculo parado na faixa ao lado).
  * Câmaras laterais (G05, x <= 2 m, papel principal na segurança lateral e legalidade):
      1) garantem que a faixa ao lado ATRÁS e no ÂNGULO MORTO está LIVRE (aviso_faixa.py);
      2) distinguem berma/passeio (SEM_FAIXA) e tipo de linha (tracejada = PODE MUDAR vs. contínua =
         NÃO PODE MUDAR).

Estados devolvidos por lado ("esquerda" e "direita") e no resumo global:
  NAO_PRECISA       via à frente desimpedida (não há obstáculo à frente na própria faixa);
  PODE_ULTRAPASSAR  obstáculo à frente na própria faixa + faixa ao lado livre à frente (G01) + faixa ao
                    lado LIVRE atrás/ângulo morto (G05) + sem linha contínua;
  BLOQUEADA_FRENTE  obstáculo à frente na própria faixa, mas a faixa ao lado está ocupada à frente (G01);
  BLOQUEADA_ATRAS   obstáculo à frente na própria faixa, mas a faixa ao lado está OCUPADA atrás/ângulo morto (G05);
  NAO_PODE_LINHA    faixa livre à frente e atrás, mas a linha da própria faixa é contínua (G05);
  SEM_FAIXA         não existe faixa circulável desse lado (G05);
  SEM_INFORMACAO    sem dados recentes do LiDAR frontal (G01) ou sem visão lateral suficiente (G05).
"""
import numpy as np

from . import aviso_faixa
from . import grelha_local
from . import lidar_frontal

LADOS = aviso_faixa.LADOS
POR_OMISSAO = {
    "lado_preferido": "esquerda",
    "x_frente_min": 3.2,
    "x_frente_max": 15.0,
    "x_faixa_lado_min": 0.0,
    "x_faixa_lado_max": 15.0,
    "margem_lateral_propria_m": 0.25,
    "min_celulas_obstaculo_frente": 4,
    "exigir_linha_tracejada": False,
}


def parametros(montagem):
    p = dict(POR_OMISSAO)
    p.update((montagem or {}).get("aviso_ultrapassagem") or {})
    return p


def _faixa_propria_limites_y(faixas, x, largura_faixa, margem):
    esq = (faixas.get("esquerda") or {}).get("interior")
    dir_ = (faixas.get("direita") or {}).get("interior")
    y_esq = (esq[0] + esq[1] * x) if esq else largura_faixa / 2.0
    y_dir = (dir_[0] + dir_[1] * x) if dir_ else -largura_faixa / 2.0
    return y_dir + margem, y_esq - margem


def _estrada_de(faixas):
    return next((f["estrada"] for f in (faixas or {}).values()
                 if f and f.get("modo") == "estrada" and f.get("estrada") is not None), None)


def _obstaculo_propria_faixa(grelha, camada_lidar, objetos_f, faixas, p, p_faixa, carro_frente):
    """Obstáculo mais próximo à frente na própria faixa (pelas caixas confirmadas do G01 ou pela nuvem na
    camada lidar_frontal da grelha). Devolve dicionário {distancia_m, x, y, ...} ou None."""
    x_min = max(float(p["x_frente_min"]), float(carro_frente))
    x_max = float(p["x_frente_max"])
    w = float(p_faixa["largura_faixa"])
    margem = float(p["margem_lateral_propria_m"])
    estrada = _estrada_de(faixas)

    candidatos = []
    for o in objetos_f:
        x_perto = float(o["x"])
        if not (x_min <= x_perto <= x_max):
            continue
        if estrada is not None:
            s, d = (float(v) for v in estrada.frenet(x_perto, float(o["y"])))
            if x_min <= s <= x_max and abs(d) <= max(w / 2.0 - margem, 0.5):
                candidatos.append((s - float(carro_frente), o))
        else:
            y_dir, y_esq = _faixa_propria_limites_y(faixas, x_perto, w, margem)
            y_lo = float(o.get("y_min", o["y"]))
            y_hi = float(o.get("y_max", o["y"]))
            if y_hi >= y_dir and y_lo <= y_esq:
                candidatos.append((x_perto - float(carro_frente), o))
    if candidatos:
        dist, o = min(candidatos, key=lambda item: item[0])
        return {
            "fonte": "caixas_g01",
            "distancia_m": round(max(dist, 0.0), 1),
            "x": o["x"], "y": o["y"],
            "ameaca": o.get("ameaca"),
            "ttc_s": o.get("ttc_s"),
            "vx_m_s": o.get("vx_m_s"),
        }

    # reserva: se o G01 publicou /g01/obstaculos (nuvem) sem caixa correspondente, olhar para a camada do LiDAR
    if camada_lidar is not None:
        if estrada is not None:
            s, d = estrada.frenet_celulas(grelha, x_min - 2.0, x_max + 2.0)
            with np.errstate(invalid="ignore"):
                zona = (s >= x_min) & (s <= x_max) & (np.abs(d) <= max(w / 2.0 - margem, 0.5))
                longit = s
        else:
            y_dir, y_esq = _faixa_propria_limites_y(faixas, grelha.cx, w, margem)
            zona = (grelha.cx >= x_min) & (grelha.cx <= x_max) & (grelha.cy >= y_dir) & (grelha.cy <= y_esq)
            longit = grelha.cx
        occ = zona & (camada_lidar == grelha_local.OCUPADO)
        if int(occ.sum()) >= int(p["min_celulas_obstaculo_frente"]):
            x_perto = float(np.nanmin(longit[occ]))
            return {
                "fonte": "nuvem_g01",
                "distancia_m": round(max(x_perto - float(carro_frente), 0.0), 1),
                "x": round(x_perto, 2),
                "y": 0.0,
            }
    return None


def _obstaculo_faixa_lado_frente(lado, grelha, camada_lidar, objetos_f, faixas, p, carro_frente):
    """Distância (m à frente do eixo traseiro) do obstáculo mais próximo na faixa ao lado À FRENTE (G01),
    ou None se a faixa ao lado à frente estiver livre."""
    x_min = float(p["x_faixa_lado_min"])
    x_max = float(p["x_faixa_lado_max"])
    faixa = (faixas or {}).get(lado)
    if not aviso_faixa.conhecida(faixa):
        return None

    dists = []
    for o in objetos_f:
        x_perto = float(o["x"])
        x_longe = float(o.get("x_max", x_perto))
        if x_longe < x_min or x_perto > x_max:
            continue
        longit = float(aviso_faixa.longitudinal(faixa, x_perto, float(o["y"])))
        if x_min <= longit <= x_max and bool(aviso_faixa.na_faixa(faixa, lado, x_perto, float(o["y"]))):
            dists.append(max(longit - float(carro_frente), 0.0))
    if dists:
        return round(min(dists), 1)

    if camada_lidar is not None:
        longit, lateral = aviso_faixa.coordenadas_celulas(grelha, {**p, "x_tras": x_min, "x_frente": x_max}, faixa)
        with np.errstate(invalid="ignore"):
            ao_longo = (longit >= x_min) & (longit <= x_max)
            if lateral is not None:
                lo, hi = sorted(faixa["d"])
                zona = ao_longo & (lateral >= lo) & (lateral <= hi)
            else:
                zona = ao_longo & aviso_faixa.na_faixa(faixa, lado, grelha.cx, grelha.cy)
        occ = zona & (camada_lidar == grelha_local.OCUPADO)
        if int(occ.sum()) >= int(p["min_celulas_obstaculo_frente"]):
            x_perto = float(np.nanmin(longit[occ]))
            return round(max(x_perto - float(carro_frente), 0.0), 1)
    return None


def avaliar(grelha, camada_lidar, objetos_lidar_f, faixas, aviso_faixa_res, p, p_faixa, p_lidar, carro,
            estado_carro=None):
    """
    Combina o LiDAR 3D frontal (G01), as câmaras laterais (G05) e o estado cinemático do carro (G07).
    Devolve {"estado", "lado_sugerido", "lidar_ativo", "obstaculo_frente", "estado_veiculo",
    "esquerda": {...}, "direita": {...}}.
    """
    faixas = faixas or aviso_faixa.faixas_centro(p_faixa)
    lidar_ativo = camada_lidar is not None or bool(objetos_lidar_f)
    ignorar_low = bool((p_lidar or {}).get("ignorar_ameaca_baixa_ultrapassagem", True))
    objs = lidar_frontal.confirmados(objetos_lidar_f, ignorar_low=ignorar_low)
    ec = estado_carro if (estado_carro or {}).get("ativo") else None

    if not lidar_ativo:
        lados = {lado: {"estado": "SEM_INFORMACAO", "motivo": "sem lidar frontal"} for lado in LADOS}
        return {"estado": "SEM_INFORMACAO", "lado_sugerido": None, "lidar_ativo": False,
                "obstaculo_frente": None, "estado_veiculo": ec, **lados}

    obst_frente = _obstaculo_propria_faixa(grelha, camada_lidar, objs, faixas, p, p_faixa, carro[1])
    if obst_frente is not None and ec is not None and ec.get("velocidade_m_s") is not None \
            and obst_frente.get("vx_m_s") is not None:
        v_abs = float(ec["velocidade_m_s"]) + float(obst_frente["vx_m_s"])
        obst_frente["v_abs_m_s"] = round(v_abs, 2)
        obst_frente["parado"] = abs(v_abs) < 1.0
    exigir_tracejada = bool(p.get("exigir_linha_tracejada", False))

    lados = {}
    for lado in LADOS:
        dist_lado_f = _obstaculo_faixa_lado_frente(lado, grelha, camada_lidar, objs, faixas, p, carro[1])
        af = (aviso_faixa_res or {}).get(lado) or {}
        estado_atras = af.get("estado", "SEM_INFORMACAO")
        pode_mudar = af.get("pode_mudar")
        info = {
            "frente_livre": dist_lado_f is None,
            "atras_estado": estado_atras,
            "tipo_linha": af.get("tipo_linha"),
            "pode_mudar_linha": pode_mudar,
        }
        if dist_lado_f is not None:
            info["obstaculo_lado_frente_m"] = dist_lado_f

        if obst_frente is None:
            info["estado"] = "NAO_PRECISA"
        elif dist_lado_f is not None:
            info.update(estado="BLOQUEADA_FRENTE", motivo=f"obstáculo à frente na faixa ({dist_lado_f:.1f} m)")
        elif estado_atras == "SEM_FAIXA":
            info.update(estado="SEM_FAIXA", motivo="sem faixa circulável (câmaras G05)")
        elif estado_atras == "OCUPADA":
            info.update(estado="BLOQUEADA_ATRAS", motivo="faixa ocupada atrás/ângulo morto (câmaras G05)")
        elif estado_atras != "LIVRE":
            info.update(estado="SEM_INFORMACAO", motivo="sem visão lateral suficiente (câmaras G05)")
        elif pode_mudar is False:
            info.update(estado="NAO_PODE_LINHA", motivo="linha contínua (câmaras G05)")
        elif exigir_tracejada and pode_mudar is not True:
            info.update(estado="SEM_INFORMACAO", motivo="tipo de linha não confirmado (câmaras G05)")
        else:
            info.update(estado="PODE_ULTRAPASSAR", linha_confirmada=(pode_mudar is True))
        lados[lado] = info

    pref = str(p.get("lado_preferido", "esquerda")).lower()
    ordem = (pref, "direita" if pref == "esquerda" else "esquerda")
    if obst_frente is None:
        estado_global, sugerido = "NAO_PRECISA", None
    else:
        sugerido = next((l for l in ordem if lados[l]["estado"] == "PODE_ULTRAPASSAR"), None)
        estado_global = "PODE_ULTRAPASSAR" if sugerido is not None else lados[ordem[0]]["estado"]

    return {
        "estado": estado_global,
        "lado_sugerido": sugerido,
        "lidar_ativo": True,
        "obstaculo_frente": obst_frente,
        "estado_veiculo": ec,
        **lados,
    }


def texto(info, ascii=False):
    if not info:
        return "SEM INFORMACAO" if ascii else "SEM INFORMAÇÃO"
    e = info.get("estado", "SEM_INFORMACAO")
    if e == "NAO_PRECISA":
        return "VIA LIVRE A FRENTE" if ascii else "VIA LIVRE À FRENTE"
    if e == "SEM_INFORMACAO":
        if not info.get("lidar_ativo"):
            return "SEM LIDAR FRONTAL (G01)"
        return "SEM INFORMACAO" if ascii else "SEM INFORMAÇÃO"
    of = info.get("obstaculo_frente") or {}
    dist_txt = f" (obst. a {of['distancia_m']:.1f} m)" if of.get("distancia_m") is not None else ""
    if e == "PODE_ULTRAPASSAR":
        lado = info.get("lado_sugerido") or "esquerda"
        lado_info = info.get(lado) or {}
        lin = "" if lado_info.get("linha_confirmada") else (
            ", confirmar linha" if ascii else ", confirmar linha")
        return f"PODE ULTRAPASSAR ({lado}{lin}){dist_txt}"
    nomes = {
        "BLOQUEADA_FRENTE": "BLOQUEADA A FRENTE (G01)" if ascii else "BLOQUEADA À FRENTE (G01)",
        "BLOQUEADA_ATRAS": "BLOQUEADA ATRAS (G05)" if ascii else "BLOQUEADA ATRÁS (G05)",
        "NAO_PODE_LINHA": "NAO PODE (linha continua)" if ascii else "NÃO PODE (linha contínua)",
        "SEM_FAIXA": "SEM FAIXA AO LADO",
    }
    return nomes.get(e, e) + dist_txt


COR = {
    "NAO_PRECISA": (80, 190, 80),
    "PODE_ULTRAPASSAR": (40, 210, 140),
    "BLOQUEADA_FRENTE": (40, 40, 220),
    "BLOQUEADA_ATRAS": (40, 40, 220),
    "NAO_PODE_LINHA": (40, 140, 220),
    "SEM_FAIXA": (40, 140, 220),
    "SEM_INFORMACAO": (140, 140, 140),
}
