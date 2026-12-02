# -*- coding: utf-8 -*-
"""
tipo_linha.py - Linha contínua ou tracejada, para o aviso de mudança de faixa (G5).

O CLRNet dá a posição das linhas, mas não o tipo, e desenha uma linha tracejada como se fosse contínua.
O tipo vê-se na imagem: ao longo da linha do CLRNet desta imagem que é a da própria faixa (a mais perto da
reta da própria faixa do EstimadorFaixas; a reta suavizada pode estar uns palmos ao lado da pintura, e
ler o asfalto ao lado dava "tracejada" numa linha contínua),
de passo_m em passo_m entre x_ini e x_fim (atrás do carro), cada ponto do chão é projetado na imagem
(geometria do chão plano) e compara-se o brilho da pintura com o do asfalto ao lado (a lado_m para cada
lado, também projetados). Um ponto é "pintado" se for contraste_min níveis mais claro do que o asfalto
dos dois lados; procura-se até deslocamento_deteccao_m para cada lado (a projeção não é exata).
Ao longo da linha vista:
  contínua    pelo menos frac_continua dos pontos pintados, com um troço pintado de pelo menos
              min_continua_m (mais comprido do que um traço: senão, pode ser um traço só);
  tracejada   entre frac_min e frac_max_tracejada pintados, com pelo menos dois traços (min_traco_m),
              um intervalo sem pintura entre eles (min_intervalo_m) e nenhum troço pintado mais comprido do que
              max_traco_m (em Portugal, traços de 2 a 4 m e intervalos de 5 a 10 m; uma linha contínua
              meio tapada ou que se perde ao longe tem um troço pintado comprido e fica "não se sabe");
  None        não se sabe: poucos pontos vistos (min_pontos), linha gasta ou tapada (menos de frac_min),
              ou um padrão que não é nenhum dos dois.
Cada câmara classifica a linha do seu lado; o tipo de cada lado é o mais frequente nas últimas
validade_s (TipoLinhas), para não mudar com uma imagem só.

Uma linha pintada tem estrada dos dois lados: com a área circulável do YOLOP, os pontos em que o asfalto
de um dos lados não é estrada (lancil, passeio, relva) não contam; um lancil, claro como a pintura,
deixaria de parecer uma linha.

Limitações (README, 5.4.3): só há tipo quando há linha do CLRNet desse lado (sem ela, a faixa ao lado vai
"pelo centro" e o tipo fica desconhecido); vê-se a linha só atrás do carro (até ~20 m), não à frente,
onde o tipo pode mudar; sombras, reflexos, pintura gasta, linhas duplas e marcas no chão (setas,
zebrados) podem enganar; e a linha tracejada só diz que a mudança é permitida, não que é segura: numa
estrada de dois sentidos, as câmaras não veem quem vem de frente.
"""
from collections import deque

import cv2
import numpy as np

POR_OMISSAO = {"x_ini": -2.0, "x_fim": -22.0, "passo_m": 0.2, "lado_m": 0.4, "deslocamento_m": 0.25,
               "contraste_min": 25.0, "min_pontos": 25, "frac_min": 0.2, "frac_continua": 0.8,
               "frac_max_tracejada": 0.7, "min_traco_m": 0.6, "max_traco_m": 6.0, "min_intervalo_m": 1.0,
               "deslocamento_deteccao_m": 0.1, "min_comprimento_m": 4.0, "min_continua_m": 10.0,
               "validade_s": 2.0,
               "min_votos": 2}


def parametros(montagem):
    p = dict(POR_OMISSAO)
    p.update(((montagem or {}).get("aviso_faixa") or {}).get("tipo_linha") or {})
    return p


def _brilho(cinza, u, v):
    h, w = cinza.shape
    ui = np.clip(np.round(np.nan_to_num(u)).astype(int), 0, w - 1)
    vi = np.clip(np.round(np.nan_to_num(v)).astype(int), 0, h - 1)
    return cinza[vi, ui].astype(np.float32)


def classificar(cinza, geo, linha, p, mascara_carro=None, detalhe=False, estrada=None):
    """
    Tipo da reta y = a + b x (base_link), de x_ini a x_fim, na imagem cinza (a das deteções: geo =
    GeometriaCamara dela). Ver _classificar.
    """
    a, b = linha
    xs = np.arange(float(p["x_ini"]), float(p["x_fim"]) - 1e-6, -float(p["passo_m"]))
    return _classificar(cinza, geo, xs, a + b * xs, p, float(p["deslocamento_m"]), mascara_carro, detalhe, estrada)


def classificar_deteccao(cinza, geo, pontos, p, mascara_carro=None, detalhe=False, estrada=None):
    """
    Tipo de uma linha do CLRNet desta imagem (pontos (u, v) em píxeis), ao longo do troço que o CLRNet
    viu (entre x_ini e x_fim). Os pontos do CLRNet estão em cima da pintura: procura-se só até
    deslocamento_deteccao_m para o lado. Com menos de min_comprimento_m de linha: None.
    """
    pts = np.asarray(pontos, float)
    x, y, ok = geo.pixel_para_chao(pts[:, 0], pts[:, 1])
    x, y = x[ok], y[ok]
    if len(x) < 2:
        return None, {"pontos": 0}
    ordem = np.argsort(x)
    x, y = x[ordem], y[ordem]
    x_hi, x_lo = min(float(p["x_ini"]), float(x.max())), max(float(p["x_fim"]), float(x.min()))
    if x_hi - x_lo < float(p["min_comprimento_m"]):
        return None, {"pontos": 0}
    xs = np.arange(x_hi, x_lo - 1e-6, -float(p["passo_m"]))
    return _classificar(cinza, geo, xs, np.interp(xs, x, y), p, float(p["deslocamento_deteccao_m"]),
                        mascara_carro, detalhe, estrada)


def _classificar(cinza, geo, xs, ys, p, desl, mascara_carro=None, detalhe=False, estrada=None):
    """
    Tipo da linha que passa nos pontos do chão (xs, ys), de perto para longe, na imagem cinza.
    mascara_carro: a parte da imagem com o próprio carro (bool), onde não se olha; estrada: a área circulável
    do YOLOP (bool): uma linha pintada tem estrada dos dois lados, e os pontos com o asfalto de um dos lados
    fora dela (o lancil e o passeio, a relva) não contam (um lancil é claro como a pintura). Devolve
    ("continua" | "tracejada" | None, {"pontos", "pintada"}); com detalhe, também os pontos amostrados
    ("amostras": u, v, vistos, pintados), para os desenhar.
    """
    h, w = cinza.shape
    cinza = cv2.GaussianBlur(cinza, (3, 3), 0)
    u, v, frente = geo.chao_para_pixel(xs, ys)
    u, v = np.nan_to_num(u, nan=-1.0), np.nan_to_num(v, nan=-1.0)
    ok = frente & (u >= 1) & (u <= w - 2) & (v >= 1) & (v <= h - 2)
    if mascara_carro is not None:
        ok &= ~mascara_carro[np.clip(v.astype(int), 0, h - 1), np.clip(u.astype(int), 0, w - 1)]
    lado = float(p["lado_m"])
    # a posição da linha é aproximada: procura-se a pintura até deslocamento_m para cada lado, e cada posição
    # compara-se com o asfalto a lado_m dela, dos dois lados (a pintura tem de ser mais clara do que os dois)
    contraste = None
    for d in np.arange(-desl, desl + 1e-6, 0.05):
        c = _brilho(cinza, *geo.chao_para_pixel(xs, ys + d)[:2]) - np.maximum(
            _brilho(cinza, *geo.chao_para_pixel(xs, ys + d + lado)[:2]),
            _brilho(cinza, *geo.chao_para_pixel(xs, ys + d - lado)[:2]))
        contraste = c if contraste is None else np.maximum(contraste, c)
    for d in (desl + lado, -desl - lado, lado, -lado):          # o asfalto ao lado também tem de estar na imagem
        uu, vv, ff = geo.chao_para_pixel(xs, ys + d)
        uu, vv = np.nan_to_num(uu, nan=-1), np.nan_to_num(vv, nan=-1)
        ok &= ff & (uu >= 0) & (uu <= w - 1) & (vv >= 0) & (vv <= h - 1)
        if estrada is not None and abs(d) == lado:              # e ser estrada (não lancil, passeio, relva)
            ok &= estrada[np.clip(vv.astype(int), 0, h - 1), np.clip(uu.astype(int), 0, w - 1)]
    pintada = contraste >= float(p["contraste_min"])
    info = {"pontos": int(ok.sum())}
    if detalhe:
        info["amostras"] = (u, v, ok, pintada)
    if ok.sum() < int(p["min_pontos"]):
        return None, info
    seq = pintada[ok]
    frac = float(seq.mean())
    info["pintada"] = round(frac, 2)
    if frac < float(p["frac_min"]):
        return None, info                                     # linha gasta, tapada ou mal posicionada
    # comprimentos dos troços pintados e não pintados (em metros, ao longo da linha vista)
    mudancas = np.flatnonzero(np.diff(seq.astype(int))) + 1
    trocos = np.split(seq, mudancas)
    passo = float(p["passo_m"])
    tracos = [len(t) * passo for t in trocos if t[0]]           # nas pontas, cortados: ficam mais curtos
    if frac >= float(p["frac_continua"]):
        # contínua: também um troço pintado mais comprido do que um traço (senão pode ser um traço só)
        return ("continua" if tracos and max(tracos) >= float(p["min_continua_m"]) else None), info
    intervalos = [len(t) * passo for t in trocos[1:-1] if not t[0]]   # entre dois traços (não nas pontas)
    if frac <= float(p["frac_max_tracejada"]) and len(tracos) >= 2 and float(p["min_traco_m"]) <= max(tracos) \
            <= float(p["max_traco_m"]) and intervalos and max(intervalos) >= float(p["min_intervalo_m"]):
        return "tracejada", info
    return None, info


class TipoLinhas:
    """O tipo da linha da própria faixa de cada lado: o mais frequente nas últimas validade_s."""

    def __init__(self, p):
        self.p = p
        self.votos = {}                # lado -> deque((t_ns, tipo))

    def juntar(self, lado, tipo, t_ns):
        d = self.votos.setdefault(lado, deque())
        d.append((int(t_ns), tipo))
        while d and (t_ns - d[0][0]) / 1e9 > float(self.p["validade_s"]):
            d.popleft()

    def tipo(self, lado, t_ns):
        d = [x for t, x in self.votos.get(lado, ()) if 0 <= (t_ns - t) / 1e9 <= float(self.p["validade_s"]) and x]
        if len(d) < int(self.p["min_votos"]):
            return None
        valores, n = np.unique(d, return_counts=True)
        return str(valores[np.argmax(n)])

    def limpar(self):
        self.votos = {}
