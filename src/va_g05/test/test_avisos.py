# -*- coding: utf-8 -*-
"""
Testes da decisão local (grelha local e os três avisos) com cenas sintéticas.

Não há câmaras no CI (nem simulador de câmaras): as "deteções" de cada imagem são geradas a partir de
uma cena no chão (linhas da estrada a ±1,75 m e ±5,25 m, veículos como caixas de 4,5 x 1,8 x 1,5 m),
projetada nas duas câmaras com a montagem e a calibração do config/ (as mesmas do online e do offline).
O que se testa é o que vem depois dos modelos: decisao.DecisaoLocal (grelha, faixas, seguimento, TTC,
avisos), que é o mesmo código no online (processar_tempo_real.py) e no offline (processar_bag.py).

    python3 -m pytest -q src/va_g05/test          (no Docker: /ws/src; README, secção 1.7)
"""
import sys
from pathlib import Path

import numpy as np
import pytest

try:
    import va_g05  # noqa: F401  (no Docker: instalado pelo colcon)
except ImportError:                                   # fora do Docker: a partir do código-fonte
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from va_g05 import aviso_colisao, aviso_faixa, aviso_saida_faixa, caminhos, decisao, geometria, leitura_bag, tipo_linha

LARGURA, ALTURA = 640, 480
MONTAGEM = geometria.carregar_montagem()
# as cenas sintéticas não desenham o próprio carro: sem a mascara_carro (é do vídeo real)
MONTAGEM["camaras"] = {c: {k: v for k, v in m.items() if k != "mascara_carro"} for c, m in MONTAGEM["camaras"].items()}
K = geometria.matriz_intrinseca(leitura_bag.carregar_calibracao_yaml(caminhos.calibracao(5)), LARGURA, ALTURA, True)
VV, UU = np.mgrid[0:ALTURA, 0:LARGURA]


def _projetar(geo, x, y, z):
    p = np.stack([np.asarray(x, float) - geo.t[0], np.asarray(y, float) - geo.t[1],
                  np.asarray(z, float) - geo.t[2]], -1)
    c = p @ geo.r_otico
    uvw = c @ geo.k.T
    return uvw[..., 0] / c[..., 2], uvw[..., 1] / c[..., 2], c[..., 2] > 0.1


def _cena(d, t_ns, desvio=0.0, veiculos=(), linhas=True, bordas=(5.25, -5.25), pintura=None):
    """desvio: carro deslocado para a esquerda (m); veiculos: [(x da frente, y do centro)] no base_link;
    bordas: y das bordas da estrada (esquerda, direita), com o carro no centro; pintura: {lado: "continua"
    / "tracejada"}: a imagem (asfalto cinzento, linhas da própria faixa pintadas a branco, 15 cm, traços
    de 3 m com 9 m de intervalo) para o tipo da linha (None = sem imagem)."""
    res = None
    for cam in ("5", "8"):
        geo = d.grelha.geometria(cam, K)[0]
        x, y, ok = geo.pixel_para_chao(UU, VV)
        estrada = ok & (y < bordas[0] - desvio) & (y > bordas[1] - desvio)
        caixas = []
        for xf, yc in veiculos:
            xs = np.array([xf, xf, xf, xf, xf - 4.5, xf - 4.5])
            ys = np.array([yc - .9, yc + .9, yc - .9, yc + .9, yc - .9, yc + .9])
            u, v, frente = _projetar(geo, xs, ys, np.array([0, 0, 1.5, 1.5, 0, 0]))
            if not frente.all():
                continue
            x1, x2, y1, y2 = u.min(), u.max(), v.min(), v.max()
            if x2 < 0 or x1 > LARGURA - 1 or y2 < 0 or y1 > ALTURA - 1:
                continue
            x1, x2, y1, y2 = max(x1, 0), min(x2, LARGURA - 1), max(y1, 0), min(y2, ALTURA - 1)
            if x2 - x1 < 8:
                continue
            caixas.append((x1, y1, x2, y2, "car", 0.9))
            estrada &= ~((UU >= x1) & (UU <= x2) & (VV >= y1) & (VV <= y2))
        lin = []
        if linhas:
            for yl in (1.75, 5.25, -1.75, -5.25):
                xs = np.linspace(-22, 0, 30)
                ys = np.full_like(xs, yl - desvio)
                u, v, frente = geo.chao_para_pixel(xs, ys)
                sel = frente & (u >= 0) & (u < LARGURA) & (v >= 0) & (v < ALTURA) & (geo.distancia(xs, ys) >= 2.5)
                if sel.sum() >= 3:
                    lin.append(np.stack([u[sel], v[sel]], 1))
        img = None
        if pintura is not None:
            img = np.full((ALTURA, LARGURA), 90, np.uint8)
            for lado, yl in (("esquerda", 1.75), ("direita", -1.75)):
                tipo = pintura.get(lado)
                if tipo:
                    m = ok & (np.abs(y - (yl - desvio)) < 0.075)
                    if tipo == "tracejada":
                        m &= np.mod(x, 12.0) < 3.0
                    img[m] = 220
        res = d.atualizar(cam, K, LARGURA, ALTURA, t_ns, estrada, caixas, lin, img)
    return res


def _correr(n, cena, modo_faixa=None, passo=0.1):
    m = dict(MONTAGEM)
    if modo_faixa:
        m["aviso_faixa"] = {**(MONTAGEM.get("aviso_faixa") or {}), "modo_faixa": modo_faixa}
    d = decisao.DecisaoLocal(m)
    historico = []
    for i in range(n):
        historico.append(_cena(d, 10**18 + int(i * passo * 1e9), **cena(i * passo)))
    return historico


# ------------------------------------------------------------------ grelha local (contrato da aula 10)
def test_grelha_contrato():
    r = _correr(1, lambda t: dict(veiculos=[(-9, -3.5)]))[-1]
    g = r["grelha"]
    p = MONTAGEM["grelha"]
    assert g.dtype == np.int8
    assert g.shape == (round((p["y_max"] - p["y_min"]) / p["resolucao"]),
                       round((p["x_max"] - p["x_min"]) / p["resolucao"]))
    assert set(np.unique(g)) <= {-1, 0, 100}
    assert (g == 0).any() and (g == 100).any() and (g == -1).any()


# ------------------------------------------------------------------ mudança de faixa
@pytest.mark.parametrize("modo", ["auto", "centro"])
def test_faixa_direita_ocupada(modo):
    """Carro 0,6 m à esquerda do centro; veículo na faixa da direita, 9 m atrás."""
    r = _correr(3, lambda t: dict(desvio=0.6, veiculos=[(-9, -4.1)]), modo)[-1]
    assert r["faixa"]["direita"]["estado"] == "OCUPADA"
    assert r["faixa"]["esquerda"]["estado"] == "LIVRE"
    assert r["faixa"]["direita"]["faixa"] == ("linhas" if modo == "auto" else "centro")


def test_faixa_segunda_faixa_nao_conta_com_linhas():
    """Carro 0,5 m à esquerda; veículo na 2.ª faixa à esquerda: pelas linhas, a faixa ao lado está livre."""
    r = _correr(3, lambda t: dict(desvio=0.5, veiculos=[(-10, 6.0)]))[-1]
    assert r["faixa"]["esquerda"]["estado"] == "LIVRE"


def test_faixa_sem_linhas():
    sem = _correr(3, lambda t: dict(linhas=False), "linhas")[-1]
    assert {i["estado"] for i in sem["faixa"].values()} == {"SEM_INFORMACAO"}
    auto = _correr(3, lambda t: dict(linhas=False), "auto")[-1]
    assert {i["faixa"] for i in auto["faixa"].values()} == {"centro"}


def test_faixa_veiculo_a_aproximar():
    """Veículo na faixa da esquerda a aproximar-se 5 m/s: OCUPADA, com o tempo até chegar."""
    r = _correr(25, lambda t: dict(veiculos=[(-28 + 5 * t, 3.5)]))[-1]
    esq = r["faixa"]["esquerda"]
    assert esq["estado"] == "OCUPADA"
    assert "aproxima-se" in aviso_faixa.texto(esq)


@pytest.mark.parametrize("x_frente", [1.0, 0.0, -1.0])
def test_faixa_veiculo_ja_ao_lado(x_frente):
    """Veículo na faixa da esquerda já ao lado do carro: a caixa sai pela borda de fora da imagem e,
    mesmo assim, a faixa fica OCUPADA (ângulo morto) e o aviso de colisão põe-no nessa faixa."""
    r = _correr(3, lambda t: dict(veiculos=[(x_frente, 3.5)]))[-1]
    esq = r["faixa"]["esquerda"]
    assert esq["estado"] == "OCUPADA" and esq["angulo_morto"]
    assert [o["zona"] for o in r["colisao"]["objetos"]] == ["esquerda"]


def test_faixa_ocupada_mantida_depois_de_passar():
    """O veículo ultrapassa-nos e sai do campo de visão (as câmaras não veem o lado da frente do carro):
    a faixa continua OCUPADA durante manter_ocupada_s e depois fica LIVRE."""
    h = _correr(30, lambda t: dict(veiculos=[(-1.0, 3.5)] if t < 1.0 else []))
    manter = MONTAGEM["aviso_faixa"]["manter_ocupada_s"]
    assert h[12]["faixa"]["esquerda"]["estado"] == "OCUPADA"                  # 0,3 s depois
    assert "visto há" in aviso_faixa.texto(h[12]["faixa"]["esquerda"])
    assert h[int(10 * (1.0 + manter)) + 2]["faixa"]["esquerda"]["estado"] == "LIVRE"


@pytest.mark.parametrize("pintura,pode", [({"esquerda": "tracejada", "direita": "continua"}, (True, False)),
                                          ({"esquerda": "continua", "direita": "tracejada"}, (False, True)),
                                          (None, (None, None))])
def test_faixa_livre_pode_mudar_pelo_tipo_de_linha(pintura, pode):
    """LIVRE - PODE MUDAR com linha tracejada, NÃO PODE MUDAR com contínua; sem imagem, não se sabe."""
    r = _correr(5, lambda t: dict(pintura=pintura))[-1]
    for lado, esperado in zip(("esquerda", "direita"), pode):
        info = r["faixa"][lado]
        assert info["estado"] == "LIVRE" and info["pode_mudar"] is esperado
        txt = aviso_faixa.texto(info)
        assert txt.startswith("LIVRE - ") and (("NÃO PODE" in txt) if esperado is False else
                                               ("PODE MUDAR" in txt) if esperado else "desconhecido" in txt or "não se sabe" in txt)


def test_faixa_sem_linhas_tipo_desconhecido():
    """Sem linhas do CLRNet (faixa pelo centro), o tipo não se sabe, mesmo com a pintura na imagem."""
    r = _correr(5, lambda t: dict(linhas=False, pintura={"esquerda": "continua", "direita": "continua"}))[-1]
    assert {i["pode_mudar"] for i in r["faixa"].values()} == {None}


def test_tipo_linha_classificar():
    """O classificador sozinho: contínua, tracejada, e nada pintado (None)."""
    d = decisao.DecisaoLocal(MONTAGEM)
    geo = d.grelha.geometria("5", K)[0]
    x, y, ok = geo.pixel_para_chao(UU, VV)
    for tipo in ("continua", "tracejada", None):
        img = np.full((ALTURA, LARGURA), 90, np.uint8)
        if tipo:
            m = ok & (np.abs(y - 1.75) < 0.075) & ((np.mod(x, 12.0) < 3.0) if tipo == "tracejada" else True)
            img[m] = 220
        assert tipo_linha.classificar(img, geo, (1.75, 0.0), d.p_tipo)[0] == tipo


def test_tipo_linha_traco_comprido_nao_e_continua():
    """Traços compridos (11 m) com intervalos curtos (3 m), como nas autoestradas: nunca "contínua"; e o
    voto de uma imagem com uma interrupção impede "contínua" nas seguintes (não se sabe)."""
    d = decisao.DecisaoLocal(MONTAGEM)
    geo = d.grelha.geometria("5", K)[0]
    x, y, ok = geo.pixel_para_chao(UU, VV)
    img = np.full((ALTURA, LARGURA), 90, np.uint8)
    img[ok & (np.abs(y - 1.75) < 0.075) & (np.mod(x, 14.0) < 11.0)] = 220
    assert tipo_linha.classificar(img, geo, (1.75, 0.0), d.p_tipo)[0] != "continua"
    votos = tipo_linha.TipoLinhas(d.p_tipo)
    for i, t in enumerate(("interrompida", "continua", "continua")):
        votos.juntar("esquerda", t, int(i * 0.5e9))
    assert votos.tipo("esquerda", int(1.0e9)) is None
    votos.limpar()
    for i, t in enumerate(("tracejada", "tracejada")):
        votos.juntar("esquerda", t, int(i * 0.5e9))
    assert votos.tipo("esquerda", int(1.6e9)) == "tracejada" and votos.idade("esquerda", int(1.6e9)) == 1.1


# ------------------------------------------------------------------ saída de faixa
def test_saida_a_derivar():
    h = _correr(30, lambda t: dict(desvio=0.3 * t))
    assert h[0]["saida"]["esquerda"]["estado"] == "OK"
    assert h[-1]["saida"]["esquerda"]["estado"] in ("PERTO", "A_PISAR")
    assert h[-1]["saida"]["direita"]["estado"] == "OK"


def test_saida_com_faixa_ocupada_e_perigo():
    r = _correr(30, lambda t: dict(desvio=0.3 * t, veiculos=[(-4, 3.5 - 0.3 * t)]))[-1]
    assert r["saida"]["esquerda"].get("perigo")
    assert "FAIXA OCUPADA" in aviso_saida_faixa.texto(r["saida"]["esquerda"])


def test_saida_pela_berma_sem_linhas():
    """Sem linhas do CLRNet e a estrada a acabar a 1,75 m à esquerda (faixa junto à berma): a saída de
    faixa usa a borda da área circulável (fonte berma), e o carro a derivar chega a PERTO / A PISAR."""
    h = _correr(30, lambda t: dict(desvio=0.3 * t, linhas=False, bordas=(1.75, -5.25)))
    esq = h[0]["saida"]["esquerda"]
    assert esq["estado"] == "OK" and esq["fonte"] == "berma" and abs(esq["distancia_m"] - 1.0) < 0.2
    assert "berma" in aviso_saida_faixa.texto(esq)
    assert h[-1]["saida"]["esquerda"]["estado"] in ("PERTO", "A_PISAR")   # segue a berma até junto ao carro
    assert h[-1]["saida"]["esquerda"]["fonte"] == "berma"
    assert {x["saida"]["direita"]["estado"] for x in h} == {"SEM_LINHA"}   # berma a 4,5 m: longe demais


def test_saida_linhas_tem_prioridade_sobre_a_berma():
    r = _correr(3, lambda t: dict(bordas=(1.75, -5.25)))[-1]
    assert r["saida"]["esquerda"]["fonte"] == "linhas"


# ------------------------------------------------------------------ colisão
def test_colisao_veiculo_a_aproximar_atras():
    """Veículo na própria faixa a aproximar-se 8 m/s de 25 m: AVISO e depois PERIGO."""
    h = _correr(25, lambda t: dict(veiculos=[(-25 + 8 * t, 0.0)]))
    estados = [x["colisao"]["estado"] for x in h]
    assert "AVISO" in estados
    assert estados[-1] == "PERIGO"
    ttc = h[-1]["colisao"]["objeto"]["ttc_s"]
    assert 0.3 < ttc < 1.8           # real: 0,9 s (tremor das caixas e janela de 1,5 s)


@pytest.mark.parametrize("cena,final", [
    (lambda t: dict(veiculos=[(-8 - 4 * t, 0.0)]), "LIVRE"),             # afasta-se
    (lambda t: dict(veiculos=[(-25 + 8 * t, 7.0)]), "LIVRE"),            # aproxima-se duas faixas ao lado
    (lambda t: dict(veiculos=[(-7.0, 0.0)]), "ATENCAO"),                 # segue colado, sem se aproximar
])
def test_colisao_sem_aviso(cena, final):
    """Nunca AVISO nem PERIGO; no fim, LIVRE (ou ATENÇÃO, para quem segue colado atrás)."""
    h = _correr(20, cena)
    assert max(aviso_colisao.NIVEL[x["colisao"]["estado"]] for x in h) <= aviso_colisao.NIVEL["ATENCAO"]
    assert h[-1]["colisao"]["estado"] == final


# ------------------------------------------------------------------ corte do topo do CLRNet
def test_corte_linhas():
    """Corte de cada câmara (montagem_camaras.yaml); "horizonte": o da câmara; "modelo": None."""
    assert geometria.corte_linhas(MONTAGEM, "5", K, ALTURA) == 0.16
    assert geometria.corte_linhas(MONTAGEM, "8", K, ALTURA) == 0.46
    m = {"camaras": {"5": {**MONTAGEM["camaras"]["5"], "corte_linhas": "horizonte"},
                     "8": {**MONTAGEM["camaras"]["8"], "corte_linhas": "modelo"}}}
    assert 0.08 < geometria.corte_linhas(m, "5", K, ALTURA) < 0.16
    assert geometria.corte_linhas(m, "8", K, ALTURA) is None


# --------------------------------------------------------------------------- resumo dos avisos
def _r(faixa_esq="LIVRE", saida_dir="OK", colisao="LIVRE", **extra):
    return {"faixa": {"esquerda": {"estado": faixa_esq, **extra}, "direita": {"estado": "SEM_FAIXA"}},
            "saida": {"esquerda": {"estado": "OK", "distancia_m": 1.2},
                      "direita": {"estado": saida_dir, "distancia_m": 0.2 if saida_dir == "PERTO" else 1.0}},
            "colisao": {"estado": colisao, "zona": "atras" if colisao != "LIVRE" else None, "objetos": []}}


def test_resumo_avisos_estados_e_episodios():
    """Estados contados por imagem; imagens seguidas do mesmo aviso juntam-se num alerta (o nível mais grave);
    só os de nível 2 ou 3 ficam na lista, com o instante desde o início."""
    from va_g05 import resumo_avisos
    ra = resumo_avisos.ResumoAvisos()
    t0 = 10_000_000_000
    seq = [_r(), _r("OCUPADA"), _r("OCUPADA", angulo_morto=True), _r("OCUPADA"), _r(), _r(), _r(), _r(),
           _r(saida_dir="PERTO"), _r(colisao="PERIGO"), _r()]
    for i, r in enumerate(seq):                       # uma imagem a cada 0,5 s
        ra.juntar(r, t0 + i * 500_000_000)
    res = ra.para_json(t0)
    assert res["imagens"] == len(seq)
    assert res["estados"]["faixa"]["esquerda"] == {"LIVRE": 8, "OCUPADA": 3}
    assert res["estados"]["faixa"]["direita"] == {"SEM_FAIXA": 11}
    assert res["estados"]["colisao"] == {"LIVRE": 10, "PERIGO": 1}
    ev = {(e["aviso"], e["lado"]): e for e in res["eventos"]}
    assert ev[("faixa", "esquerda")]["nivel"] == 2 and ev[("faixa", "esquerda")]["t_s"] == 0.5
    assert ev[("faixa", "esquerda")]["duracao_s"] == 1.0
    assert ev[("saida", "direita")]["nivel"] == 2
    assert ev[("colisao", "atras")]["nivel"] == 3 and ev[("colisao", "atras")]["t_s"] == 4.5
    assert res["episodios"]["faixa"] == {"2": 1}
    todos = resumo_avisos.juntar_resumos([res, res])
    assert todos["imagens"] == 2 * len(seq) and len(todos["eventos"]) == 2 * len(res["eventos"])


def test_resumo_avisos_separa_episodios_afastados():
    """Dois alertas do mesmo aviso separados por mais de 1 s são dois episódios; os de nível 1 só se contam."""
    from va_g05 import resumo_avisos
    ra = resumo_avisos.ResumoAvisos()
    for t_s, e in ((0, "OCUPADA"), (0.5, "LIVRE"), (2.0, "OCUPADA"), (2.5, "LIVRE"), (4.0, "LIVRE")):
        ra.juntar(_r(e), int(t_s * 1e9))
    res = ra.para_json(0)
    assert res["episodios"]["faixa"] == {"1": 2}
    assert res["eventos"] == []
