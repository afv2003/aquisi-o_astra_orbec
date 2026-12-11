# -*- coding: utf-8 -*-
"""
aviso_saida_faixa.py - Aviso de saída de faixa (Lane Departure Warning) com as câmaras laterais (G5).

As câmaras laterais veem, de cada lado, a linha da própria faixa junto ao carro (é o que um condutor
vê no retrovisor quando se encosta à linha). As linhas detetadas (CLRNet) são projetadas no chão
(geometria aproximada, chão plano: grelha_local.linhas_no_chao) e ajustadas a uma reta
y = a + b x no base_link (aviso_faixa.EstimadorFaixas, o mesmo do aviso de mudança de faixa). Daí:

  distância à linha   o espaço entre o lado do carro (carro.largura / 2) e a linha, no ponto do carro
                      mais perto dela (da traseira à frente: com a linha inclinada em relação ao carro,
                      a frente ou a traseira chega primeiro). Aproximada (geometria do chão);
  tempo até à linha   (TLC, time to line crossing) se a distância está a diminuir: distância / ritmo a
                      que diminui, numa reta de mínimos quadrados das últimas amostras (janela_s).

Estado de cada lado (o mais grave primeiro):
  A_PISAR       a linha está debaixo do carro (distância <= 0): o carro está a sair da faixa;
  PERTO         a menos de limiar_perto_m da linha;
  A_APROXIMAR   a aproximar-se da linha, a menos de tlc_aviso_s de lhe chegar;
  OK            longe da linha e sem se aproximar;
  SEM_LINHA     a linha desse lado não é vista (sem linhas pintadas, ou a deteção falhou).
Com a faixa desse lado OCUPADA (aviso de mudança de faixa), uma saída para esse lado é PERIGO.

Sem linha do CLRNet desse lado (ou longe demais), usa-se a BERMA: a borda da área circulável do YOLOP
na grelha local (borda_circulavel), só para este aviso (não é desenhada). Para cada x atrás do carro
(berma_x_min a berma_x_max, de berma_passo em berma_passo), anda-se na grelha para o lado, a partir
do eixo do carro: a borda é onde o chão circulável acaba. Uma berma NOVA precisa de pelo menos
berma_min_livre_m de chão circulável antes dela (sem isto, um YOLOP que falha o asfalto junto ao carro
punha a "borda" debaixo dele); uma berma que já se segue precisa só de uma célula, desde que esteja a
menos de berma_janela_m da anterior: assim acompanha o carro a aproximar-se dela até a pisar. Um veículo
ou chão não visto pelo caminho invalida esse x. Os pontos ajustam-se a uma
reta (sem os que se afastam mais de berma_residuo_m), com pelo menos berma_min_pontos dos x e quase
paralela ao carro (inclinação <= berma_max_inclinacao). A berma vale validade_berma_s, como as linhas, e
obedece à mesma restrição de distância (distancia_max_m) que as linhas. O CLRNet tem sempre prioridade.
No vídeo real, a berma deu a linha em mais 4 a 32% das imagens, consoante o trecho e o lado, sem
alarmes falsos (README, 5.4.4).

Sem linha nem berma desse lado, mas com a estrada da parte 2 (/estrada/centro, a linha de centro da faixa
do carro; estrada_local.py), a linha é a borda da faixa (a largura_faixa / 2 do centro, junto ao carro):
"fonte": "estrada" no JSON. Por ordem: linhas (a pintura que se vê), berma (a borda que se vê) e
estrada (o mapa); todas com a mesma distância máxima (distancia_max_m).

Não se sabe se a saída é intencional (pisca): sem o estado do pisca (CAN do carro, ou outro grupo), o
aviso dispara também numa mudança de faixa voluntária.
"""
from collections import deque

import numpy as np

LADOS = ("esquerda", "direita")
SINAL = {"esquerda": 1.0, "direita": -1.0}
POR_OMISSAO = {"limiar_perto_m": 0.3, "tlc_aviso_s": 1.0, "janela_s": 1.0, "min_amostras": 3,
               "min_ritmo_m_s": 0.05, "distancia_max_m": 2.5,
               # berma (borda da área circulável), quando não há linha do CLRNet
               "usar_berma": True, "berma_x_min": -10.0, "berma_x_max": -2.0, "berma_passo": 0.4,
               "berma_min_livre_m": 0.8, "berma_min_pontos": 0.5, "berma_residuo_m": 0.3,
               "berma_max_inclinacao": 0.1, "berma_janela_m": 0.4, "validade_berma_s": 1.5}
ORDEM = {"A_PISAR": 4, "PERTO": 3, "A_APROXIMAR": 2, "OK": 1, "SEM_LINHA": 0}


def parametros(montagem):
    p = dict(POR_OMISSAO)
    p.update((montagem or {}).get("aviso_saida_faixa") or {})
    return p


def borda_circulavel(grelha, grelha_atual, veiculos, lado, p, anterior=None):
    """A berma de um lado: reta y = a + b x (base_link) da borda da área circulável, ou None.
    grelha: GrelhaLocal; grelha_atual: grelha combinada; veiculos: células com veículos (pegadas);
    anterior: a berma anterior (a, b), para a seguir. Só procura até à distância máxima do aviso (lado do
    carro + distancia_max_m)."""
    from . import grelha_local
    s = SINAL[lado]
    ys = np.arange(grelha.res / 2, grelha.carro[2] / 2 + float(p["distancia_max_m"]) + grelha.res, grelha.res)
    xs = np.arange(float(p["berma_x_min"]), float(p["berma_x_max"]) + 1e-6, float(p["berma_passo"]))
    # uma berma nova precisa de berma_min_livre_m de chão circulável antes dela; uma que já se segue, só de
    # uma célula, mas perto da anterior (assim acompanha o carro a aproximar-se dela)
    min_livre = 1 if anterior else int(np.ceil(float(p["berma_min_livre_m"]) / grelha.res - 1e-6))
    pontos = []
    for x in xs:
        j = int((x - grelha.x_min) / grelha.res)
        if not 0 <= j < grelha_atual.shape[1]:
            continue
        livre = 0
        for y in ys:
            i = int((s * y - grelha.y_min) / grelha.res)
            if not 0 <= i < grelha_atual.shape[0] or veiculos[i, j]:
                break
            v = grelha_atual[i, j]
            if v == grelha_local.DESCONHECIDO:
                if livre:
                    break                     # chão não visto a meio: não se sabe onde acaba
                continue                      # junto ao carro (o próprio carro na imagem): ainda não visto
            if v == grelha_local.LIVRE:
                livre += 1
                continue
            yb = s * (y - grelha.res / 2)
            if livre >= min_livre and (anterior is None
                                       or abs(yb - (anterior[0] + anterior[1] * x)) <= float(p["berma_janela_m"])):
                pontos.append((x, yb))        # não circulável depois de chão circulável desde o carro
            break
    n_min = float(p["berma_min_pontos"]) * len(xs)
    if len(pontos) < n_min:
        return None
    pts = np.array(pontos)
    for _ in range(2):                        # sem os pontos que se afastam da reta
        b, a = np.polyfit(pts[:, 0], pts[:, 1], 1)
        pts = pts[np.abs(pts[:, 1] - (a + b * pts[:, 0])) < float(p["berma_residuo_m"])]
        if len(pts) < n_min:
            return None
    b, a = np.polyfit(pts[:, 0], pts[:, 1], 1)
    if abs(b) > float(p["berma_max_inclinacao"]):
        return None
    return float(a), float(b)


class AvisoSaida:
    def __init__(self, p, carro, largura_faixa=3.5):
        """carro: (trás, frente, largura) em m (GrelhaLocal.carro); largura_faixa: para a borda da faixa
        pela estrada."""
        self.p = p
        self.largura_faixa = float(largura_faixa)
        self.tras, self.frente, self.largura = carro
        self.hist = {lado: deque() for lado in LADOS}
        self.berma = {}            # lado -> (a, b, t_ns): a última berma encontrada
        self.fonte = {}            # lado -> fonte da última distância ("linhas" / "berma")

    def _distancia(self, linha, lado):
        """Distância do lado do carro à reta, no ponto do carro mais perto dela."""
        a, b = linha
        return min(SINAL[lado] * (a + b * x) for x in (self.tras, self.frente)) - self.largura / 2

    def avaliar(self, estimador, t_ns, mudanca=None, estrada=None, grelha=None, grelha_atual=None, veiculos=None,
                estado_carro=None, p_estado=None):
        """estimador: aviso_faixa.EstimadorFaixas (as linhas da própria faixa, de cada lado, sempre
        estimadas, qualquer que seja o modo_faixa); mudanca: o aviso de mudança de faixa (para o PERIGO);
        estrada: EstradaLocal recente (ou None), sem linha nem berma desse lado; grelha, grelha_atual,
        veiculos: a grelha local, para a berma quando não há linha (None = sem berma);
        estado_carro: resumo de estado_veiculo.EstadoVeiculo (velocidade e direção CAN do G07)."""
        t_s = t_ns / 1e9
        d_max = float(self.p["distancia_max_m"])
        ec = estado_carro if (estado_carro or {}).get("ativo") else None
        v_carro = ec.get("velocidade_m_s") if ec else None
        dir_graus = ec.get("direcao_graus") if ec else None
        v_min = float((p_estado or {}).get("vel_min_saida_faixa_m_s", 3.0))
        dir_int = float((p_estado or {}).get("direcao_intencional_graus", 4.0))
        res = {}
        for lado in LADOS:
            info = {"estado": "SEM_LINHA"}
            h = self.hist[lado]
            linha, fonte = estimador._recente((lado, "interior"), t_ns), "linhas"
            if linha is not None and self._distancia(linha, lado) > d_max:
                linha = None                        # a linha "interior" está longe: não é a da faixa
            if linha is None and self.p.get("usar_berma", True) and grelha is not None:
                g = self.berma.get(lado)
                recente = g is not None and 0 <= (t_ns - g[2]) / 1e9 <= float(self.p["validade_berma_s"])
                berma = borda_circulavel(grelha, grelha_atual, veiculos, lado, self.p, g[:2] if recente else None)
                if berma is not None:
                    self.berma[lado] = g = (*berma, t_ns)
                if g is not None and 0 <= (t_ns - g[2]) / 1e9 <= float(self.p["validade_berma_s"]) \
                        and self._distancia(g[:2], lado) <= d_max:      # a mesma restrição de distância
                    linha, fonte = g[:2], "berma"
            if linha is None and estrada is not None:
                reta = estrada.reta_local(SINAL[lado] * self.largura_faixa / 2, self.tras - 2.0, self.frente + 2.0)
                if reta is not None and self._distancia(reta, lado) <= d_max:
                    linha, fonte = reta, "estrada"
            if linha is None:
                h.clear()
                res[lado] = info
                continue
            if self.fonte.get(lado) != fonte:       # mudou de fonte: o ritmo de aproximação recomeça
                h.clear()
            self.fonte[lado] = fonte
            a, b = linha
            dist = self._distancia(linha, lado)
            h.append((t_s, dist))
            while h and t_s - h[0][0] > float(self.p["janela_s"]):
                h.popleft()
            tlc = None
            if len(h) >= int(self.p["min_amostras"]) and h[-1][0] - h[0][0] > 0.2:
                t = np.array([v[0] for v in h])
                ritmo = np.polyfit(t - t[0], np.array([v[1] for v in h]), 1)[0]     # m/s (< 0: a aproximar)
                if ritmo < -float(self.p["min_ritmo_m_s"]) and dist > 0:
                    tlc = dist / -ritmo
            info.update(distancia_m=round(float(dist), 2), tlc_s=round(float(tlc), 2) if tlc is not None else None,
                        linha=[round(a, 3), round(b, 4)], fonte=fonte)
            if dist <= 0:
                info["estado"] = "A_PISAR"
            elif dist < float(self.p["limiar_perto_m"]):
                info["estado"] = "PERTO"
            elif tlc is not None and tlc < float(self.p["tlc_aviso_s"]):
                info["estado"] = "A_APROXIMAR"
            else:
                info["estado"] = "OK"
            ocupada = (mudanca or {}).get(lado, {}).get("estado") == "OCUPADA"
            em_alerta = info["estado"] in ("A_PISAR", "PERTO", "A_APROXIMAR")
            if em_alerta and v_carro is not None and abs(v_carro) < v_min and not ocupada:
                info["estado"] = "OK"
                info["suprimido"] = "baixa_velocidade"
                em_alerta = False
            if em_alerta and dir_graus is not None and SINAL[lado] * float(dir_graus) >= dir_int:
                info["manobra_intencional"] = True
            info["perigo"] = bool(ocupada and em_alerta)
            res[lado] = info
        return res

    def limpar(self):
        for h in self.hist.values():
            h.clear()
        self.berma, self.fonte = {}, {}


def texto(info, ascii=False):
    e = info.get("estado", "SEM_LINHA")
    if e == "SEM_LINHA":
        return "SEM LINHA"
    d = info.get("distancia_m")
    berma = info.get("fonte") == "berma"            # sem linha do CLRNet: a borda da área circulável
    fonte = f", {info['fonte']}" if info.get("fonte") in ("berma", "estrada") else ""
    if e == "A_PISAR":
        t = "A PISAR A BERMA" if berma else "A PISAR A LINHA"
    elif e == "PERTO":
        t = f"PERTO ({d:.1f} m{fonte})"
    elif e == "A_APROXIMAR":
        t = f"A APROXIMAR ({info['tlc_s']:.1f} s, {d:.1f} m{fonte})"
    else:
        t = f"OK ({d:.1f} m{fonte})"
    if info.get("perigo"):
        t += " + FAIXA OCUPADA"
    return t


COR = {"OK": (80, 190, 80), "A_APROXIMAR": (0, 200, 255), "PERTO": (0, 140, 255), "A_PISAR": (40, 40, 220),
       "SEM_LINHA": (140, 140, 140)}
