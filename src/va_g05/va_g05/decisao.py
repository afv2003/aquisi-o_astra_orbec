# -*- coding: utf-8 -*-
"""
decisao.py - Decisão local: grelha local e os três avisos, a partir das deteções de cada imagem.

O mesmo código no online (processar_tempo_real.py, que publica os resultados em tópicos ROS) e no
offline (processar_bag.py, que os mostra na vista de cima), para os dois darem o mesmo:
  grelha local          grelha_local.py   (nav_msgs/OccupancyGrid para o planeador A* comum)
  faixas                aviso_faixa.py    (EstimadorFaixas: pela estrada da parte 2, pelas linhas
                                           detetadas ou pelo centro)
  estrada (parte 2)     estrada_local.py  (/estrada/centro em Frenet, se houver e for recente)
  seguimento + TTC      seguimento.py     (objetos do YOLO seguidos entre imagens; tempo até contacto)
  mudança de faixa      aviso_faixa.py
  saída de faixa        aviso_saida_faixa.py
  colisão               aviso_colisao.py
Os parâmetros estão no config/montagem_camaras.yaml (secções grelha, aviso_faixa, aviso_saida_faixa,
aviso_colisao e seguimento).
"""
import cv2
import numpy as np

from . import aviso_colisao
from . import aviso_faixa
from . import aviso_saida_faixa
from . import estrada_local
from . import grelha_local
from . import lidar_traseiro
from . import seguimento
from . import tipo_linha


class DecisaoLocal:
    def __init__(self, montagem):
        self.montagem = montagem
        self.grelha = grelha_local.GrelhaLocal(montagem)
        self.p_faixa = aviso_faixa.parametros(montagem)
        self.p_saida = aviso_saida_faixa.parametros(montagem)
        self.p_colisao = aviso_colisao.parametros(montagem)
        self.p_seguimento = dict(montagem.get("seguimento") or {})
        self.p_lidar = lidar_traseiro.parametros(montagem)
        self.faixas = aviso_faixa.EstimadorFaixas(self.p_faixa)
        self.saida = aviso_saida_faixa.AvisoSaida(self.p_saida, self.grelha.carro, self.p_faixa["largura_faixa"])
        self.estrada = None         # EstradaLocal (parte 2: /estrada/centro), a mais recente
        self.seguidor_lidar = lidar_traseiro.SeguidorLidar(self.p_lidar, self.grelha.carro)
        self._lidar_objetos = None       # (objetos seguidos no base_link, stamp_ns)
        self._lidar_obstaculos = None    # (pontos Nx2 no base_link, stamp_ns)
        self._lidar_estrada = None       # (pontos Nx2 no base_link, stamp_ns)
        self.seguidores = {}
        self.linhas = {}            # câmara -> (linhas no chão, stamp_ns)
        self.objetos = {}           # câmara -> (objetos seguidos, stamp_ns)
        self.geos = {}              # câmara -> GeometriaCamara (posição na vista de cima)
        self.alturas = {}           # câmara -> altura da imagem (px)
        self.memoria_faixa = {}     # lado -> último OCUPADA (aviso_faixa: manter_ocupada_s)
        self.p_tipo = tipo_linha.parametros(montagem)
        self.tipos = tipo_linha.TipoLinhas(self.p_tipo)    # linha contínua / tracejada de cada lado

    def _recentes(self, d, t_ns):
        v = self.grelha.validade_ns
        return {c: x for c, (x, t) in d.items() if abs(t_ns - t) <= v}

    def atualizar_estrada(self, xs, ys, t_ns):
        """A estrada da parte 2 (/estrada/centro: pontos no base_link e o seu instante). Ignorada se tiver
        menos de 2 pontos distintos."""
        e = estrada_local.de_mensagem(xs, ys, t_ns)
        if e is not None:
            self.estrada = e
        return e

    def estrada_recente(self, t_ns):
        """A estrada, se for do mesmo instante que a imagem (idade_max_estrada_s), senão None: uma estrada
        antiga já não corresponde à posição atual do carro."""
        e = self.estrada
        if e is None or abs(t_ns - e.stamp_ns) / 1e9 > float(self.p_faixa["idade_max_estrada_s"]):
            return None
        return e

    def _lidar_recente(self, item, t_ns):
        if not self.p_lidar.get("ativo", True) or item is None:
            return None
        if abs(int(t_ns) - int(item[1])) / 1e9 > float(self.p_lidar["validade_s"]):
            return None
        return item[0]

    def _atualizar_camada_lidar(self, t_ns, objetos_cam=None):
        """Reconstrói a camada do LiDAR traseiro na grelha a partir dos dados recentes em t_ns.
        Devolve (objetos_lidar_todos, objetos_lidar_confirmados_ou_associados)."""
        objs = self._lidar_recente(self._lidar_objetos, t_ns)
        obs = self._lidar_recente(self._lidar_obstaculos, t_ns)
        est = self._lidar_recente(self._lidar_estrada, t_ns)
        if objs is None and obs is None and est is None:
            self.grelha.remover("lidar_traseiro")
            return [], []
        objs_grelha = lidar_traseiro.objetos_para_grelha(objs, objetos_cam, self.p_lidar)
        self.grelha.atualizar_lidar(
            t_ns,
            objetos=objs_grelha,
            pontos_obstaculos=obs,
            pontos_estrada=est,
            raio_ponto_m=float(self.p_lidar.get("raio_ponto_m", 0.0)),
        )
        return objs or [], objs_grelha

    def atualizar_lidar_objetos(self, objetos_brutos, t_ns, tf=None):
        """Objetos classificados do G04 (/percecao/classificacao): transforma para base_link, faz seguimento
        (velocidade e TTC medido) e atualiza a camada do LiDAR na grelha."""
        if not self.p_lidar.get("ativo", True):
            return []
        t_ns = int(t_ns)
        em_base = lidar_traseiro.transformar_objetos(objetos_brutos, self.p_lidar, tf=tf)
        seguidos = self.seguidor_lidar.atualizar(em_base, t_ns)
        self._lidar_objetos = (seguidos, t_ns)
        self._atualizar_camada_lidar(t_ns)
        return seguidos

    def atualizar_lidar_obstaculos(self, pts_xyz, t_ns, tf=None):
        """Nuvem /percecao/obstaculos do G04: transforma para base_link e atualiza a camada da grelha."""
        if not self.p_lidar.get("ativo", True) or not self.p_lidar.get("usar_nuvem_obstaculos", True):
            return
        t_ns = int(t_ns)
        pts_xy = lidar_traseiro.transformar_pontos(pts_xyz, self.p_lidar, tf=tf)
        self._lidar_obstaculos = (pts_xy, t_ns)
        self._atualizar_camada_lidar(t_ns)

    def atualizar_lidar_estrada(self, pts_xyz, t_ns, tf=None):
        """Nuvem /percecao/estrada do G04: transforma para base_link e marca células livres na grelha."""
        if not self.p_lidar.get("ativo", True) or not self.p_lidar.get("usar_nuvem_estrada", True):
            return
        t_ns = int(t_ns)
        pts_xy = lidar_traseiro.transformar_pontos(pts_xyz, self.p_lidar, tf=tf)
        self._lidar_estrada = (pts_xy, t_ns)
        self._atualizar_camada_lidar(t_ns)

    def atualizar(self, cam, k, largura_img, altura_img, t_ns, mascara_estrada, caixas, linhas_img, imagem=None):
        """Uma imagem processada da câmara cam (k: intrínsecos da imagem das deteções). imagem: a imagem das
        deteções, sem desenhos (BGR ou cinzento), para o tipo da linha (contínua / tracejada); None = sem
        tipo. Devolve {grelha, faixas, faixa, saida, colisao, linhas_chao, geos, estrada, objetos_lidar}."""
        cam = str(cam)
        g = self.grelha
        # o próprio carro (barra do tejadilho, carroçaria) detetado como "car" / "truck": não conta
        caixas = g.caixas_fora_do_carro(cam, caixas, largura_img, altura_img)
        g.atualizar(cam, k, largura_img, altura_img, t_ns, mascara_estrada, caixas)
        geo = g.geometria(cam, k, largura_img, altura_img)[0]
        self.geos[cam] = geo
        self.alturas[cam] = altura_img
        # cada câmara só dá as linhas do seu lado: o que a câmara esquerda "vê" à direita do carro (e vice-
        # versa) é longe, quase tapado pelo próprio carro, e no vídeo real eram sobretudo falsas (junto à
        # barra do tejadilho), que punham uma linha da faixa a ~1 m do carro no outro lado
        lado = self.montagem["camaras"].get(cam, {}).get("lado")
        sinal = aviso_faixa.SINAL.get(lado)
        self.linhas[cam] = ([pts for pts in g.linhas_no_chao(cam, k, linhas_img)
                             if sinal is None or sinal * float(np.median(pts[:, 1])) > 0], t_ns)
        seg = self.seguidores.setdefault(cam, seguimento.Seguidor(self.p_seguimento))
        objs = seg.atualizar(caixas, t_ns, largura_img, altura_img)
        for o in objs:
            pos = g.posicao_objeto(geo, o["caixa"], o["classe"], largura_img,
                                   self.montagem["camaras"].get(cam, {}).get("lado"), altura_img)   # aproximada
            o["x"], o["y"] = (round(float(pos[0]), 2), round(float(pos[1]), 2)) if pos else (None, None)
            o["camara"], o["stamp_ns"] = cam, int(t_ns)
        self.objetos[cam] = (objs, t_ns)

        linhas = self._recentes(self.linhas, t_ns)
        estrada = self.estrada_recente(t_ns)
        faixas = self.faixas.atualizar(sum(linhas.values(), []), t_ns, estrada)
        objetos_cam = sum(self._recentes(self.objetos, t_ns).values(), [])
        objetos_lidar_todos, objetos_lidar = self._atualizar_camada_lidar(t_ns, objetos_cam)
        atual = g.combinada(t_ns)
        objetos = lidar_traseiro.fundir_objetos(objetos_cam, objetos_lidar_todos, self.p_lidar)
        veiculos = g.veiculos(t_ns)
        faixa = aviso_faixa.avaliar(g, atual, veiculos, self.p_faixa, faixas, objetos, t_ns,
                                    self.memoria_faixa)
        # tipo da linha da própria faixa do lado desta câmara (só com linha do CLRNet desse lado)
        interior = self.faixas._recente((lado, "interior"), t_ns) if lado in aviso_faixa.LADOS else None
        if imagem is not None and interior is not None and (faixas.get(lado) or {}).get("modo") == "linhas":
            pts = self._linha_interior(cam, k, linhas_img, interior)
            if pts is not None:
                cinza = imagem if imagem.ndim == 2 else cv2.cvtColor(imagem, cv2.COLOR_BGR2GRAY)
                tipo, _ = tipo_linha.classificar_deteccao(cinza, geo, pts, self.p_tipo,
                                                          g.mascara_carro(cam, largura_img, altura_img),
                                                          estrada=mascara_estrada)
                self.tipos.juntar(lado, tipo, t_ns)
        aviso_faixa.juntar_tipo(faixa, {l: self.tipos.tipo(l, t_ns) for l in aviso_faixa.LADOS},
                                {l: self.tipos.idade(l, t_ns) for l in aviso_faixa.LADOS})
        # linhas e, sem elas, a berma (grelha) e a estrada da parte 2
        saida = self.saida.avaliar(self.faixas, t_ns, faixa, estrada, g, atual, veiculos)
        colisao = aviso_colisao.avaliar(objetos, faixas, self.p_colisao, self.p_faixa, g.carro, self.alturas)
        return {"grelha": atual, "faixas": faixas, "faixa": faixa, "saida": saida, "colisao": colisao,
                "linhas_chao": linhas, "geos": {c: v for c, v in self.geos.items() if c in linhas},
                "estrada": estrada, "objetos_lidar": objetos_lidar}

    def _linha_interior(self, cam, k, linhas_img, interior, tolerancia_m=0.6):
        """A linha do CLRNet desta imagem (pontos na imagem) que é a da própria faixa: a que, no chão, passa
        mais perto da reta interior (a menos de tolerancia_m, em x_referencia_linhas). None se não houver."""
        x_ref = float(self.p_faixa["x_referencia_linhas"])
        y_ref = interior[0] + interior[1] * x_ref
        melhor, d_min = None, tolerancia_m
        for pts in linhas_img:
            chao = self.grelha.linhas_no_chao(cam, k, [pts])
            if not chao or len(chao[0]) < 2 or np.ptp(chao[0][:, 0]) < 1.0:
                continue
            b, a = np.polyfit(chao[0][:, 0], chao[0][:, 1], 1)
            d = abs(a + b * x_ref - y_ref)
            if d < d_min:
                melhor, d_min = pts, d
        return melhor

    def remover(self, cam):
        """Câmara desligada: a parte dela fica desconhecida e os seus objetos esquecidos."""
        cam = str(cam)
        self.grelha.remover(cam)
        for d in (self.linhas, self.objetos, self.seguidores, self.geos):
            d.pop(cam, None)
