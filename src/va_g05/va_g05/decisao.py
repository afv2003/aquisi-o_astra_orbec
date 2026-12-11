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
from . import aviso_ultrapassagem
from . import estado_veiculo
from . import estrada_local
from . import grelha_local
from . import lidar_frontal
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
        self.p_lidar = lidar_frontal.parametros(montagem)
        self.p_ultrapassagem = aviso_ultrapassagem.parametros(montagem)
        self.estado_carro = estado_veiculo.EstadoVeiculo(montagem)
        self.p_estado = self.estado_carro.p
        # sincroniza limites frontais de colisão se configurados na secção lidar_frontal
        for k in ("x_perto_frente", "x_frente_max"):
            if k in self.p_lidar:
                self.p_colisao[k] = self.p_lidar[k]
        self.faixas = aviso_faixa.EstimadorFaixas(self.p_faixa)
        self.saida = aviso_saida_faixa.AvisoSaida(self.p_saida, self.grelha.carro, self.p_faixa["largura_faixa"])
        self.estrada = None         # EstradaLocal (parte 2: /estrada/centro), a mais recente
        self.seguidor_lidar = lidar_frontal.SeguidorLidarFrontal(self.p_lidar, self.grelha.carro)
        self._lidar_caixas = None        # (objetos frontais seguidos no base_link, stamp_ns)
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

    def _atualizar_camada_lidar(self, t_ns):
        """Reconstrói a camada lidar_frontal do G01 na grelha a partir dos dados recentes em t_ns."""
        objs = self._lidar_recente(self._lidar_caixas, t_ns)
        obs = self._lidar_recente(self._lidar_obstaculos, t_ns)
        est = self._lidar_recente(self._lidar_estrada, t_ns)
        if objs is None and obs is None and est is None:
            self.grelha.remover("lidar_frontal")
            return []
        objs_conf = lidar_frontal.confirmados(objs, ignorar_low=False)
        self.grelha.atualizar_lidar(
            t_ns,
            objetos=objs_conf,
            pontos_obstaculos=obs,
            pontos_estrada=est,
            raio_ponto_m=float(self.p_lidar.get("raio_ponto_m", 0.0)),
            chave="lidar_frontal",
        )
        return objs or []

    def atualizar_lidar_frontal_caixas(self, caixas_brutas, t_ns, tf=None):
        """Caixas 3D de obstáculos do G01 (/g01/caixas_obstaculos): transforma para base_link, faz seguimento
        (velocidade e TTC frontal medido) e atualiza a camada lidar_frontal da grelha."""
        if not self.p_lidar.get("ativo", True) or not self.p_lidar.get("usar_caixas", True):
            return []
        t_ns = int(t_ns)
        em_base = lidar_frontal.transformar_caixas(caixas_brutas, self.p_lidar, tf=tf)
        seguidos = self.seguidor_lidar.atualizar(em_base, t_ns)
        self._lidar_caixas = (seguidos, t_ns)
        self._atualizar_camada_lidar(t_ns)
        return seguidos

    def atualizar_lidar_frontal_obstaculos(self, pts_xyz, t_ns, tf=None):
        """Nuvem /g01/obstaculos do G01: marca obstáculos reais à frente na grelha local."""
        if not self.p_lidar.get("ativo", True) or not self.p_lidar.get("usar_nuvem_obstaculos", True):
            return
        t_ns = int(t_ns)
        pts_xy = lidar_frontal.transformar_pontos(pts_xyz, self.p_lidar, tf=tf)
        self._lidar_obstaculos = (pts_xy, t_ns)
        self._atualizar_camada_lidar(t_ns)

    def atualizar_lidar_frontal_estrada(self, pts_xyz, t_ns, tf=None):
        """Nuvem /g01/estrada do G01: marca a superfície da estrada à frente como LIVRE na grelha local."""
        if not self.p_lidar.get("ativo", True) or not self.p_lidar.get("usar_nuvem_estrada", True):
            return
        t_ns = int(t_ns)
        pts_xy = lidar_frontal.transformar_pontos(pts_xyz, self.p_lidar, tf=tf)
        self._lidar_estrada = (pts_xy, t_ns)
        self._atualizar_camada_lidar(t_ns)

    def atualizar_odometria(self, vx, vy, yaw, x, y, t_ns, fonte="eskf3d"):
        """Odometria do G07 (/localizacao/eskf3d/odom ou /novatel/oem7/odom ou /odom)."""
        self.estado_carro.atualizar_odometria(vx, vy, yaw, x, y, t_ns, fonte=fonte)

    def atualizar_direcao(self, steering_rad, t_ns):
        """Ângulo real das rodas do G07 (/can/steering_angle, em radianos, + esquerda)."""
        self.estado_carro.atualizar_direcao(steering_rad, t_ns)

    def atualizar_gnss(self, lat, lon, sigma_m, t_ns, fonte="eskf3d"):
        """Posição GNSS do G07 (/localizacao/eskf3d ou /novatel/oem7/fix ou /fix)."""
        self.estado_carro.atualizar_gnss(lat, lon, sigma_m, t_ns, fonte=fonte)

    def atualizar(self, cam, k, largura_img, altura_img, t_ns, mascara_estrada, caixas, linhas_img, imagem=None):
        """Uma imagem processada da câmara cam (k: intrínsecos da imagem das deteções). imagem: a imagem das
        deteções, sem desenhos (BGR ou cinzento), para o tipo da linha (contínua / tracejada); None = sem
        tipo. Devolve {grelha, faixas, faixa, saida, colisao, ultrapassagem, linhas_chao, geos, estrada,
        objetos_lidar_frontal}."""
        cam = str(cam)
        g = self.grelha
        # o próprio carro (barra do tejadilho, carroçaria) detetado como "car" / "truck": não conta
        caixas = g.caixas_fora_do_carro(cam, caixas, largura_img, altura_img)
        g.atualizar(cam, k, largura_img, altura_img, t_ns, mascara_estrada, caixas)
        objetos_lidar_f = self._atualizar_camada_lidar(t_ns)
        atual = g.combinada(t_ns)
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
        ignorar_low = bool(self.p_lidar.get("ignorar_ameaca_baixa_ultrapassagem", True))
        objetos_f_colisao = [{k_: v_ for k_, v_ in o.items() if k_ != "cantos"}
                             for o in lidar_frontal.confirmados(objetos_lidar_f, ignorar_low=ignorar_low)]
        veiculos = g.veiculos(t_ns)
        ec = self.estado_carro.resumo(t_ns)
        # as câmaras laterais do G05 mantêm o papel principal na mudança de faixa (trás / ângulo morto / linhas)
        faixa = aviso_faixa.avaliar(g, atual, veiculos, self.p_faixa, faixas, objetos_cam, t_ns,
                                    self.memoria_faixa, estado_carro=ec, p_estado=self.p_estado)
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
        saida = self.saida.avaliar(self.faixas, t_ns, faixa, estrada, g, atual, veiculos,
                                   estado_carro=ec, p_estado=self.p_estado)
        colisao = aviso_colisao.avaliar(objetos_cam + objetos_f_colisao, faixas, self.p_colisao, self.p_faixa,
                                        g.carro, self.alturas, estado_carro=ec, p_estado=self.p_estado)
        camada_lidar = g.camada_recente("lidar_frontal", t_ns)
        ultrapassagem = aviso_ultrapassagem.avaliar(
            g, camada_lidar, objetos_lidar_f, faixas, faixa, self.p_ultrapassagem, self.p_faixa,
            self.p_lidar, g.carro, estado_carro=ec)
        return {"grelha": atual, "faixas": faixas, "faixa": faixa, "saida": saida, "colisao": colisao,
                "ultrapassagem": ultrapassagem, "estado_veiculo": ec, "linhas_chao": linhas,
                "geos": {c: v for c, v in self.geos.items() if c in linhas}, "estrada": estrada,
                "objetos_lidar_frontal": lidar_frontal.confirmados(objetos_lidar_f, ignorar_low=False)}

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
