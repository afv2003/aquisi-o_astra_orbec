# -*- coding: utf-8 -*-
"""
processar_tempo_real.py - Nó de perceção do online (executável "percecao"), dentro do Docker (scripts/online.sh).

Só processa e publica: não tem janela. O que se vê no ecrã é feito por outro nó, o visualizador.py
(como recomenda o guião da avaliação: um nó processa e publica, outro subscreve e mostra), e pode
também ver-se no RViz (scripts/online.sh --rviz).

Recebe as imagens das câmaras (/camara5/image_raw, /camara8/image_raw), corrige a distorção da lente
(config/camera_astra_<N>.yaml, como no processar_bag.py), corre os três modelos ONNX (objetos.py,
linhas.py, estrada.py) e publica, por câmara:
  /camara<N>/processamento/dados_deteccoes   std_msgs/String com o JSON das deteções (o mesmo formato
                                             do registo offline, registo.dados_deteccoes, com os
                                             contornos da estrada)
e, para as duas câmaras:
  /processamento/estado_camaras   que câmaras estão a ser processadas (tecla D)
  /processamento/painel           JSON com o que o painel mostra (tempos dos modelos, deteções/s,
                                  correção, indicador de gravação), a cada imagem processada

Decisão local (aula 10): com o config/montagem_camaras.yaml (posição das câmaras no carro), publica
também a posição das câmaras em /tf_static (base_link -> camara<N>_link -> camara<N>) e a grelha
de ocupação local em /<grupo>/grelha_local (nav_msgs/OccupancyGrid no base_link, grelha_local.py),
que o planeador A* comum (src/va_planeamento, serviço "planeador" do compose) usa. A partir da
mesma grelha, das linhas e dos objetos seguidos (decisao.py, o mesmo do offline) publica três avisos
(std_msgs/String, JSON):
  /<grupo>/aviso_faixa         mudança de faixa (aviso_faixa.py): por lado, LIVRE / OCUPADA / SEM_FAIXA /
                               SEM_INFORMACAO, com a faixa ao lado pela estrada (parte 2), pelas linhas ou pelo centro;
  /<grupo>/aviso_saida_faixa   saída de faixa (aviso_saida_faixa.py): por lado, OK / A_APROXIMAR / PERTO /
                               A_PISAR / SEM_LINHA;
  /<grupo>/aviso_colisao       colisão (aviso_colisao.py): LIVRE / ATENCAO / AVISO / PERIGO, pelo tempo até
                               contacto (crescimento das caixas) e pela faixa de cada objeto.

Três modos (o scripts/online.sh escolhe):
* Ao vivo (câmaras): a deteção corre sempre, mas o vídeo original e as deteções só são gravados
  enquanto um trecho estiver ativo (gravacao_online.py). Os trechos começam / terminam com o comando
  "trecho" em /processamento/comando (tecla R no visualizador, ou bash scripts/trecho.sh); com
  REGISTAR_TUDO=1 começa logo no arranque. As imagens são gravadas comprimidas (JPEG, o
  /camara<N>/image_raw/compressed do driver). No arranque verifica-se o relógio do PC (relogio.py).
* Reprodução (REPRODUCAO=<bag>): as imagens vêm de um bag (reprodutor.py) nos mesmos tópicos das
  câmaras; o processamento é o mesmo e grava-se o mesmo do ao vivo (vídeo original, deteções, grelha,
  avisos, planeador), nos trechos reproduzidos, com os números e os tempos da sessão original
  (GRAVAR_REPRODUCAO=0: só o resumo).
* Sem processamento (SEM_PROCESSAMENTO=1): só grava os trechos (as câmaras e a gravação, sem os
  modelos), para PCs que não aguentam o processamento.

Tempos de cada imagem (para a frequência e a latência): cada mensagem de deteções leva também
  "tempos_ms"   {"linhas", "estrada", "objetos", "decisao", "total"}: o tempo de cada passo nesta imagem;
  "espera_ms"   desde que a imagem chegou até começar a ser processada (só se processa a mais recente);
  "latencia_ms" desde que a imagem chegou até as deteções e os avisos serem publicados.
e o resumo tem, por câmara, as imagens recebidas e processadas, as processadas por segundo e a latência.

Comandos em /processamento/comando (std_msgs/String): "trecho", "alternar_direita" (desliga / volta a
ligar a deteção da câmara da direita; enquanto desligada, o vídeo dela não é gravado) e "terminar".

No fim, grava data/<sessão>/resumo_online.json (trechos gravados, estatísticas das
deteções da sessão inteira, de todos os trechos e de cada trecho, relógio), que o scripts/online.sh
mostra no resumo_online.py.

Variáveis de ambiente (o scripts/online.sh define-as):
  CAMARAS_ATIVAS  "5 8", "5" ou "8"           SEM_CORRECAO   1 = não corrigir a distorção
  SESSAO          nome da pasta da gravação    REGISTAR_TUDO  1 = começar um trecho logo no arranque
  REPRODUCAO      bag a reproduzir (ou vazio)  SEM_PROCESSAMENTO  1 = só gravar
  SEM_INTERFACE   1 = sem visualizador (só para o resumo)   RELOGIO_NTP  yes/no (timedatectl)
  GRAVAR_REPRODUCAO  0 = em reprodução, não gravar (só o resumo)
"""
import array
import datetime
import json
import os
import signal
import threading
import time
from collections import deque
from functools import partial
from pathlib import Path

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CompressedImage, Image as ROSImage
from std_msgs.msg import String

from . import visual
from . import leitura_bag   # só para a correção da distorção (a mesma do offline)
from . import registo       # formato das deteções e resumo (os mesmos do offline)
from . import gravacao_online   # gravação do vídeo original (comprimido) e das deteções, só nos trechos
from . import geometria         # posição das câmaras no carro (TF) e passagem imagem <-> chão
from . import decisao           # grelha local (contrato da aula 10) e os três avisos (o mesmo do offline)
from . import aviso_faixa       # aviso de mudança de faixa
from . import aviso_saida_faixa  # aviso de saída de faixa
from . import aviso_colisao     # aviso de colisão
from . import aviso_ultrapassagem  # parte 2: ultrapassagem (LiDAR frontal G01 + câmaras laterais G05)
from . import resumo_avisos     # resumo dos avisos (estados, episódios, alertas), o mesmo do offline
from . import relogio           # verificação da hora do PC (NTP)
from . import caminhos          # config/, modelos/ e a pasta dos dados (data/)
from . import estado_veiculo    # parte 2: velocidade, direção CAN e GNSS/ESKF 3D do G07
from . import lidar_frontal     # parte 2: LiDAR 3D frontal do G01 (grelha, seguimento e TTC frontal)
from . import outros_sensores   # parte 2: GNSS, odometria, TF, estrada, LiDAR frontal G01 e G07

PASTA_REGISTO = Path(os.environ.get("PASTA_REGISTO") or caminhos.DADOS)   # /data no Docker (./data)
TOPICO_ESTADO = "/processamento/estado_camaras"
TOPICO_COMANDO = "/processamento/comando"
TOPICO_PAINEL = "/processamento/painel"
TOPICO_REPRODUCAO = "/processamento/reproducao"
MODELOS = ("objetos", "linhas", "estrada")
QOS_ESTADO = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# outros sensores: "best effort" recebe tanto de publicadores "reliable" como "best effort" (GNSS, por exemplo)
QOS_OUTROS = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)


class ProcessadorMultiCamara(Node):
    def __init__(self, camaras, gravar):
        super().__init__('percecao')

        self.ultimo_frame = {cam: None for cam in camaras}   # bytes da última imagem de cada câmara
        self.chegada_ns = {cam: None for cam in camaras}     # quando chegou (relógio monotónico, ns)
        self.recebidas = {cam: 0 for cam in camaras}         # imagens recebidas de cada câmara
        self.chegadas = {cam: [None, None] for cam in camaras}   # primeira e última chegada (monotónico)
        self.ultimo_stamp_ns = None                          # instante da última imagem recebida
        self.relogio_ns = time.time_ns                       # instante para gravar (em reprodução, o do bag)
        self.ao_receber = None                               # em reprodução: muda o trecho gravado (stamp)
        self.gravador = None                                 # GravadorTrechos (definido no main)
        self.pubs_dados = {}
        self.comandos = deque()
        self.reproducao = None                               # estado do reprodutor.py (modo reprodução)

        for cam in camaras:
            # raw=True: a imagem chega serializada (bytes); só a que vai ser processada é descodificada
            self.create_subscription(ROSImage, f'/camara{cam}/image_raw',
                                     partial(self.imagem_callback, cam_id=cam), qos_profile_sensor_data, raw=True)
            if gravar:
                # a versão comprimida do driver (JPEG) é a que se grava, tal como chega
                self.create_subscription(CompressedImage, gravacao_online.topico_imagem(cam),
                                         partial(self.comprimida_callback, cam_id=cam), qos_profile_sensor_data,
                                         raw=True)
            self.pubs_dados[cam] = self.create_publisher(String, registo.topico_deteccoes(cam), 10)

        # Estado das câmaras: "transient local", para quem subscrever depois receber o último estado
        # (no bag, o estado é gravado pelo gravacao_online.py, com o instante de cada mudança)
        self.pub_estado = self.create_publisher(String, TOPICO_ESTADO, QOS_ESTADO)
        self.pub_painel = self.create_publisher(String, TOPICO_PAINEL, 10)
        self.create_subscription(String, TOPICO_COMANDO, self.comando_callback, 10)
        self.create_subscription(String, TOPICO_REPRODUCAO, self.reproducao_callback, QOS_ESTADO)
        self.pub_grelha = None
        self.tf_estatico = None
        self.estado_planeador = None
        self.contagem_planeador = {}
        self.estrada_bruta = None                            # última /estrada/centro (bytes, instante de chegada)
        self.lidar_bruto = {}                                # papel -> (bytes, instante de chegada)
        self.papeis_lidar = {}                               # tópico -> "caixas" | "obstaculos" | "estrada"
        self.odom_bruta = {}                                 # fonte -> (bytes, instante de chegada)
        self.direcao_bruta = None                            # última /can/steering_angle (bytes, chegada)
        self.gnss_bruto = {}                                 # fonte -> (bytes, instante de chegada)
        self.pub_objetivo = None                             # encaminha /g07/objetivo -> /<grupo>/objetivo (A*)
        self.contagem_outros = {}                            # mensagens recebidas de cada outro sensor

    def preparar_outros(self, topicos, papeis_lidar=None):
        """Subscreve (em bruto, para gravar tal como chegam) os tópicos de outros sensores (parte 2)."""
        self.papeis_lidar = dict(papeis_lidar or {})
        ativos = []
        for topico, tipo in topicos.items():
            try:
                cls = outros_sensores.classe(tipo)
            except (ImportError, AttributeError) as e:
                print(f"Aviso: {topico} ({tipo}) não pode ser subscrito ({e}).")
                continue
            self.create_subscription(cls, topico, partial(self.outro_callback, topico=topico, tipo=tipo),
                                     QOS_OUTROS, raw=True)
            ativos.append(topico)
        return ativos

    @staticmethod
    def _fonte_g07(topico, padrao):
        if "eskf" in topico:
            return "eskf3d"
        if "novatel" in topico:
            return "novatel"
        return padrao

    def outro_callback(self, dados, topico, tipo):
        """Outro sensor (G01 LiDAR frontal, G07 GNSS/ESKF/CAN/Rota, estrada): gravado nos trechos;
        alimenta grelha, avisos e (se houver /g07/objetivo) o planeador A*."""
        agora = self.relogio_ns()                           # em reprodução, o instante do bag
        n = self.contagem_outros.get(topico, 0)
        self.contagem_outros[topico] = n + 1
        if n == 0:
            print(f"Outro sensor a chegar: {topico} ({tipo.split('/')[-1]}); gravado nos trechos.")
        if self.gravador is not None:
            self.gravador.mensagem(outros_sensores.chave(topico), dados, agora)
        if topico == outros_sensores.TOPICO_ESTRADA and tipo == "nav_msgs/msg/Path":
            self.estrada_bruta = (dados, agora)
        elif tipo == "nav_msgs/msg/Odometry":
            self.odom_bruta[self._fonte_g07(topico, "odom")] = (dados, agora)
        elif tipo == "ackermann_msgs/msg/AckermannDriveStamped":
            self.direcao_bruta = (dados, agora)
        elif tipo == "sensor_msgs/msg/NavSatFix":
            self.gnss_bruto[self._fonte_g07(topico, "fix")] = (dados, agora)
        elif tipo == "geometry_msgs/msg/PoseStamped" and self.pub_objetivo is not None:
            self.pub_objetivo.publish(dados)                # encaminha /g07/objetivo -> /g05/objetivo (A*)
        papel = self.papeis_lidar.get(topico)
        if papel is not None:
            self.lidar_bruto[papel] = (dados, agora)

    def preparar_tf(self):
        from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
        self.tf_estatico = StaticTransformBroadcaster(self)

    def preparar_grelha(self, topico, grupo):
        """Publicadores da grelha local (nav_msgs/OccupancyGrid) e do aviso de faixa; e subscrição (em
        bruto, para gravar) das saídas do planeador A* comum."""
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import OccupancyGrid, Path as RosPath
        self.OccupancyGrid = OccupancyGrid
        self.pub_grelha = self.create_publisher(OccupancyGrid, topico, 10)
        self.pub_aviso = self.create_publisher(String, f"/{grupo}/aviso_faixa", 10)
        self.pub_saida = self.create_publisher(String, f"/{grupo}/aviso_saida_faixa", 10)
        self.pub_colisao = self.create_publisher(String, f"/{grupo}/aviso_colisao", 10)
        self.pub_ultrapassagem = self.create_publisher(String, f"/{grupo}/aviso_ultrapassagem", 10)
        self.pub_objetivo = self.create_publisher(PoseStamped, f"/{grupo}/objetivo", 10)
        for chave, tipo, nome in (("estado", String, "estado"), ("caminho", RosPath, "caminho_local"),
                                  ("zona", OccupancyGrid, "zona_proibida")):
            self.create_subscription(tipo, f"/{grupo}/{nome}", partial(self.planeador_callback, chave=chave),
                                     10, raw=True)

    def planeador_callback(self, dados, chave):
        """Saídas do planeador: gravadas tal como chegam (nos trechos); o estado é contado."""
        if chave == "estado":
            texto = deserialize_message(dados, String).data
            self.estado_planeador = (texto, time.time())
            base = texto.split()[0] if texto else "?"
            self.contagem_planeador[base] = self.contagem_planeador.get(base, 0) + 1
        if self.gravador is not None:
            self.gravador.mensagem(f"planeador_{chave}", dados, self.relogio_ns())

    def publicar_texto(self, pub, texto):
        msg = String()
        msg.data = texto
        pub.publish(msg)
        return texto

    def publicar_aviso(self, texto_json):
        self.publicar_texto(self.pub_aviso, texto_json)

    def publicar_tf_estatico(self, transformadas):
        """transformadas: [(pai, filho, (x, y, z), (qx, qy, qz, qw))]. Devolve a mensagem TFMessage."""
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage
        agora = self.get_clock().now().to_msg()
        lista = []
        for pai, filho, t, q in transformadas:
            m = TransformStamped()
            m.header.stamp = agora
            m.header.frame_id = pai
            m.child_frame_id = filho
            m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = t
            (m.transform.rotation.x, m.transform.rotation.y,
             m.transform.rotation.z, m.transform.rotation.w) = q
            lista.append(m)
        self.tf_estatico.sendTransform(lista)
        msg = TFMessage()
        msg.transforms = lista
        return msg

    def publicar_grelha(self, grelha, g, frame, stamp):
        """Grelha (int8, linhas = y) como OccupancyGrid; header.stamp = o da imagem que lhe deu origem."""
        msg = self.OccupancyGrid()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.info.map_load_time = stamp
        msg.info.resolution = float(g.res)
        msg.info.width = int(g.largura)
        msg.info.height = int(g.altura)
        msg.info.origin.position.x = float(g.x_min)
        msg.info.origin.position.y = float(g.y_min)
        msg.info.origin.orientation.w = 1.0
        msg.data = array.array("b", np.ascontiguousarray(grelha, dtype=np.int8).tobytes())
        self.pub_grelha.publish(msg)
        return msg

    def imagem_callback(self, dados, cam_id):
        agora = time.monotonic_ns()
        self.ultimo_frame[cam_id] = dados
        self.chegada_ns[cam_id] = agora
        self.recebidas[cam_id] += 1
        if self.chegadas[cam_id][0] is None:
            self.chegadas[cam_id][0] = agora
        self.chegadas[cam_id][1] = agora
        self.ultimo_stamp_ns = gravacao_online.stamp_da_imagem(dados)
        if self.ao_receber is not None:
            self.ao_receber(self.ultimo_stamp_ns)
        if self.gravador is not None:
            self.gravador.imagem_bruta(cam_id, dados)   # só se o driver não publicar a comprimida

    def comprimida_callback(self, dados, cam_id):
        if self.ao_receber is not None:
            self.ao_receber(gravacao_online.stamp_da_imagem(dados))
        if self.gravador is not None:
            self.gravador.imagem(cam_id, dados)         # só grava dentro de um trecho

    def comando_callback(self, msg):
        self.comandos.append(msg.data.strip().lower())

    def reproducao_callback(self, msg):
        try:
            self.reproducao = json.loads(msg.data)
        except ValueError:
            pass

    def publicar_dados(self, cam_id, dados):
        return self.publicar_texto(self.pubs_dados[cam_id], json.dumps(dados, separators=(",", ":")))

    def publicar_estado(self, estado):
        return self.publicar_texto(self.pub_estado, json.dumps(estado, separators=(",", ":")))

    def publicar_painel(self, info):
        self.publicar_texto(self.pub_painel, json.dumps(info, separators=(",", ":"), ensure_ascii=False))


def stamp_ns(ros_msg):
    """Instante da imagem (header.stamp, posto pelo driver da câmara), em ns. É o que liga cada
    deteção à imagem gravada no bag."""
    s = ros_msg.header.stamp
    return int(s.sec) * 1_000_000_000 + int(s.nanosec)


def tempo_txt(seg):
    m, s = divmod(max(0.0, seg), 60)
    return f"{int(m):02d}:{s:04.1f}"


def _terminar(*_):
    """docker stop / docker compose (SIGTERM) termina como o Ctrl+C: o resumo é sempre gravado."""
    raise KeyboardInterrupt


def main():
    signal.signal(signal.SIGTERM, _terminar)

    # Lê as câmaras que o utilizador escolheu no terminal (ex: "5 8", "5", "8"), pela ordem do ecrã
    camaras = visual.ordenar_camaras(dict.fromkeys(os.environ.get('CAMARAS_ATIVAS', '5').split()))
    sem_interface = os.environ.get('SEM_INTERFACE', '0') == '1'
    sem_correcao = os.environ.get('SEM_CORRECAO', '0') == '1'
    registar_tudo = os.environ.get('REGISTAR_TUDO', '0') == '1'
    bag_reproducao = os.environ.get('REPRODUCAO', '').strip() or None
    # nome da sessão (o scripts/online.sh dá-o; sem ele, o mesmo formato): ao vivo g05_camaras_<data_hora>,
    # em reprodução g05_reproducao_<bag>_<data_hora>
    agora_txt = f"{datetime.datetime.now():%Y%m%d_%H%M%S}"
    sessao = os.environ.get('SESSAO') or (f"g05_reproducao_{Path(bag_reproducao).stem}_{agora_txt}" if bag_reproducao
                                          else f"g05_camaras_{agora_txt}")
    processar = os.environ.get('SEM_PROCESSAMENTO', '0') != '1'
    ao_vivo = bag_reproducao is None
    # em reprodução grava-se o mesmo do ao vivo (os trechos reproduzidos); GRAVAR_REPRODUCAO=0: só o resumo
    gravar = ao_vivo or os.environ.get('GRAVAR_REPRODUCAO', '1') != '0'
    modo = "reprodução" if bag_reproducao else ("tempo real" if processar else "sem processamento")
    direita = camaras[-1] if len(camaras) > 1 else None      # a câmara que se pode desligar (tecla D)

    # Relógio do PC (só ao vivo): medido em paralelo com o carregamento dos modelos
    est_relogio = {}
    fio_relogio = None
    if ao_vivo:
        fio_relogio = threading.Thread(target=lambda: est_relogio.update(relogio.verificar()), daemon=True)
        fio_relogio.start()

    rclpy.init()
    no_ros = ProcessadorMultiCamara(camaras, gravar)
    thread_ros = threading.Thread(target=rclpy.spin, args=(no_ros,), daemon=True)
    thread_ros.start()

    # --- Modelos (os mesmos do offline, em ONNX) ---
    nome_modelo = {"objetos": "YOLOv8n", "linhas": "CLRNet", "estrada": "YOLOP"}
    detetor_objetos = detetor_linhas = detetor_estrada = None
    if processar:
        from . import objetos
        from . import linhas
        from . import estrada
        if os.environ.get("USAR_GPU") != "0" and os.environ.get("CUDA_MEMORIA_REDUZIDA") == "1":
            print("ONNX Runtime: modo de memória reduzida pedido para CUDA.", flush=True)
        print("A carregar objetos (YOLOv8n)...", flush=True)
        detetor_objetos = objetos.DetetorObjetos(confianca=0.25, classes=objetos.CLASSES_ESTRADA)
        print(f"Objetos (YOLOv8n): {detetor_objetos.dispositivo}", flush=True)
        print("A carregar linhas (CLRNet)...", flush=True)
        detetor_linhas = linhas.DetetorLinhas()
        print(f"Linhas  (CLRNet):  {detetor_linhas.dispositivo}", flush=True)
        print("A carregar estrada (YOLOP)...", flush=True)
        detetor_estrada = estrada.DetetorEstrada()
        print(f"Estrada (YOLOP):   {detetor_estrada.dispositivo}", flush=True)
    else:
        print("Sem processamento (--sem-processamento): só as câmaras e a gravação dos trechos.")
    dispositivos = {k: d.dispositivo for k, d in (("objetos", detetor_objetos), ("linhas", detetor_linhas),
                                                  ("estrada", detetor_estrada)) if d is not None}

    # --- Correção da distorção (config/camera_astra_<N>.yaml de cada câmara, como no offline) ---
    corretor, origem_calib = {}, {}
    # sem correção, a grelha usa a K da calibração (se existir), aproximada
    calibracao_sem_correcao = {c: leitura_bag.carregar_calibracao_yaml(caminhos.calibracao(c))
                               for c in camaras if caminhos.calibracao(c).exists()}
    if not processar:
        pass
    elif sem_correcao:
        print("Correção da distorção: DESLIGADA (--sem-correcao)")
    else:
        for cam in camaras:
            ficheiro = caminhos.calibracao(cam)
            if ficheiro.exists():
                corretor[cam] = leitura_bag.CorretorDistorcao(leitura_bag.carregar_calibracao_yaml(ficheiro))
                origem_calib[cam] = f"config/{ficheiro.name}"
                print(f"Câmara {cam}: correção da distorção com {ficheiro}")
            else:
                print(f"Aviso: câmara {cam}: '{ficheiro}' não existe; a imagem NÃO é corrigida (README, secção 2).")

    # --- Decisão local: posição das câmaras no carro (TF), grelha de ocupação local e avisos ---
    montagem = geometria.carregar_montagem()
    cortes_linhas = {}          # (câmara, largura, altura, corrigida) -> corte do topo do CLRNet
    grelha = topico_grelha = decisao_local = None
    if montagem is None:
        print(f"Aviso: falta {geometria.CONFIG}; sem TF das câmaras nem grelha local.")
    else:
        try:
            no_ros.preparar_tf()
        except ImportError as e:
            print(f"Aviso: sem TF das câmaras ({e}).")
        if processar:
            sem_montagem = [c for c in camaras if c not in montagem["camaras"]]
            topico_grelha = f"/{montagem.get('grupo', 'g05')}/grelha_local"
            try:
                no_ros.preparar_grelha(topico_grelha, montagem.get("grupo", "g05"))
                decisao_local = decisao.DecisaoLocal(montagem)
                grelha = decisao_local.grelha
                print(f"Grelha local: {topico_grelha} (nav_msgs/OccupancyGrid, "
                      f"{montagem.get('frame_carro', 'base_link')}, {grelha.res:g} m, x {grelha.x_min:g} a "
                      f"{grelha.x_max:g} m, y {grelha.y_min:g} a {grelha.y_max:g} m)"
                      + (f"; sem posição no yaml: câmara {', '.join(sem_montagem)}" if sem_montagem else ""))
            except ImportError as e:
                print(f"Aviso: sem grelha local ({e}).")

    # --- Relógio do PC (o resultado fica no bag e no resumo) ---
    if fio_relogio is not None:
        fio_relogio.join(timeout=8)
        print(relogio.texto_completo(est_relogio) if est_relogio else "Relógio do PC: não foi possível verificar.")

    # --- Gravação por trechos (o bag começa agora: os tempos do bag são os da sessão) ---
    extra = {}
    if grelha is not None:
        grupo = montagem.get("grupo", "g05")
        extra = {"grelha": (topico_grelha, "nav_msgs/msg/OccupancyGrid", gravacao_online.DEFINICAO_GRELHA),
                 "aviso": (f"/{grupo}/aviso_faixa", "std_msgs/msg/String", gravacao_online.DEFINICAO_STRING),
                 "aviso_saida": (f"/{grupo}/aviso_saida_faixa", "std_msgs/msg/String", gravacao_online.DEFINICAO_STRING),
                 "aviso_colisao": (f"/{grupo}/aviso_colisao", "std_msgs/msg/String", gravacao_online.DEFINICAO_STRING),
                 "aviso_ultrapassagem": (f"/{grupo}/aviso_ultrapassagem", "std_msgs/msg/String",
                                         gravacao_online.DEFINICAO_STRING),
                 "planeador_estado": (f"/{grupo}/estado", "std_msgs/msg/String", gravacao_online.DEFINICAO_STRING),
                 "planeador_caminho": (f"/{grupo}/caminho_local", "nav_msgs/msg/Path",
                                       gravacao_online.DEFINICAO_CAMINHO),
                 "planeador_zona": (f"/{grupo}/zona_proibida", "nav_msgs/msg/OccupancyGrid",
                                    gravacao_online.DEFINICAO_GRELHA)}
    if no_ros.tf_estatico is not None:
        extra["tf_static"] = ("/tf_static", "tf2_msgs/msg/TFMessage", gravacao_online.DEFINICAO_TF)
    # Parte 2: outros sensores do carro (GNSS, odometria, TF, estrada e LiDAR 3D frontal do G01)
    topicos_outros = outros_sensores.todos_configurados()
    topicos_lidar = outros_sensores.lidar_frontal_configurados()
    papeis_lidar = {}
    for topico, tipo in topicos_lidar.items():
        if topico == outros_sensores.TOPICO_LIDAR_FRONTAL_CAIXAS or (
                tipo == "visualization_msgs/msg/MarkerArray" and "caixas" in topico):
            papeis_lidar[topico] = "caixas"
        elif topico == outros_sensores.TOPICO_LIDAR_FRONTAL_ESTRADA or (
                tipo == "sensor_msgs/msg/PointCloud2" and "estrada" in topico):
            papeis_lidar[topico] = "estrada"
        elif tipo == "sensor_msgs/msg/PointCloud2":
            papeis_lidar[topico] = "obstaculos"
    extra.update(outros_sensores.canais_para_gravar(topicos_outros))
    ativos_outros = no_ros.preparar_outros(topicos_outros, papeis_lidar)
    if ativos_outros:
        usos = []
        if outros_sensores.TOPICO_ESTRADA in ativos_outros:
            usos.append("a estrada entra nos avisos")
        if any(t in papeis_lidar for t in ativos_outros):
            usos.append("o LiDAR frontal (G01) entra na grelha, colisão e ultrapassagem")
        if any(t in ativos_outros for t in (outros_sensores.TOPICO_G07_ODOM, outros_sensores.TOPICO_G07_DIRECAO,
                                            outros_sensores.TOPICO_G07_FIX)):
            usos.append("o GNSS/odometria/CAN (G07) entra no estado do carro, avisos e A*")
        print(f"Outros sensores (parte 2): {', '.join(ativos_outros)} (gravados nos trechos, se existirem"
              + (f"; {'; '.join(usos)})" if usos else ")"))
    rep_info = {}
    parte_atual = {"a": None, "fim": None}        # reprodução: a parte (trecho) a ser gravada
    if not ao_vivo:
        # o início, os trechos e as partes a reproduzir vêm do reprodutor ("transient local")
        limite = time.time() + 20
        while no_ros.reproducao is None and time.time() < limite:
            time.sleep(0.05)
        rep_info = no_ros.reproducao or {}
        if not rep_info:
            print("Aviso: sem informação do reprodutor; os tempos da gravação são os do PC.")
    if ao_vivo and gravar:
        gravador = gravacao_online.GravadorTrechos(PASTA_REGISTO / sessao / f"{sessao}_0.mcap", camaras, extra,
                                                   relogio=est_relogio or None)
    elif gravar:
        inicio_bag = rep_info.get("inicio_ns")
        no_ros.relogio_ns = lambda: no_ros.ultimo_stamp_ns or inicio_bag or time.time_ns()
        gravador = gravacao_online.GravadorTrechos(PASTA_REGISTO / sessao / f"{sessao}_0.mcap", camaras, extra,
                                                   relogio=rep_info.get("relogio"), relogio_ns=no_ros.relogio_ns,
                                                   inicio_ns=inicio_bag)
        # os trechos gravados são as partes reproduzidas, com os números e os tempos da sessão original
        partes = [(n if n is not None else i + 1, int(a), int(b))
                  for i, (n, a, b) in enumerate(rep_info.get("intervalos") or [])]

        def ao_receber(stamp):
            """Chamado a cada imagem recebida: abre o trecho da parte reproduzida a que ela pertence."""
            if not partes or (gravador.trecho is not None and parte_atual["a"] <= stamp <= parte_atual["fim"]):
                return
            for n, a, b in partes:
                if a <= stamp <= b:
                    if gravador.trecho is not None and gravador.trecho["n"] != n:
                        gravador.terminar_trecho(parte_atual["fim"])
                    if gravador.trecho is None:
                        gravador.iniciar_trecho(n=n, t_ns=a)
                    parte_atual.update(a=a, fim=b)   # outra parte do mesmo trecho (--trechos): continua
                    return
        no_ros.ao_receber = ao_receber
    else:
        gravador = gravacao_online.GravadorNulo(camaras)
    if no_ros.tf_estatico is not None:
        frame_carro = montagem.get("frame_carro", "base_link")
        transformadas = []
        for c in camaras:
            if c in montagem["camaras"]:
                geo = geometria.GeometriaCamara(montagem["camaras"][c], np.eye(3))
                t, q = geo.tf_corpo()
                transformadas.append((frame_carro, f"camara{c}_link", t, q))
                t, q = geo.tf_otico()
                transformadas.append((f"camara{c}_link", f"camara{c}", t, q))
        msg_tf = no_ros.publicar_tf_estatico(transformadas)
        gravador.mensagem("tf_static", serialize_message(msg_tf), gravador.inicio_ns, sempre=True)
        print("TF estático: " + ", ".join(f"{p} -> {f}" for p, f, _, _ in transformadas))
    no_ros.gravador = gravador

    # --- Tempo: ao vivo, o relógio do PC desde o início da sessão; em reprodução, o tempo do bag ---
    def agora_ns():
        if ao_vivo:
            return time.time_ns()
        return no_ros.ultimo_stamp_ns or inicio_ns()

    def inicio_ns():
        if ao_vivo:
            return gravador.inicio_ns
        rep = no_ros.reproducao or {}
        return rep.get("inicio_ns") or no_ros.ultimo_stamp_ns or gravador.inicio_ns

    def agora_s():
        return (agora_ns() - inicio_ns()) / 1e9

    # --- Estado ---
    inicio = datetime.datetime.now()
    ativa = {c: True for c in camaras}
    desligada_desde = {c: None for c in camaras}
    desligada = {c: [] for c in camaras}          # [(início_s, fim_s)] desde o arranque
    tempos = {k: None for k in MODELOS + ("grelha",)}   # média móvel (ms) de cada modelo, para o painel
    soma_ms = {k: 0.0 for k in MODELOS + ("grelha", "total")}
    n_img = {c: 0 for c in camaras}
    proc_ini_fim = {c: [None, None] for c in camaras}   # primeira e última imagem processada (monotónico, ns)
    latencias = {c: [] for c in camaras}           # ms, desde a chegada até à publicação, de cada imagem
    esperas = {c: [] for c in camaras}             # ms, desde a chegada até começar a ser processada
    freq = {c: None for c in camaras}             # deteções por segundo de cada câmara (média móvel)
    t_ant = {c: None for c in camaras}
    resumo_det = {c: {} for c in camaras}         # deteções em memória (compactas), para o resumo do fim
    ultimo_aviso = {}                             # último estado mostrado no terminal, por aviso e lado
    # estados de cada aviso (imagens processadas em cada estado), na sessão inteira e só nos trechos
    contagem = {f: {"faixa": {l: {} for l in aviso_faixa.LADOS}, "saida": {l: {} for l in aviso_faixa.LADOS},
                    "colisao": {}} for f in ("sessao", "trechos")}

    # resumo dos avisos (resumo_avisos.py): a sessão inteira e cada trecho ("1", "2", ...)
    resumo_av = {"sessao": resumo_avisos.ResumoAvisos()}

    def contar(filtro, aviso, estado, lado=None):
        c_ = contagem[filtro][aviso] if lado is None else contagem[filtro][aviso][lado]
        c_[estado] = c_.get(estado, 0) + 1
    t_painel = {c: 0.0 for c in camaras}          # sem processamento: último painel publicado

    def media(k, ms):
        tempos[k] = ms if tempos[k] is None else 0.9 * tempos[k] + 0.1 * ms
        soma_ms[k] += ms

    def texto_registo():
        if gravador.trecho is None:
            return None
        ref = gravador.trecho["pedido_ns"] if ao_vivo else gravador.trecho["evento_inicio_ns"]
        dur = (agora_ns() - ref) / 1e9
        return f"REGISTO  ·  trecho {gravador.trecho['n']}  ·  {tempo_txt(dur)}"

    def publicar_estado():
        ativas = [c for c in camaras if ativa[c]]
        texto = no_ros.publicar_estado({"stamp_ns": time.time_ns(), "ativas": ativas,
                                        "desligadas": [c for c in camaras if not ativa[c]],
                                        "modo": modo, "pronto": True})
        gravador.estado(ativas, texto)

    def publicar_painel(cam, corrigida, extra_info=None):
        info = {"camara": cam, "modo": modo, "tempo_s": round(agora_s(), 2), "corrigida": corrigida,
                "estado_cal": ("corrigida" if corrigida else "sem correção" if sem_correcao
                               else "sem calibração"),
                "tempos_ms": {k: (round(v, 1) if v is not None else None) for k, v in tempos.items()},
                "freq": round(freq[cam], 2) if freq[cam] else None, "registo": texto_registo(),
                "nome_modelo": nome_modelo, "dispositivos": dispositivos, "processamento": processar}
        rep = no_ros.reproducao or {}
        if rep.get("duracao_s"):
            info["total_s"] = rep["duracao_s"]
        if extra_info:
            info.update(extra_info)
        no_ros.publicar_painel(info)

    def alternar_trecho():
        """Tecla R / trecho.sh: começa um trecho (grava o vídeo original e as deteções) ou termina-o."""
        if not ao_vivo:
            print(f"[{tempo_txt(agora_s())}] Em reprodução os trechos são os reproduzidos (gravados sozinhos).")
            return
        if gravador.trecho is None:
            n = gravador.iniciar_trecho()
            print(f"[{tempo_txt(agora_s())}] Trecho {n} iniciado: a gravar o vídeo original"
                  + (" e as deteções" if processar else "")
                  + ("" if all(ativa.values()) else
                     f" (só da câmara {', '.join(c for c in camaras if ativa[c])}: a outra está desligada)"))
        else:
            t = gravador.terminar_trecho()
            print(f"[{tempo_txt(agora_s())}] Trecho {t['n']} terminado: {tempo_txt(t['inicio_s'])} a "
                  f"{tempo_txt(t['fim_s'])}, " + ", ".join(f"câmara {c}: {k} imagens"
                                                         for c, k in t["imagens_por_camara"].items()))

    def alternar(cam):
        """Liga / desliga a deteção da câmara da direita (a da esquerda fica sempre ligada)."""
        if cam != direita:
            return
        agora = agora_s()
        ativa[cam] = not ativa[cam]
        if decisao_local is not None:
            decisao_local.remover(cam)            # a parte desta câmara fica desconhecida
        if ativa[cam]:
            desligada[cam].append((desligada_desde[cam], agora))
            desligada_desde[cam] = None
            no_ros.ultimo_frame[cam] = None        # recomeça na próxima imagem (a mais recente)
            t_ant[cam] = None
            print(f"[{tempo_txt(agora)}] Câmara {cam}: deteção LIGADA")
        else:
            desligada_desde[cam] = agora
            print(f"[{tempo_txt(agora)}] Câmara {cam}: deteção DESLIGADA "
                  f"(a câmara {', '.join(c for c in camaras if ativa[c])} passa a ser processada mais vezes"
                  + ("; o vídeo desta câmara deixa de ser gravado nos trechos)" if gravar else ")"))
        publicar_estado()

    publicar_estado()                              # também diz ao reprodutor que já se pode começar
    if ao_vivo:
        print(f"Sessão: {sessao}  (gravação só nos trechos, imagens em JPEG: {gravador.caminho})")
    elif gravar:
        print(f"Reprodução de: {bag_reproducao}  (os tempos são os do bag; gravação dos trechos reproduzidos "
              f"em {gravador.caminho})")
    else:
        print(f"Reprodução de: {bag_reproducao}  (nada é gravado; os tempos são os do bag)")
    print(f"A aguardar imagens da(s) câmara(s) {', '.join(camaras)} ({modo}; "
          + ("sem visualizador)" if sem_interface else "o ecrã é o do visualizador)") + "...")
    print("--- CONTROLOS (na janela do visualizador, ou com os scripts noutro terminal) ---")
    if ao_vivo:
        print("[R]      : Começar / terminar um trecho (só nos trechos se grava o vídeo original e as deteções)"
              "  - ou: bash scripts/trecho.sh")
    else:
        print("[Espaço] : Pausar / retomar a reprodução")
    if direita and processar:
        print(f"[D]      : Desligar / voltar a ligar a deteção da câmara {direita} (direita)"
              "  - ou: bash scripts/alternar_camara.sh")
    print("[Q] [Esc]: Terminar  (ou Ctrl + C neste terminal)")
    if registar_tudo and ao_vivo:
        alternar_trecho()
    elif ao_vivo:
        print(("A deteção já está a correr; " if processar else "") + "nada é gravado até começar um trecho.")

    try:
        while rclpy.ok():
            # comandos recebidos pelo tópico (visualizador, trecho.sh, alternar_camara.sh)
            sair = False
            while no_ros.comandos:
                cmd = no_ros.comandos.popleft()
                if cmd in ("alternar", "alternar_direita") and direita and processar:
                    alternar(direita)
                elif cmd == "trecho":
                    alternar_trecho()
                elif cmd == "terminar":
                    sair = True
            if sair:
                print(f"[{tempo_txt(agora_s())}] Terminado pelo visualizador (tecla Q).")
                break
            rep = no_ros.reproducao or {}
            if not ao_vivo and rep.get("estado") == "fim" and all(no_ros.ultimo_frame[c] is None
                                                                for c in camaras if ativa[c]):
                print(f"[{tempo_txt(agora_s())}] Fim do bag.")
                break

            if not processar:
                # só gravação: o painel do visualizador diz o estado da gravação, 2 vezes por segundo
                for cam in camaras:
                    if time.time() - t_painel[cam] > 0.5:
                        t_painel[cam] = time.time()
                        publicar_painel(cam, False, {"estado_cal": "imagem original"})
                time.sleep(0.05)
                continue

            processou = False
            for cam in camaras:
                dados_img = no_ros.ultimo_frame[cam]
                if dados_img is None or not ativa[cam]:
                    continue
                no_ros.ultimo_frame[cam] = None
                chegada = no_ros.chegada_ns[cam] or time.monotonic_ns()
                espera_ms = (time.monotonic_ns() - chegada) / 1e6
                ms_img = {}
                msg = deserialize_message(dados_img, ROSImage)
                frame = leitura_bag.imagem_bgr(msg)
                if frame is None:
                    continue
                processou = True
                t_inicio = time.perf_counter()
                corrigida = cam in corretor
                if corrigida:
                    frame = corretor[cam](frame)

                # Processamento (todos em ONNX), sobre a imagem corrigida e ainda sem desenhos
                t = time.perf_counter()
                chave = (cam, frame.shape[1], frame.shape[0], corrigida)
                if chave not in cortes_linhas:          # corte do topo da câmara (montagem)
                    calib = corretor[cam].calibracao if cam in corretor else calibracao_sem_correcao.get(cam)
                    k = geometria.matriz_intrinseca(calib, frame.shape[1], frame.shape[0], corrigida) \
                        if calib is not None else None
                    cortes_linhas[chave] = geometria.corte_linhas(montagem, cam, k, frame.shape[0])
                linhas_frame = detetor_linhas.detetar(frame, cortes_linhas[chave], cam)
                ms_img["linhas"] = (time.perf_counter() - t) * 1000
                media("linhas", ms_img["linhas"])
                t = time.perf_counter()
                mascara_estrada = detetor_estrada.detetar(frame)
                ms_img["estrada"] = (time.perf_counter() - t) * 1000
                media("estrada", ms_img["estrada"])
                t = time.perf_counter()
                caixas = detetor_objetos.detetar(frame)
                ms_img["objetos"] = (time.perf_counter() - t) * 1000
                media("objetos", ms_img["objetos"])

                # Publicar as deteções (o mesmo formato do registo offline, com os contornos da estrada,
                # que o visualizador desenha)
                t_img = stamp_ns(msg)
                dados = registo.dados_deteccoes(caixas, linhas_frame, mascara_estrada, t_img,
                                                corrigida=corrigida, camara=cam)
                trecho = gravador.n_trecho_da_imagem(cam, t_img)   # o trecho em que a imagem fica gravada

                # Decisão local: a camada desta câmara na grelha (a partir das mesmas deteções), a grelha
                # junta, as faixas, os objetos seguidos e os três avisos (decisao.py, o mesmo do offline)
                if decisao_local is not None and no_ros.estrada_bruta is not None:
                    # parte 2: a estrada mais recente (/estrada/centro), em Frenet nos avisos
                    dados_e, t_chegada = no_ros.estrada_bruta
                    no_ros.estrada_bruta = None
                    from nav_msgs.msg import Path as RosPath
                    m_e = deserialize_message(dados_e, RosPath)
                    decisao_local.atualizar_estrada(*outros_sensores.pontos_do_caminho(m_e),
                                                    outros_sensores.stamp_ns(m_e.header, t_chegada))
                if decisao_local is not None and no_ros.lidar_bruto:
                    # parte 2: LiDAR 3D frontal do G01 (/g01/caixas_obstaculos, /g01/obstaculos, /g01/estrada)
                    item = no_ros.lidar_bruto.pop("caixas", None)
                    if item is not None:
                        from visualization_msgs.msg import MarkerArray
                        dados_l, t_chegada = item
                        m_l = deserialize_message(dados_l, MarkerArray)
                        caixas_l, _, t_l = lidar_frontal.ler_caixas_markers(m_l, t_chegada)
                        decisao_local.atualizar_lidar_frontal_caixas(caixas_l, t_l)
                    for papel, metodo in (("obstaculos", decisao_local.atualizar_lidar_frontal_obstaculos),
                                          ("estrada", decisao_local.atualizar_lidar_frontal_estrada)):
                        item = no_ros.lidar_bruto.pop(papel, None)
                        if item is not None:
                            from sensor_msgs.msg import PointCloud2
                            dados_l, t_chegada = item
                            m_l = deserialize_message(dados_l, PointCloud2)
                            pts_l = lidar_frontal.ler_pointcloud2_xyz(m_l)
                            metodo(pts_l, outros_sensores.stamp_ns(m_l.header, t_chegada))
                if decisao_local is not None and no_ros.odom_bruta:
                    # parte 2: velocidade real do carro (G07 ESKF 3D / NovAtel / odom)
                    from nav_msgs.msg import Odometry
                    for fonte_o in list(no_ros.odom_bruta):
                        item = no_ros.odom_bruta.pop(fonte_o, None)
                        if item is None:
                            continue
                        dados_o, t_chegada = item
                        res_o = estado_veiculo.ler_odometria(deserialize_message(dados_o, Odometry), t_chegada)
                        if res_o is not None:
                            decisao_local.atualizar_odometria(*res_o, fonte=fonte_o)
                if decisao_local is not None and no_ros.direcao_bruta is not None:
                    # parte 2: ângulo das rodas do CAN (G07)
                    dados_d, t_chegada = no_ros.direcao_bruta
                    no_ros.direcao_bruta = None
                    try:
                        from ackermann_msgs.msg import AckermannDriveStamped
                        res_d = estado_veiculo.ler_direcao(
                            deserialize_message(dados_d, AckermannDriveStamped), t_chegada)
                        if res_d is not None:
                            decisao_local.atualizar_direcao(*res_d)
                    except ImportError:
                        pass
                if decisao_local is not None and no_ros.gnss_bruto:
                    # parte 2: GNSS filtrado ESKF 3D / NovAtel (G07)
                    from sensor_msgs.msg import NavSatFix
                    for fonte_g in list(no_ros.gnss_bruto):
                        item = no_ros.gnss_bruto.pop(fonte_g, None)
                        if item is None:
                            continue
                        dados_g, t_chegada = item
                        res_g = estado_veiculo.ler_gnss_msg(deserialize_message(dados_g, NavSatFix), t_chegada)
                        if res_g is not None:
                            decisao_local.atualizar_gnss(*res_g, fonte=fonte_g)
                if decisao_local is not None and cam in montagem["camaras"]:
                    calib = corretor[cam].calibracao if cam in corretor else calibracao_sem_correcao.get(cam)
                    k = geometria.matriz_intrinseca(calib, frame.shape[1], frame.shape[0], corrigida)
                    if k is not None:
                        t = time.perf_counter()
                        r = decisao_local.atualizar(cam, k, frame.shape[1], frame.shape[0], t_img, mascara_estrada,
                                                    caixas, linhas_frame, frame)   # frame: o tipo das linhas
                        msg_g = no_ros.publicar_grelha(r["grelha"], grelha, montagem.get("frame_carro", "base_link"),
                                                       msg.header.stamp)
                        if gravador.trecho is not None:
                            gravador.mensagem("grelha", serialize_message(msg_g), t_img)
                        ms_img["decisao"] = (time.perf_counter() - t) * 1000
                        media("grelha", ms_img["decisao"])
                        avisos = {"aviso": ({"stamp_ns": t_img, **r["faixa"]}, no_ros.pub_aviso),
                                  "aviso_saida": ({"stamp_ns": t_img, **r["saida"]}, no_ros.pub_saida),
                                  "aviso_colisao": ({"stamp_ns": t_img, **r["colisao"]}, no_ros.pub_colisao),
                                  "aviso_ultrapassagem": ({"stamp_ns": t_img, **r["ultrapassagem"]},
                                                          no_ros.pub_ultrapassagem)}
                        for chave, (conteudo, pub) in avisos.items():
                            texto_aviso = no_ros.publicar_texto(pub, json.dumps(conteudo, separators=(",", ":"),
                                                                                ensure_ascii=False))
                            if gravador.trecho is not None:
                                gravador.mensagem(chave, gravacao_online.cdr_string(texto_aviso), t_img)
                        # contagens (para o resumo) e o terminal (só quando o estado muda)
                        resumo_av["sessao"].juntar(r, t_img)
                        if trecho is not None:
                            resumo_av.setdefault(str(trecho), resumo_avisos.ResumoAvisos()).juntar(r, t_img)
                        filtros = ("sessao", "trechos") if trecho is not None else ("sessao",)
                        mudancas = []
                        for lado in aviso_faixa.LADOS:
                            f_, s_ = r["faixa"][lado], r["saida"][lado]
                            for filtro in filtros:
                                contar(filtro, "faixa", f_["estado"], lado)
                                contar(filtro, "saida", s_["estado"], lado)
                            mudancas.append((("faixa", lado), (f_["estado"], f_.get("angulo_morto"),
                                                               f_.get("aproximacao_rapida")),
                                             f"Mudança de faixa ({lado}): {aviso_faixa.texto(f_)}"))
                            mudancas.append((("saida", lado), (s_["estado"], s_.get("perigo")),
                                             f"Saída de faixa ({lado}): {aviso_saida_faixa.texto(s_)}"))
                        for filtro in filtros:
                            contar(filtro, "colisao", r["colisao"]["estado"])
                        mudancas.append((("colisao",), (r["colisao"]["estado"], r["colisao"].get("zona")),
                                         f"Colisão: {aviso_colisao.texto(r['colisao'])}"))
                        for chave, estado, txt in mudancas:
                            if ultimo_aviso.get(chave) != estado:
                                ultimo_aviso[chave] = estado
                                print(f"[{tempo_txt(agora_s())}] {txt}")
                # tempos desta imagem (frequência e latência), na mensagem das deteções
                ms_img["total"] = (time.perf_counter() - t_inicio) * 1000
                lat_ms = (time.monotonic_ns() - chegada) / 1e6
                dados["tempos_ms"] = {k: round(v, 1) for k, v in ms_img.items()}
                dados["espera_ms"] = round(espera_ms, 1)
                dados["latencia_ms"] = round(lat_ms, 1)
                texto = json.dumps(dados, separators=(",", ":"))
                trecho = gravador.deteccoes(cam, texto, t_img)    # gravada só dentro de um trecho
                # as deteções são publicadas depois dos avisos: o visualizador desenha a imagem quando as
                # recebe, e já tem os avisos de colisão dessa imagem
                no_ros.publicar_texto(no_ros.pubs_dados[cam], texto)
                latencias[cam].append(lat_ms)
                esperas[cam].append(espera_ms)
                fim_ns = time.monotonic_ns()
                if proc_ini_fim[cam][0] is None:
                    proc_ini_fim[cam][0] = fim_ns
                proc_ini_fim[cam][1] = fim_ns
                # resumo em memória: só o que as estatísticas usam (e o trecho, para o filtro do resumo)
                resumo_det[cam][t_img] = {"objetos": [{"classe": o["classe"], "confianca": o["confianca"]}
                                                      for o in dados["objetos"]],
                                          "n_linhas": len(dados["linhas"]),
                                          "estrada_percentagem": dados["estrada_percentagem"],
                                          "trecho": trecho}
                n_img[cam] += 1
                agora = time.perf_counter()
                if t_ant[cam] is not None and agora > t_ant[cam]:
                    f = 1 / (agora - t_ant[cam])
                    freq[cam] = f if freq[cam] is None else 0.9 * freq[cam] + 0.1 * f
                t_ant[cam] = agora
                soma_ms["total"] += (time.perf_counter() - t_inicio) * 1000
                publicar_painel(cam, corrigida, {"stamp_ns": t_img})

            if not processou:
                time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        fim = agora_s()
        for c in camaras:
            if desligada_desde[c] is not None:
                desligada[c].append((desligada_desde[c], fim))
        trechos = []
        try:
            trechos = gravador.fechar(None if ao_vivo else parte_atual["fim"])
            if gravar:
                mostrar_trechos(trechos, gravador)
        except Exception as e:
            print(f"Aviso: a gravação não terminou bem ({type(e).__name__}: {e}); o bag pode ficar sem "
                  "índice (o offline lê-o na mesma).")
        try:
            ref_ns = inicio_ns()
        except Exception:
            ref_ns = None
        try:
            gravar_resumo(sessao, inicio, fim, camaras, corretor, origem_calib, sem_correcao, sem_interface,
                          n_img, desligada, soma_ms, detetor_objetos, detetor_linhas, detetor_estrada,
                          nome_modelo, resumo_det, trechos, gravador,
                          avisos={"sessao": contagem["sessao"]["faixa"], "trechos": contagem["trechos"]["faixa"],
                                  "saida": {f: contagem[f]["saida"] for f in contagem},
                                  "colisao": {f: contagem[f]["colisao"] for f in contagem},
                                  "planeador": dict(no_ros.contagem_planeador)} if grelha is not None else None,
                          info_grelha=None if grelha is None else {
                              "topico": topico_grelha, "frame": montagem.get("frame_carro", "base_link"),
                              "resolucao": grelha.res, "x": [grelha.x_min, grelha.x_max],
                              "y": [grelha.y_min, grelha.y_max], "camaras": montagem["camaras"]},
                          modo=modo, relogio_pc=est_relogio or None,
                          resumo_av=resumo_av if grelha is not None else None, inicio_ref_ns=ref_ns,
                          desempenho=desempenho(camaras, n_img, no_ros, proc_ini_fim, latencias, esperas),
                          origem=None if ao_vivo else {"tipo": "reproducao", "bag": bag_reproducao,
                                                      **{k: v for k, v in (no_ros.reproducao or {}).items()
                                                         if k in ("inicio_ns", "duracao_s", "trechos", "relogio")}})
        except Exception as e:
            print(f"Aviso: não foi possível gravar o resumo ({type(e).__name__}: {e}).")
        if rclpy.ok():
            rclpy.shutdown()


def _estatistica(valores):
    if not valores:
        return None
    v = np.asarray(valores, dtype=float)
    return {"media": round(float(v.mean()), 1), "mediana": round(float(np.median(v)), 1),
            "p95": round(float(np.percentile(v, 95)), 1), "maximo": round(float(v.max()), 1)}


def desempenho(camaras, n_img, no_ros, proc_ini_fim, latencias, esperas):
    """Frequência e latência de cada câmara: imagens recebidas e processadas (e por segundo, entre a
    primeira e a última de cada), a fração processada e a latência (ms, da chegada à publicação)."""
    res = {}
    for c in camaras:
        rec = no_ros.recebidas.get(c, 0)
        a, b = no_ros.chegadas.get(c, [None, None])
        pa, pb = proc_ini_fim[c]
        res[c] = {"imagens_recebidas": rec,
                  "imagens_processadas": n_img[c],
                  "recebidas_por_segundo": round((rec - 1) / ((b - a) / 1e9), 2) if a and b and b > a else None,
                  "processadas_por_segundo": round((n_img[c] - 1) / ((pb - pa) / 1e9), 2)
                  if pa and pb and pb > pa else None,
                  "fracao_processada": round(n_img[c] / rec, 3) if rec else None,
                  "latencia_ms": _estatistica(latencias[c]),
                  "espera_ms": _estatistica(esperas[c])}
    return res


def mostrar_trechos(trechos, gravador):
    gravados = [t for t in trechos if t["imagens"]]
    if not gravados:
        print("\nNenhum trecho gravado: a sessão não guardou vídeo (só o resumo das deteções).")
        return
    tamanho = gravador.tamanho_bytes / 1e9
    print(f"\nGravação: {gravador.caminho}  ({tamanho:.2f} GB, {len(gravados)} trecho(s))")
    for t in trechos:
        print(f"  trecho {t['n']}: {tempo_txt(t['inicio_s'])} a {tempo_txt(t['fim_s'])}  ("
              + ", ".join(f"câmara {c}: {k} imagens, {t['deteccoes_por_camara'].get(c, 0)} com deteções"
                          for c, k in t["imagens_por_camara"].items()) + ")")


def _resumos_por_camara(resumo_det, camaras, filtro):
    """{"Ambas": ..., "5": ..., "8": ...} só com as deteções em que filtro(dados) é verdadeiro."""
    sel = {c: {t: d for t, d in resumo_det[c].items() if filtro(d)} for c in camaras}
    resumos = {}
    if len(camaras) > 1:
        resumos["Ambas"] = registo.resumo_deteccoes(sel)
    for c in camaras:
        resumos[c] = registo.resumo_deteccoes({c: sel[c]})
    return resumos


def _trecho_para_json(t, gravador):
    """Trecho como fica no resumo (tempos em s desde o início da sessão)."""
    def rel(x):
        return round((x - gravador.inicio_ns) / 1e9, 3)
    return {"n": t["n"], "inicio_ns": t["inicio_ns"], "fim_ns": t["fim_ns"],
            "inicio_s": t["inicio_s"], "fim_s": t["fim_s"],
            "duracao_s": round(t["fim_s"] - t["inicio_s"], 3),
            "imagens": t["imagens"], "imagens_por_camara": t["imagens_por_camara"],
            "deteccoes_por_camara": t["deteccoes_por_camara"],
            "camaras_gravadas_s": {c: [[rel(a), rel(b)] for a, b in ints]
                                   for c, ints in t["intervalos_por_camara"].items()},
            # partes do trecho em que a câmara esteve desligada (tecla D): sem vídeo nem deteções dela
            "camaras_desligadas_s": {c: [[rel(a), rel(b)] for a, b in _complemento(
                ints, t["evento_inicio_ns"], t["evento_fim_ns"]) if b - a > 50_000_000]
                for c, ints in t["intervalos_por_camara"].items()}}


def _resumo_avisos_json(resumo_av, inicio_ns):
    if not resumo_av:
        return None
    res = {k: r.para_json(inicio_ns) for k, r in resumo_av.items()}
    por_trecho = [v for k, v in res.items() if k != "sessao"]
    if por_trecho:
        res["trechos"] = resumo_avisos.juntar_resumos(por_trecho)
    return res


def _complemento(intervalos, inicio, fim):
    """Partes de [inicio, fim] fora dos intervalos dados (ordenados)."""
    res, cursor = [], inicio
    for a, b in sorted(intervalos):
        if a > cursor:
            res.append((cursor, a))
        cursor = max(cursor, b)
    if cursor < fim:
        res.append((cursor, fim))
    return res


def gravar_resumo(sessao, inicio, duracao_s, camaras, corretor, origem_calib, sem_correcao, sem_interface,
                  n_img, desligada, soma_ms, det_obj, det_lin, det_est, nome_modelo, resumo_det,
                  trechos=(), gravador=None, info_grelha=None, avisos=None, modo="tempo real", relogio_pc=None,
                  origem=None, resumo_av=None, inicio_ref_ns=None, desempenho=None):
    """Estatísticas da sessão (como no Resumo do offline) em data/<sessão>/resumo_online.json."""
    total = sum(n_img.values())
    # Filtros do resumo: a sessão inteira (tudo o que foi detetado), só os trechos gravados, e cada trecho
    resumos_por_filtro = {"sessao": _resumos_por_camara(resumo_det, camaras, lambda d: True)}
    if trechos:
        resumos_por_filtro["trechos"] = _resumos_por_camara(resumo_det, camaras,
                                                            lambda d: d.get("trecho") is not None)
        for t in trechos:
            resumos_por_filtro[str(t["n"])] = _resumos_por_camara(
                resumo_det, camaras, lambda d, n=t["n"]: d.get("trecho") == n)
    resumos = resumos_por_filtro["sessao"]
    ativa_s = {c: duracao_s - sum(b - a for a, b in desligada[c]) for c in camaras}
    resumo = {
        "tipo": "resumo_online",
        "processado_com": "processar_tempo_real.py (online)",
        "modo": modo,                               # "tempo real", "reprodução" ou "sem processamento"
        "origem": origem,                           # reprodução: o bag reproduzido (senão None: câmaras)
        "relogio": relogio_pc,                      # relógio do PC no arranque (NTP; relogio.py)
        "sessao": sessao,
        "inicio": inicio.isoformat(timespec="seconds"),
        "duracao_s": round(duracao_s, 1),
        "com_interface": not sem_interface,
        "camaras": [{"camara": c,
                     "topico_imagem": f"/camara{c}/image_raw",
                     "topico_gravado": gravacao_online.topico_imagem(c)
                     if gravador is not None and gravador.tamanho_bytes else None,
                     "topico_deteccoes": registo.topico_deteccoes(c),
                     "correcao": origem_calib[c] if c in corretor else
                     ("desligada (--sem-correcao)" if sem_correcao else None),
                     "imagens_processadas": n_img[c],
                     # em reprodução, a duração da sessão é a do bag (com as partes não reproduzidas): as
                     # imagens por segundo são as do processamento (desempenho)
                     "deteccoes_por_segundo": ((desempenho or {}).get(c) or {}).get("processadas_por_segundo")
                     if modo == "reprodução" else
                     (round(n_img[c] / ativa_s[c], 2) if ativa_s[c] > 0 else None),
                     "desligada_s": [[round(a, 1), round(b, 1)] for a, b in desligada[c]]} for c in camaras],
        "modelos": {} if det_obj is None else {
            "objetos": {"nome": nome_modelo["objetos"], "dispositivo": det_obj.dispositivo,
                        "confianca_minima": det_obj.confianca,
                        "classes": [det_obj.nomes[i] for i in det_obj.classes_ids]
                        if det_obj.classes_ids is not None else "todas"},
            "linhas": {"nome": nome_modelo["linhas"], "dispositivo": det_lin.dispositivo,
                       "confianca_minima": det_lin.cfg["conf_threshold"],
                       "corte_topo": det_lin.cortes or det_lin.cfg["corte_topo"]},
            "estrada": {"nome": nome_modelo["estrada"], "dispositivo": det_est.dispositivo,
                        "confianca_minima": det_est.confianca},
        },
        "tempo_medio_ms": {k: round(soma_ms[k] / total, 1) for k in soma_ms} if total else {},
        # frequência e latência por câmara (recebidas, processadas e por segundo, latência da chegada à publicação)
        "desempenho": desempenho,
        # gravação: só os trechos (vídeo original e deteções); tempos em s desde o início da sessão
        "gravacao": {"ficheiro": gravador.caminho.name if gravador and gravador.tamanho_bytes else None,
                     "tamanho_bytes": gravador.tamanho_bytes if gravador else 0,
                     "inicio_ns": gravador.inicio_ns if gravador else None,
                     "imagens": "JPEG (sensor_msgs/CompressedImage)" if gravador and gravador.tamanho_bytes else None,
                     # imagens comprimidas por este programa (o driver não publicou a versão comprimida)
                     "comprimidas_pelo_processamento": dict(gravador.comprimidas_aqui) if gravador else {}},
        "trechos": [_trecho_para_json(t, gravador) for t in trechos],
        "grelha_local": info_grelha,                # tópico, limites e montagem das câmaras (ou None)
        # avisos (imagens processadas em cada estado): mudança de faixa por lado ("sessao", "trechos"),
        # saída de faixa por lado ("saida"), colisão ("colisao"), e estados do planeador
        "decisao_local": avisos,
        # resumo dos avisos (resumo_avisos.py, o mesmo do ensaio.json do offline): "sessao", "trechos" (todos
        # juntos) e "1", "2", ... (cada trecho); "t_s" dos alertas em s desde o início da sessão
        "avisos": _resumo_avisos_json(resumo_av, inicio_ref_ns),
        "resumos": resumos,                         # a sessão inteira (como antes)
        "resumos_por_filtro": resumos_por_filtro,   # "sessao", "trechos" e "1", "2", ... (cada trecho)
    }
    pasta = PASTA_REGISTO / sessao
    pasta.mkdir(parents=True, exist_ok=True)
    caminho = pasta / "resumo_online.json"
    caminho.write_text(json.dumps(resumo, indent=2, ensure_ascii=False), encoding="utf-8")
    if relogio_pc is not None and not relogio_pc.get("ok"):
        from . import relogio
        print(f"Relógio do PC: {relogio.resumo_curto(relogio_pc)}")
    print(f"\nDuração: {tempo_txt(duracao_s)}  ·  imagens processadas: "
          + ", ".join(f"câmara {c}: {n_img[c]}" for c in camaras))
    print(f"Resumo gravado em: {caminho}")


if __name__ == '__main__':
    main()
