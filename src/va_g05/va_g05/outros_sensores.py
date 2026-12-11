# -*- coding: utf-8 -*-
"""
outros_sensores.py - Tópicos de outros sensores do carro (de outros grupos) que o G5 grava e usa (parte 2).

Na parte 2, os outros grupos publicam na mesma rede (mesmo ROS_DOMAIN_ID, mesmo relógio por NTP), entre
outros, o GNSS, a odometria, o TF do carro e a estrada (contrato da aula 11). O G5:
  * grava-os no bag da sessão, nos trechos, junto com as câmaras (gravacao_online.py), se existirem;
  * volta a publicá-los na reprodução de um bag (reprodutor.py), para os outros nós os receberem como ao vivo;
  * usa a estrada (/estrada/centro) nos avisos (decisao.py, coordenadas de Frenet) e o GNSS no mapa da
    janela de resultados do offline (tab Percurso).
Sem esses tópicos, tudo funciona como na parte 1.

Tópicos por omissão (variável OUTROS_SENSORES, no .env ou antes do scripts/online.sh: lista separada por
espaços; "topico=pacote/msg/Tipo" para um tópico com outro nome; "nenhum" desliga):
  /fix             sensor_msgs/msg/NavSatFix    GNSS (latitude, longitude)
  /odom            nav_msgs/msg/Odometry        odometria (pose e velocidade do carro)
  /tf              tf2_msgs/msg/TFMessage       TF do carro (odom -> base_link, map -> odom, ...)
  /estrada/centro  nav_msgs/msg/Path            linha de centro da faixa do carro, no base_link (aula 11)
"""
import importlib
import os

from . import gravacao_online

_SEP = "=" * 80 + "\n"
_HEADER = ("MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n" + _SEP
           + "MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n")
_POSE = ("MSG: geometry_msgs/Pose\ngeometry_msgs/Point position\ngeometry_msgs/Quaternion orientation\n" + _SEP
         + "MSG: geometry_msgs/Point\nfloat64 x\nfloat64 y\nfloat64 z\n" + _SEP
         + "MSG: geometry_msgs/Quaternion\nfloat64 x\nfloat64 y\nfloat64 z\nfloat64 w\n")
DEFINICAO_NAVSATFIX = ("std_msgs/Header header\nsensor_msgs/NavSatStatus status\nfloat64 latitude\nfloat64 longitude\n"
                       "float64 altitude\nfloat64[9] position_covariance\nuint8 position_covariance_type\n" + _SEP
                       + _HEADER + _SEP + "MSG: sensor_msgs/NavSatStatus\nint8 status\nuint16 service\n")
DEFINICAO_ODOMETRIA = ("std_msgs/Header header\nstring child_frame_id\ngeometry_msgs/PoseWithCovariance pose\n"
                       "geometry_msgs/TwistWithCovariance twist\n" + _SEP + _HEADER + _SEP
                       + "MSG: geometry_msgs/PoseWithCovariance\ngeometry_msgs/Pose pose\nfloat64[36] covariance\n"
                       + _SEP + _POSE + _SEP
                       + "MSG: geometry_msgs/TwistWithCovariance\ngeometry_msgs/Twist twist\nfloat64[36] covariance\n"
                       + _SEP + "MSG: geometry_msgs/Twist\ngeometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular\n"
                       + _SEP + "MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n")

DEFINICAO_POINTCLOUD2 = ("std_msgs/Header header\nuint32 height\nuint32 width\nsensor_msgs/PointField[] fields\n"
                         "bool is_bigendian\nuint32 point_step\nuint32 row_step\nuint8[] data\nbool is_dense\n" + _SEP
                         + _HEADER + _SEP
                         + "MSG: sensor_msgs/PointField\nuint8 INT8=1\nuint8 UINT8=2\nuint8 INT16=3\nuint8 UINT16=4\n"
                           "uint8 INT32=5\nuint8 UINT32=6\nuint8 FLOAT32=7\nuint8 FLOAT64=8\n"
                           "string name\nuint32 offset\nuint8 datatype\nuint32 count\n")

DEFINICAO_MARKER_ARRAY = (
    "visualization_msgs/Marker[] markers\n" + _SEP
    + "MSG: visualization_msgs/Marker\nstd_msgs/Header header\nstring ns\nint32 id\nint32 type\nint32 action\n"
      "geometry_msgs/Pose pose\ngeometry_msgs/Vector3 scale\nstd_msgs/ColorRGBA color\n"
      "builtin_interfaces/Duration lifetime\nbool frame_locked\ngeometry_msgs/Point[] points\n"
      "std_msgs/ColorRGBA[] colors\nstring texture_resource\nsensor_msgs/CompressedImage texture\n"
      "visualization_msgs/UVCoordinate[] uv_coordinates\nstring text\nstring mesh_resource\n"
      "visualization_msgs/MeshFile mesh_file\nbool mesh_use_embedded_materials\n" + _SEP
    + _HEADER + _SEP + _POSE + _SEP
    + "MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n" + _SEP
    + "MSG: std_msgs/ColorRGBA\nfloat32 r\nfloat32 g\nfloat32 b\nfloat32 a\n" + _SEP
    + "MSG: builtin_interfaces/Duration\nint32 sec\nuint32 nanosec\n" + _SEP
    + "MSG: sensor_msgs/CompressedImage\nstd_msgs/Header header\nstring format\nuint8[] data\n" + _SEP
    + "MSG: visualization_msgs/UVCoordinate\nfloat32 u\nfloat32 v\n" + _SEP
    + "MSG: visualization_msgs/MeshFile\nstring filename\nuint8[] data\n"
)

DEFINICAO_ACKERMANN = (
    "std_msgs/Header header\nackermann_msgs/AckermannDrive drive\n" + _SEP + _HEADER + _SEP
    + "MSG: ackermann_msgs/AckermannDrive\nfloat32 steering_angle\nfloat32 steering_angle_velocity\n"
      "float32 speed\nfloat32 acceleration\nfloat32 jerk\n"
)

DEFINICAO_POSE_STAMPED = (
    "std_msgs/Header header\ngeometry_msgs/Pose pose\n" + _SEP + _HEADER + _SEP + _POSE
)

# tipos que se sabem gravar (definição da mensagem para o MCAP)
DEFINICOES = {"sensor_msgs/msg/NavSatFix": DEFINICAO_NAVSATFIX,
              "nav_msgs/msg/Odometry": DEFINICAO_ODOMETRIA,
              "tf2_msgs/msg/TFMessage": gravacao_online.DEFINICAO_TF,
              "nav_msgs/msg/Path": gravacao_online.DEFINICAO_CAMINHO,
              "sensor_msgs/msg/PointCloud2": DEFINICAO_POINTCLOUD2,
              "visualization_msgs/msg/MarkerArray": DEFINICAO_MARKER_ARRAY,
              "ackermann_msgs/msg/AckermannDriveStamped": DEFINICAO_ACKERMANN,
              "geometry_msgs/msg/PoseStamped": DEFINICAO_POSE_STAMPED,
              "std_msgs/msg/String": gravacao_online.DEFINICAO_STRING}
TOPICO_ESTRADA = "/estrada/centro"
TIPO_GNSS = "sensor_msgs/msg/NavSatFix"
POR_OMISSAO = {"/fix": TIPO_GNSS, "/odom": "nav_msgs/msg/Odometry", "/tf": "tf2_msgs/msg/TFMessage",
               TOPICO_ESTRADA: "nav_msgs/msg/Path"}

# LiDAR 3D frontal (G01 - Velodyne VLP-16; VA-2026-2027/G01_LiDAR_3D_Frontal)
TOPICO_LIDAR_FRONTAL_ESTRADA = "/g01/estrada"
TOPICO_LIDAR_FRONTAL_OBSTACULOS = "/g01/obstaculos"
TOPICO_LIDAR_FRONTAL_CAIXAS = "/g01/caixas_obstaculos"
TOPICO_LIDAR_FRONTAL_LIMITES = "/g01/limites_estrada"
TOPICO_LIDAR_FRONTAL_ESTADO = "/g01/estado"
LIDAR_FRONTAL_POR_OMISSAO = {
    TOPICO_LIDAR_FRONTAL_ESTRADA: "sensor_msgs/msg/PointCloud2",
    TOPICO_LIDAR_FRONTAL_OBSTACULOS: "sensor_msgs/msg/PointCloud2",
    TOPICO_LIDAR_FRONTAL_CAIXAS: "visualization_msgs/msg/MarkerArray",
    TOPICO_LIDAR_FRONTAL_LIMITES: "visualization_msgs/msg/MarkerArray",
    TOPICO_LIDAR_FRONTAL_ESTADO: "std_msgs/msg/String",
}

# GNSS/ESKF 3D, Odometria, CAN e Rota (G07; VA-2026-2027/G7-GNSS-e-Odometry, branch prod)
TOPICO_G07_FIX = "/localizacao/eskf3d"
TOPICO_G07_ODOM = "/localizacao/eskf3d/odom"
TOPICO_G07_FIX_BRUTO = "/novatel/oem7/fix"
TOPICO_G07_ODOM_BRUTO = "/novatel/oem7/odom"
TOPICO_G07_DIRECAO = "/can/steering_angle"
TOPICO_G07_ROTA = "/g07/rota_local"
TOPICO_G07_OBJETIVO = "/g07/objetivo"
GNSS_ODOM_POR_OMISSAO = {
    TOPICO_G07_FIX: TIPO_GNSS,
    TOPICO_G07_ODOM: "nav_msgs/msg/Odometry",
    TOPICO_G07_FIX_BRUTO: TIPO_GNSS,
    TOPICO_G07_ODOM_BRUTO: "nav_msgs/msg/Odometry",
    TOPICO_G07_DIRECAO: "ackermann_msgs/msg/AckermannDriveStamped",
    TOPICO_G07_ROTA: "nav_msgs/msg/Path",
    TOPICO_G07_OBJETIVO: "geometry_msgs/msg/PoseStamped",
}


def _ler_lista(texto, omissao, nome_env):
    texto = (os.environ.get(nome_env, "") if texto is None else texto).strip()
    if not texto:
        return dict(omissao)
    if texto.lower() in ("nenhum", "0", "nao", "não"):
        return {}
    res = {}
    for item in texto.replace(",", " ").split():
        topico, _, tipo = item.partition("=")
        tipo = (tipo or omissao.get(topico) or POR_OMISSAO.get(topico)
                or LIDAR_FRONTAL_POR_OMISSAO.get(topico) or GNSS_ODOM_POR_OMISSAO.get(topico))
        if tipo in DEFINICOES:
            res[topico] = tipo
        else:
            print(f"Aviso: {nome_env}: {item} ignorado (tipo desconhecido; use topico=" +
                  "|".join(DEFINICOES) + ").")
    return res


def configurados(texto=None):
    """{tópico: tipo} a partir da variável OUTROS_SENSORES (vazia: os por omissão)."""
    return _ler_lista(texto, POR_OMISSAO, "OUTROS_SENSORES")


def lidar_frontal_configurados(texto=None):
    """{tópico: tipo} do LiDAR 3D frontal (G01) a partir da variável LIDAR_FRONTAL (vazia: /g01/*)."""
    return _ler_lista(texto, LIDAR_FRONTAL_POR_OMISSAO, "LIDAR_FRONTAL")


def gnss_odom_configurados(texto=None):
    """{tópico: tipo} do GNSS/ESKF 3D, odometria, CAN e rota (G07) via GNSS_ODOM (vazia: /localizacao/*, ...)."""
    return _ler_lista(texto, GNSS_ODOM_POR_OMISSAO, "GNSS_ODOM")


def todos_configurados(texto_outros=None, texto_lidar=None, texto_gnss=None):
    """Junta OUTROS_SENSORES, LIDAR_FRONTAL e GNSS_ODOM (sem duplicar tópicos)."""
    res = configurados(texto_outros)
    res.update(lidar_frontal_configurados(texto_lidar))
    res.update(gnss_odom_configurados(texto_gnss))
    return res


def chave(topico):
    """Chave do canal no GravadorTrechos."""
    return f"outro:{topico}"


def canais_para_gravar(topicos):
    """{chave: (tópico, tipo, definição)} para o GravadorTrechos (extra)."""
    return {chave(t): (t, tipo, DEFINICOES[tipo]) for t, tipo in topicos.items()}


def classe(tipo):
    """Classe ROS de "pacote/msg/Tipo" (ImportError se o pacote não existir)."""
    pacote, _, nome = tipo.split("/")
    return getattr(importlib.import_module(f"{pacote}.msg"), nome)


def stamp_ns(header, alternativa=None):
    """header.stamp em ns (ou a alternativa, se o stamp for zero)."""
    t = int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)
    return t if t > 0 or alternativa is None else int(alternativa)


def pontos_do_caminho(msg):
    """nav_msgs/Path -> (xs, ys) (listas)."""
    return [p.pose.position.x for p in msg.poses], [p.pose.position.y for p in msg.poses]
