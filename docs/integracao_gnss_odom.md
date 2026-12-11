# Integração do GNSS / ESKF 3D, Odometria, CAN e Rota (G07) com G05 + G01

Guia para correr e fundir os dados do **Grupo 07** ([VA-2026-2027/G7-GNSS-e-Odometry](https://github.com/VA-2026-2027/G7-GNSS-e-Odometry), branch `prod`) com as câmaras laterais do **G05** e o LiDAR 3D frontal do **G01** num único portátil Linux (otimizado para discos internos com ~30 GB livres e gravação em disco externo).

## 1. Tópicos do G07 e impacto na decisão

O nó `percecao` do G05 subscreve e grava automaticamente (nos trechos MCAP, tanto em tempo real como em `--sem-processamento`) os tópicos do G07 via variável `GNSS_ODOM` no `.env` (`GNSS_ODOM=nenhum` desliga):

| Tópico (G07) | Tipo ROS 2 | Como o G05 o utiliza |
|---|---|---|
| `/localizacao/eskf3d/odom` *(reserva `/novatel/oem7/odom`, `/odom`)* | `nav_msgs/Odometry` | **Velocidade real do carro** no corpo (`twist.linear.x`): regra dos 2 s na colisão (`aviso_colisao`), velocidade absoluta de obstáculos à frente ($v_{\text{abs}} = v_{\text{carro}} + v_{x,\text{rel}}$: distingue carro parado de em movimento), `ttc_mudanca_s` adaptativo acima de 36 km/h (`aviso_faixa`) e supressão de falsos avisos de saída de faixa abaixo de ~11 km/h (`aviso_saida_faixa`). |
| `/can/steering_angle` | `ackermann_msgs/AckermannDriveStamped` | **Ângulo real das rodas da frente** (+ esquerda): estima curvatura $\kappa = \tan(\delta)/L$ e taxa de viragem $\omega = v\kappa$, e assinala `manobra_intencional` na saída de faixa quando o condutor vira ativamente para a linha (mantendo `perigo` se a faixa ao lado estiver `OCUPADA`). |
| `/localizacao/eskf3d` *(reserva `/novatel/oem7/fix`, `/fix`)* | `sensor_msgs/NavSatFix` | Posição filtrada ESKF 3D (funciona mesmo sem satélites/túneis): mostrada no painel e usada prioritariamente no mapa **Percurso** da GUI offline (`leitura_bag.ler_gnss`). |
| `/g07/objetivo` | `geometry_msgs/PoseStamped` | Encaminhado automaticamente para `/g05/objetivo`, permitindo ao planeador A\* (`local_astar`) seguir a rota global do G07 em vez do objetivo fixo. |
| `/g07/rota_local` | `nav_msgs/Path` | Gravado nos trechos MCAP. |

Todos os limiares estão na secção `estado_veiculo` de `src/va_g05/config/montagem_camaras.yaml`. Sem o G07 ativo, tudo funciona como antes.

## 2. Instalação leve no portátil Linux (~30 GB livres)

* **Clone leve do G07 (`sparse-checkout`):** o repositório do G07 tem ~350 MB de bags e PDFs em `data/` e `outros/Documentação_VA_Prático/`. Com `--filter=blob:none --sparse`, descarrega-se apenas `src/`, `outros/docker/` e `.env` (**< 1 MB no disco**!).
* **Imagem leve (`docker/Dockerfile.g07-leve`):** partilha `ros:jazzy-ros-base` com o G05 e o G01 e **omite `rviz2` e `foxglove-bridge`** (poupa ~1,5 GB).

```bash
# 1. Clone leve do G07 (branch prod, < 1 MB em disco)
git clone --depth 1 --branch prod --filter=blob:none --sparse \
    https://github.com/VA-2026-2027/G7-GNSS-e-Odometry.git ../G7-GNSS-e-Odometry
git -C ../G7-GNSS-e-Odometry sparse-checkout set --no-cone /src /outros/docker /.env

# 2. Construir a imagem leve do G07 (partilha a base ROS 2 com G05 e G01)
docker compose -f compose.yaml -f compose.gnss_odom.yaml --profile gnss_odom build

# 3. Limpar cache intermédia de build
docker builder prune -f
docker system df
```

## 3. Como correr os 3 grupos juntos (G05 + G01 + G07) no mesmo portátil

### A) Tempo real com interface (ou `-i` sem janela)
Arranca as câmaras (G05), o LiDAR 3D frontal (G01), o GNSS/ESKF 3D + CAN + encoder (G07) e a nossa interface `visualizador` (com secções **Ultrapassagem (G01 + G05)** e **Veículo (G07)**):

```bash
# Com janela do visualizador (+ opcionalmente --rviz ou --gnss-rota):
bash scripts/online.sh 5 8 --lidar-frontal --lidar-driver --gnss-odom

# Sem janela (mais leve em CPU/GPU):
bash scripts/online.sh 5 8 -i --lidar-frontal --lidar-driver --gnss-odom
```

### B) Só gravação na viagem (`--sem-processamento`) para processar depois offline
Desliga os modelos pesados de visão do G05 (YOLO/CLRNet/YOLOP), mantendo a gravação sincronizada de **todos os sensores** (câmaras JPEG + `/g01/*` + `/localizacao/eskf3d*` + `/novatel/oem7/*` + `/can/steering_angle`) num único bag MCAP no disco externo (`DADOS` no `.env`):

```bash
bash scripts/online.sh 5 8 -i --sem-processamento --registar-tudo --lidar-frontal --lidar-driver --gnss-odom
```

### C) Processamento offline posterior (`venv`)
O `offline/processar_bag.py` lê automaticamente as câmaras, o LiDAR frontal (G01) e o GNSS/Odometria/CAN (G07) do bag gravado, e o `offline/gui_resultados.py` usa automaticamente `/localizacao/eskf3d` no mapa **Percurso**:

```bash
python offline/processar_bag.py /media/<utilizador>/<disco>/g05/<sessao>/<bag>.mcap
```
