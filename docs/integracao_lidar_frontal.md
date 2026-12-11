# Integração do LiDAR 3D Frontal (G01) com as Câmaras Laterais (G05) — Ultrapassagens

Guia prático para combinar a perspetiva **frontal** do LiDAR 3D Velodyne VLP-16 do **G01** ([VA-2026-2027/G01_LiDAR_3D_Frontal](https://github.com/VA-2026-2027/G01_LiDAR_3D_Frontal)) com a perspetiva **lateral/traseira** das câmaras Astra do **G05**, permitindo decidir ultrapassagens em segurança e alimentar a zona frontal da grelha `/g05/grelha_local` (para o planeador A\* e `va_manobras`).

## 1. Papel complementar de cada sensor nas ultrapassagens

| Perspetiva / Decisão | Câmaras laterais (G05, `x ∈ [-30; +2] m`) | LiDAR 3D frontal (G01, `x ∈ [-2; +15] m`) |
|---|---|---|
| **Motivo da ultrapassagem (obstáculo à frente)** | Não vê à frente | **Principal** — deteta obstáculos/veículos à frente na própria faixa (`/g01/caixas_obstaculos` + `/g01/obstaculos`) e mede distância e TTC frontal |
| **Faixa de ultrapassagem livre à frente** | Não vê à frente | **Principal** — verifica se a faixa adjacente está desimpedida à frente (`x ∈ [0; 15] m`) |
| **Faixa ao lado livre atrás e no ângulo morto** | **Principal** — máscara densa YOLOP (`LIVRE` vs `SEM_FAIXA`) + veículos atrás/ângulo morto (`aviso_faixa.py`) | Não cobre a traseira |
| **Legalidade da ultrapassagem (linha contínua vs. tracejada)** | **100% G05** — CLRNet + `tipo_linha.py` (`PODE MUDAR` / `NÃO PODE MUDAR`) e aviso de saída de faixa | O LiDAR não vê pintura |
| **Grelha local `/g05/grelha_local` (`x ∈ [-30; +20] m`)** | Cobre toda a zona lateral e traseira | Cobre a estrada e os obstáculos à frente, permitindo ao planeador A\* (`local_astar`) desviar obstáculos reais |

### Decisão combinada (`/g05/aviso_ultrapassagem`)
Publicado pelo nó `percecao` (`aviso_ultrapassagem.py`, JSON):
* `NAO_PRECISA`: via livre à frente na própria faixa.
* `PODE_ULTRAPASSAR`: obstáculo à frente na própria faixa (G01) + faixa ao lado livre à frente (G01) + faixa ao lado `LIVRE` atrás/ângulo morto (G05) + sem linha contínua.
* `BLOQUEADA_FRENTE`: obstáculo à frente na faixa ao lado (G01).
* `BLOQUEADA_ATRAS`: faixa ao lado `OCUPADA` atrás ou no ângulo morto (G05).
* `NAO_PODE_LINHA`: linha contínua detetada pelas câmaras (G05).
* `SEM_FAIXA` / `SEM_INFORMACAO`: sem faixa circulável ou falta visão de um dos sensores.

> **Proteção contra falsos positivos:** as caixas do G01 passam por seguimento temporal (`SeguidorLidarFrontal`, `min_frames_confirmacao: 2`) e caixas de ameaça `low` (muros/sebes laterais) entram na grelha como obstáculo mas não disparam falsas ultrapassagens nem colisão frontal.

## 2. Tópicos ROS 2 e alinhamento de referenciais

O **G01 e o G05 usam exatamente o mesmo `base_link`** (origem no chão ao centro do eixo traseiro; carro de `x ≈ -0,6` a `+3,1 m`), pelo que os desvios em `src/va_g05/config/montagem_camaras.yaml` (`lidar_frontal`) vêm a `0.0` por omissão (ajustáveis caso medirem alguma diferença no carro).

| Tópico (G01) | Tipo | Utilização no G05 |
|---|---|---|
| `/g01/estrada` | `sensor_msgs/PointCloud2` | Marca a estrada à frente como `LIVRE` na grelha `/g05/grelha_local` |
| `/g01/obstaculos` | `sensor_msgs/PointCloud2` | Marca obstáculos à frente como `OCUPADO` na grelha (e reserva na ultrapassagem) |
| `/g01/caixas_obstaculos` | `visualization_msgs/MarkerArray` | Caixas orientadas 3D + seguimento + TTC frontal (`aviso_colisao` zona `frente` e `aviso_ultrapassagem`) |
| `/g01/limites_estrada` | `visualization_msgs/MarkerArray` | Gravado nos trechos MCAP e visualizado no RViz |
| `/g01/estado` | `std_msgs/String` | Gravado nos trechos MCAP |

Todos estes tópicos são subscritos e gravados automaticamente nos trechos MCAP via `LIDAR_FRONTAL` no `.env` (`LIDAR_FRONTAL=nenhum` desliga). Sem o G01 ativo, o G05 funciona normalmente como na Parte 1.

## 3. Instalação leve em Linux (otimizada para ~30 GB livres)

* A imagem do **G05 (`va/g05:latest`) não ganha nenhuma dependência extra** (a leitura de `PointCloud2` usa apenas `numpy`).
* O ficheiro `docker/Dockerfile.g01-leve` + `compose.lidar_frontal.yaml` partilha a base `ros:jazzy-ros-base` com o G05, usa `open3d-cpu` e **não instala cópias duplicadas de `rviz2` nem `foxglove-bridge`** (poupa ~1,5 GB), montando o código do G01 em só leitura a partir do clone local.

```bash
# 1. Clonar o repositório do G01 ao lado deste (ou ajustar G01_DIR no .env)
git clone --depth 1 https://github.com/VA-2026-2027/G01_LiDAR_3D_Frontal.git ../G01_LiDAR_3D_Frontal

# 2. Construir a imagem do G05
docker compose build

# 3. Construir a imagem leve do G01 (sem duplicar RViz/Foxglove)
docker compose -f compose.yaml -f compose.lidar_frontal.yaml --profile lidar_frontal build
# (Se só for reproduzir bags já com /velodyne_points, sem o driver Velodyne: G01_COM_VELODYNE=0 ...)

# 4. Limpar cache intermédia de build
docker builder prune -f
docker system df
```

> **Disco externo:** defina `DADOS=/media/<utilizador>/<disco_externo>/g05` no `.env` para todas as gravações MCAP ficarem no disco externo.

## 4. Como correr

### A) No carro, com o G01 noutro PC na mesma rede (`ROS_DOMAIN_ID=42`, NTP sincronizado)
```bash
bash scripts/online.sh 5 8 --rviz
```

### B) Tudo no mesmo PC Linux (G05 + G01 via overlay leve)
*(Se ligar o Velodyne frontal diretamente ao PC por Ethernet, configurar IP estático `192.168.0.100/24`; sensor em `192.168.0.203:2368`.)*

```bash
# Ao vivo com câmaras + perceção frontal G01 + driver Velodyne VLP-16:
bash scripts/online.sh 5 8 --lidar-frontal --lidar-driver --rviz

# Com câmaras + perceção frontal G01 (quando /velodyne_points já vem da rede):
bash scripts/online.sh 5 8 --lidar-frontal --rviz

# Reprodução de um bag gravado com câmaras + G01:
bash scripts/online.sh --bag /media/<utilizador>/<disco>/g05/<sessao>/<bag>.mcap --rviz
```

### C) Offline (`venv`)
Se o bag MCAP contiver os tópicos `/g01/*`, o `offline/processar_bag.py` lê-os e funde-os automaticamente, desenhando as caixas frontais na vista de cima e mostrando a secção **Ultrapassagem (G01 + G05)** na coluna de avisos:

```bash
python offline/processar_bag.py data/<sessao>/<bag>.mcap
```
