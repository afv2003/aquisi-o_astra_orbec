# Integração do LiDAR Traseiro (G04) com as Câmaras Laterais (G05)

Guia prático para correr e validar a fusão entre as câmaras laterais do **G05** e o LiDAR traseiro Velodyne VLP-16 do **G04** ([VA-2026-2027/G04_LiDAR_Traseiro](https://github.com/VA-2026-2027/G04_LiDAR_Traseiro)) em ROS 2 Jazzy + Docker.

## 1. Arquitetura e tópicos

O G05 mantém-se totalmente desacoplado do código do G04: **subscreve os tópicos ROS 2 publicados pelo G04** no mesmo `ROS_DOMAIN_ID` (`42` por omissão) e funde-os na grelha local e nos avisos. Sem o G04 ativo, tudo continua a funcionar exatamente como antes.

| Tópico (G04) | Tipo | Como o G05 o utiliza |
|---|---|---|
| `/percecao/classificacao` | `std_msgs/String` (JSON) | Transforma os objetos (`veiculo`, `peao`) para `base_link`, faz seguimento temporal (`SeguidorLidar`) para estimar velocidade relativa e **TTC medido**, preenche a caixa na grelha e funde com os objetos das câmaras (`aviso_faixa` e `aviso_colisao`). |
| `/percecao/obstaculos` | `sensor_msgs/PointCloud2` | Marca células ocupadas (`100`) na camada `lidar_traseiro` da grelha local (`/g05/grelha_local`). |
| `/percecao/estrada` | `sensor_msgs/PointCloud2` | Marca células livres (`0`) na camada `lidar_traseiro` onde as câmaras têm zona desconhecida (ex.: imediatamente atrás do carro). |

* Os três tópicos são gravados automaticamente nos trechos MCAP do G05 (variável `LIDAR_TRASEIRO` no `.env`; `LIDAR_TRASEIRO=nenhum` desliga), reproduzidos pelo `reprodutor.py` e lidos também no modo offline (`offline/processar_bag.py`).

### Papel principal das câmaras (G05) e filtro de confirmação do LiDAR (G04)

As **câmaras laterais do G05** mantêm o protagonismo na decisão de faixa livre e na grelha local:
* **Faixa `LIVRE` e `SEM_FAIXA`:** a máscara densa do YOLOP (640×480) é o que preenche a área circulável lateral (`min_vista ≥ 50%`) e identifica bermas/passeios baixos.
* **Limites da faixa e `PODE MUDAR` / `NÃO PODE MUDAR`:** exclusivo das câmaras (CLRNet + classificação de linha contínua/tracejada + aviso de saída de faixa).
* **Proteção contra falsos positivos isolados do G04 (`min_frames_confirmacao: 3`):** como o classificador do G04 corre frame a frame, um objeto visto **apenas pelo LiDAR** só entra na grelha e nos avisos depois de confirmado em **3 frames consecutivos** (~0,3 s a 10 Hz). Se o objeto também for detetado por uma das câmaras do G05, é **confirmado imediatamente no 1.º frame** (`fonte: "camara+lidar"`), juntando a classe visual da câmara à distância e ao TTC medidos pelo LiDAR.

## 2. Alinhamento de referenciais (sem medições das câmaras ainda)

No URDF do G04 (`models/atlascar2_visual.urdf`), os tópicos `/percecao/*` são publicados em `base_footprint` (no chão, ao centro do ATLASCAR2), com o eixo traseiro (`rear_axle`) em `x = -1,2375 m`.
Como o `base_link` do G05 está definido no chão ao centro do eixo traseiro, a secção `lidar_traseiro` em `src/va_g05/config/montagem_camaras.yaml` aplica por omissão:

```yaml
lidar_traseiro:
  ativo: true
  frame_origem: base_footprint
  offset_x: 1.2375
  offset_y: 0.0
  offset_z: 0.0
  offset_yaw_graus: 0.0
```

Quando medirem a posição exata das câmaras no carro (ou compararem as caixas ciano do LiDAR com as das câmaras na vista de cima num bag gravado em conjunto), basta ajustar `offset_x`, `offset_y` e `offset_yaw_graus` em `montagem_camaras.yaml` (e reconstruir a imagem do G05).

## 3. Instalação leve em Linux (otimizada para ~30 GB livres)

* A imagem do **G05 (`va/g05:latest`) não ganha nenhuma dependência extra** (o leitor de `PointCloud2` usa apenas `numpy`).
* O ficheiro `docker/Dockerfile.g04-leve` + `compose.lidar_traseiro.yaml` partilha a mesma base `ros:jazzy-ros-base` do G05 e **não instala segunda cópia de RViz2, Foxglove nem `v4l2-camera`** (poupa ~1,5 GB), montando o código do G04 em modo só leitura a partir do clone local.

```bash
# 1. Clonar o repositório do G04 ao lado deste (ou ajustar G04_DIR no .env)
git clone --depth 1 https://github.com/VA-2026-2027/G04_LiDAR_Traseiro.git ../G04_LiDAR_Traseiro

# 2. Construir a imagem do G05 (se ainda não construiu)
docker compose build

# 3. Construir a imagem leve do G04 (sem duplicar RViz/Foxglove)
docker compose -f compose.yaml -f compose.lidar_traseiro.yaml --profile lidar_traseiro build
# Nota: se só for testar com bags (sem o driver Velodyne ao vivo), pode poupar ainda mais espaço:
# G04_COM_VELODYNE=0 docker compose -f compose.yaml -f compose.lidar_traseiro.yaml --profile lidar_traseiro build

# 4. Limpar cache intermédia de build (útil em discos de 50 GB)
docker builder prune -f
docker system df
```

> **Dica de disco:** mantenha `DADOS=/media/<utilizador>/<disco_externo>/g05` no `.env` para que todas as gravações MCAP fiquem no disco externo, deixando o disco interno do Linux só para o sistema e as duas imagens Docker.

## 4. Como correr

### A) No carro, com o G04 a correr noutro PC ou no seu próprio Docker
Não é preciso qualquer opção extra — basta o mesmo `ROS_DOMAIN_ID=42` e relógio sincronizado (NTP):

```bash
bash scripts/online.sh 5 8 --rviz
```

### B) Tudo no mesmo PC Linux (G05 + G04 via overlay leve)

```bash
# Ao vivo com câmaras + perceção do G04 + driver Velodyne VLP-16:
bash scripts/online.sh 5 8 --lidar-traseiro --lidar-driver --rviz

# Com câmaras + perceção do G04 (quando /velodyne_points já vem da rede ou de outro terminal):
bash scripts/online.sh 5 8 --lidar-traseiro --rviz

# Reprodução de um bag gravado com câmaras + LiDAR (no G05):
bash scripts/online.sh --bag /media/<utilizador>/<disco>/g05/<sessao>/<bag>.mcap --rviz
```

### C) Offline (Windows ou Linux, no `venv`)
Se o bag MCAP contiver os tópicos `/percecao/*`, o processamento offline lê-os e funde-os automaticamente, desenhando as caixas do LiDAR a **ciano** na vista de cima:

```bash
python offline/processar_bag.py data/<sessao>/<bag>.mcap
```
