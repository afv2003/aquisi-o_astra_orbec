# Aquisição e Processamento de Imagem em ROS 2 (Jazzy)

**G5 · Projeto 3 · Câmaras laterais.** Duas Orbbec Astra no tejadilho do ATLASCAR2, viradas para trás, detetam objetos, linhas e área circulável. A perceção produz uma grelha local e três avisos: mudança de faixa, saída de faixa e colisão.

> **Ramo `integracao-lidar-traseiro` (parte 2 — fusão G05 + G01 + G07).** Baseado na `Main-2` (aula 11 + `va_manobras`), integra o **LiDAR 3D frontal do G01** ([G01_LiDAR_3D_Frontal](https://github.com/VA-2026-2027/G01_LiDAR_3D_Frontal)) e o **GNSS/ESKF 3D, Odometria, CAN e Rota do G07** ([G7-GNSS-e-Odometry](https://github.com/VA-2026-2027/G7-GNSS-e-Odometry), branch `prod`) com as câmaras laterais do **G05**. Permite decidir **ultrapassagens** (`/g05/aviso_ultrapassagem`), preencher a metade frontal da grelha (`/g05/grelha_local`, `x` até +20 m para o A\*), adaptar avisos à velocidade/direção real e gravar os 3 sensores sincronizados num único portátil Linux (com imagens leves partilhadas e dados em disco externo). Sem G01/G07 ativos, tudo funciona como na parte 1. Ver secção [3.15](#315-integração-multi-sensor-parte-2-g05--g01-lidar-frontal--g07-gnsseskfcanrota).

[Como correr](#como-correr) · [Resultados](#resultados) · [Demonstração](#demonstração) · [Guia completo](#índice)

| Sensor | Posição no carro | Driver ROS 2 | Saídas | Equipa |
|---|---|---|---|---|
| 2 × Orbbec Astra (RGB, 640×480, 30 Hz): **5** esquerda, **8** direita | tejadilho, ~10 cm atrás dos retrovisores (x 1,55 m, y ±0,60 m, z 1,75 m no `base_link`), viradas para trás, ~20° para fora e ~16° para baixo (medidos no vídeo, 5.4.8; `src/va_g05/config/montagem_camaras.yaml`) | `usb_cam` (+ `compressed_image_transport`) | `/camara<N>/image_raw`, `/camara<N>/image_raw/compressed` → `/g05/grelha_local` e os três avisos | G5<br>Alexandre Vieira, 108427<br>Rodrigo Malheiro, 115320 |

## Visão rápida

### Arquitetura

| Nó (serviço do `compose.yaml`) | Ficheiro | Subscreve | Publica |
|---|---|---|---|
| `usb_cam` × 2 (`driver_camara5`, `driver_camara8`, perfil `sensor`) | driver do ROS | — | `/camara<N>/image_raw`, `/camara<N>/image_raw/compressed` |
| `reprodutor` (perfil `reproduzir`, em vez dos drivers) | `src/va_g05/va_g05/reprodutor.py` | `/processamento/estado_camaras`, `/processamento/comando` | `/camara<N>/image_raw` (as imagens de um bag), `/processamento/reproducao` |
| `percecao` (perfis `sensor`, `reproduzir`) | `src/va_g05/va_g05/processar_tempo_real.py` (+ `decisao.py`, `grelha_local.py`, `aviso_*.py`, `objetos.py`, `linhas.py`, `estrada.py`, `estrada_local.py`, `lidar_frontal.py`, `estado_veiculo.py`, `outros_sensores.py`) | `/camara<N>/image_raw` (e `/compressed`, para gravar), `/processamento/comando`, saídas do planeador; parte 2, se existirem: `/estrada/centro`, `/g01/*` (LiDAR frontal G01), `/localizacao/eskf3d*`, `/novatel/oem7/*`, `/can/steering_angle`, `/g07/*` (GNSS/ESKF/CAN/Rota G07), `/fix`, `/odom`, `/tf` | `/g05/grelha_local`, `/g05/aviso_faixa`, `/g05/aviso_saida_faixa`, `/g05/aviso_colisao`, `/g05/aviso_ultrapassagem`, `/g05/objetivo` (se houver `/g07/objetivo`), `/tf_static`, `/camara<N>/processamento/dados_deteccoes`, `/processamento/painel`, `/processamento/estado_camaras`; grava os trechos em `data/` |
| `planeador` (comum; perfis `sensor`, `reproduzir`, `planeamento`) | `src/va_planeamento/va_planeamento/local_astar.py` | `/g05/grelha_local` | `/g05/caminho_local`, `/g05/estado`, `/g05/zona_proibida` |
| `visualizador` (perfil `visualizador`) | `src/va_g05/va_g05/visualizador.py` | as imagens, as deteções, a grelha, os avisos, o painel, o planeador | a janela; `/processamento/comando` (teclas); `/camara<N>/processamento/imagem_anotada` |
| `gravador`, `foxglove`, `rviz` (perfis `gravar`, `foxglove`, `rviz`) | `ros2 bag record`, `foxglove_bridge`, `rviz2` | os resultados | `data/g05_resultados_<data_hora>/`, `ws://localhost:8765`, a janela do RViz |
| `percecao_simulada` (aula 11, perfil `manobra`) | `src/va_g05/va_g05/grelha_scan.py` (o `scan_to_grid` do modelo) | `/scan` (do simulador), `/tf_static` | `/g05/grelha_local` (no simulador não há imagens das câmaras) |
| `simulador_estrada` (aula 11, perfil `manobra`) | `sim_estrada` (`src/va_manobras`, comum) | `/cmd_vel` | `/scan`, `/odom`, `/tf`, `/sim/veiculos`, `/sim/distancia_real` |
| `estrada` (aula 11, perfil `manobra`) | `estrada_rota` (comum) | `/tf` (odom → base_link) | `/estrada/centro` (`nav_msgs/Path` no `base_link`), `/estrada/rota` |
| `faixa` (aula 11, perfil `manobra`) | `faixa_livre` (comum) | `/g05/grelha_local`, `/estrada/centro` | `/g05/distancia_livre`, `/g05/obstaculo`, `/g05/faixa` |
| `objetivo` (aula 11, perfil `planeamento`) | `objetivo_estrada` (comum) | `/estrada/centro`, `/g05/distancia_livre` | `/g05/objetivo` (objetivo do A\* ao longo da estrada) |
| `manobra` (aula 11, perfil `manobra`) | `seguir` (exemplo comum) | `/g05/distancia_livre`, `/estrada/centro`, `/odom` | `/cmd_vel`, `/g05/estado_manobra` |

```
câmaras 5 e 8 ─▶ usb_cam ─▶ /camara<N>/image_raw ─▶ percecao ─▶ /g05/grelha_local ─▶ planeador A* ─▶ /g05/caminho_local, /g05/estado
 (ou um bag ─▶ reprodutor)                          │  (deteções,   ─▶ /g05/aviso_faixa, /g05/aviso_saida_faixa, /g05/aviso_colisao
                                                    │   avisos, TF) ─▶ /tf_static (base_link → camara<N>_link → camara<N>)
                                                    └─▶ data/g05_camaras_<data_hora>/ (vídeo em JPEG + deteções, só nos trechos)
                                    visualizador, RViz, Foxglove ◀── todos os tópicos
```

### Tópicos

| Tópico | Tipo | `frame_id` | Frequência | QoS (publicador) |
|---|---|---|---|---|
| `/camara5/image_raw`, `/camara8/image_raw` | `sensor_msgs/Image` (cor, 640×480) | `camara5`, `camara8` | 30 Hz | reliable, volatile, keep last 10 (`usb_cam`); a perceção subscreve em *sensor data* (best effort) |
| `/camara<N>/image_raw/compressed` | `sensor_msgs/CompressedImage` (JPEG, qualidade 95) | `camara<N>` | 30 Hz | reliable, keep last 10 |
| `/camara<N>/processamento/dados_deteccoes` | `std_msgs/String` (JSON, com `stamp_ns` da imagem) | — (coordenadas na imagem da câmara) | uma por imagem processada (na reprodução medida, ~1,7–1,8 Hz por câmara em CPU e ~11,7–12,7 Hz em GPU, com duas câmaras; Resultados) | reliable, keep last 10 |
| `/g05/grelha_local` | `nav_msgs/OccupancyGrid` (0,2 m; x −30 a 20 m, y −10 a 10 m) | `base_link` | uma por imagem processada | reliable, keep last 10 |
| `/g05/aviso_faixa`, `/g05/aviso_saida_faixa`, `/g05/aviso_colisao`, `/g05/aviso_ultrapassagem` | `std_msgs/String` (JSON, com `stamp_ns`) | — (posições no `base_link`) | uma por imagem processada | reliable, keep last 10 |
| `/tf_static` | `tf2_msgs/TFMessage` | `base_link` → `camara<N>_link` → `camara<N>` | uma vez, no arranque | transient local |
| `/g05/caminho_local`, `/g05/estado`, `/g05/zona_proibida` | `nav_msgs/Path`, `std_msgs/String`, `nav_msgs/OccupancyGrid` | `base_link` | 5 Hz (planeador comum) | reliable, keep last 10 |
| `/processamento/estado_camaras` | `std_msgs/String` (JSON) | — | a cada mudança (tecla **D**) | transient local, keep last 1 |
| `/processamento/painel`, `/processamento/comando` | `std_msgs/String` | — | por imagem processada / a pedido | reliable, keep last 10 |
| **Parte 2 (de outros grupos; gravados nos trechos, se existirem, 3.15):** `/estrada/centro`, `/fix`, `/odom`, `/tf`, `/g01/*` (LiDAR frontal), `/localizacao/eskf3d*`, `/novatel/oem7/*`, `/can/steering_angle`, `/g07/*` (G07) | `Path`, `NavSatFix`, `Odometry`, `TFMessage`, `PointCloud2`, `MarkerArray`, `AckermannDriveStamped`, `PoseStamped`, `String` | `base_link` (estrada, G01 e G07), os do publicador | os do publicador | a perceção subscreve em best effort, keep last 100 |

O bag reproduz-se com o perfil `reproduzir` (`bash scripts/online.sh --bag <bag.mcap>`, 3.11): os mesmos nós correm sem alterações, sem câmaras.

### Grelha local

| | |
|---|---|
| **Subscreve** | `/camara5/image_raw` e `/camara8/image_raw`, com a calibração (`src/va_g05/config/camera_astra_<N>.yaml`) e a posição das câmaras no carro (`montagem_camaras.yaml`, também em `/tf_static`); na parte 2, também `/g01/estrada`, `/g01/obstaculos` e `/g01/caixas_obstaculos` (LiDAR 3D frontal G01, mesmo `base_link`) |
| **Ocupado (100)** | o chão visto pelas câmaras que **não** é área circulável (YOLOP: passeio, berma, obstáculos), a "pegada" de cada veículo ou peão do YOLO e os obstáculos/caixas confirmadas à frente do G01 (`x` até +20 m) |
| **Livre (0)** | o chão visto que o YOLOP marca como área circulável, a estrada frontal do G01 (`/g01/estrada`) e o contorno do próprio carro |
| **Desconhecido (−1)** | fora do campo de visão de ambos os sensores, acima do horizonte, atrás de um veículo, e camadas sem dados recentes (`validade_s`) |
| **Nó** | `percecao` (`processar_tempo_real.py`, com `decisao.py`, `grelha_local.py`, `lidar_frontal.py` e `estado_veiculo.py`; o mesmo código no offline) |
| **Publica também** | `/g05/aviso_faixa`, `/g05/aviso_saida_faixa`, `/g05/aviso_colisao`, `/g05/aviso_ultrapassagem`, `/g05/objetivo` (se houver `/g07/objetivo`), `/tf_static`, deteções de cada câmara e painel; `header.stamp` da grelha = instante da imagem |

### Como correr

```bash
# Construção (uma vez; ver 3.15.2 para montar também as imagens leves do G01 e G07)
docker compose build                                    # imagem do G05 (ONNX_PKG no .env para GPU, 3.3)

# Só G05 (parte 1, ou quando G01/G07 correm noutros PCs na mesma rede ROS_DOMAIN_ID=42)
bash scripts/online.sh 5 8                              # ao vivo: câmaras + perceção + planeador + janela (3.6)

# Os 3 grupos juntos no mesmo portátil Linux (G05 + G01 LiDAR frontal + G07 GNSS/ESKF/CAN; ver 3.15.3)
bash scripts/online.sh 5 8 --lidar-frontal --lidar-driver --gnss-odom                                      # tempo real + janela
bash scripts/online.sh 5 8 -i --sem-processamento --registar-tudo --lidar-frontal --lidar-driver --gnss-odom  # só gravação leve

# Reprodução, offline, testes e simulação
bash scripts/online.sh --bag data/<sessão>/<bag>.mcap                      # reprodução de um bag, sem sensores (3.11)
python offline/processar_bag.py data/<sessão>/<bag>.mcap                   # offline, no venv (lê também G01 e G07; secção 4)
docker compose run --rm --no-deps planeador python3 -m pytest -q /ws/src   # testes (1.7; o mesmo do CI)
docker compose --profile manobra --profile foxglove up                     # aula 11: estrada + faixa + manobra simuladas (3.16)
```

### Dados

| Bag | Conteúdo | Onde |
|---|---|---|
| `g05_camaras_<data_hora>[_<percurso>]/g05_camaras_<data_hora>_0.mcap` | vídeo das duas câmaras (JPEG), deteções, grelha, avisos, planeador, `/tf_static`, só nos trechos; `resumo_online.json` | `data/` no PC do carro (ou o disco externo, `DADOS` no `.env`); para o offline, copiado com verificação (4.2) |
| `g05_resultados_<data_hora>/` | só os resultados (`ros2 bag record`: grelha, avisos, caminho, TF, deteções), com `--gravar` | `data/` |

Os bags não vão para o GitHub (`data/` está no `.gitignore`). Na parte 2, o bag leva também o GNSS, a odometria, o TF do carro e a estrada de outros grupos, se existirem na rede (3.15).

## Resultados

Sessão real de 27/11 (19 min 45 s de sessão, **11 min 54 s de vídeo** em 16 trechos). A avaliação usa o trecho 3 como autoestrada e os restantes como estrada. A aquisição foi feita em modo de só gravação. Os resultados de perceção foram obtidos depois, em reprodução no Docker e em offline. O relógio de aquisição tinha um desvio reportado de +1,21 s face ao NTP. Os tempos relativos usam os carimbos do próprio bag.

**Deteção e avisos face a uma referência marcada à mão** (`offline/metricas_referencia.py`, 4.11): 200 imagens escolhidas ao acaso, 50 por câmara em autoestrada e 50 por câmara em estrada, marcadas por inspeção visual (objetos, linhas, área circulável e o estado dos quatro avisos do lado da câmara); avisos com 2 s de vídeo antes de cada imagem.

| | Autoestrada | Estrada | **Geral (200 imagens)** |
|---|---|---|---|
| Objetos (YOLOv8n): precisão / recall | 69,9 / 88,9 % | 80,3 / 96,8 % | **77,4 / 94,7 %** (classe certa: 99,6 %) |
| Linhas (CLRNet): precisão / recall | 90,6 / 19,7 % | 40,9 / 11,7 % | **70,4 / 17,0 %** |
| Área circulável (YOLOP): IoU (precisão / recall) | 57,7 % (92 / 61 %) | 46,8 % (82 / 52 %) | **53,1 %** (88 / 57 %) |
| Mudança de faixa: acerto; OCUPADA precisão / recall | 51,0 %; 50 / 80 % | 76,8 %; 45 / 100 % | **62,6 %; 46 / 93 %** |
| Tipo de linha: "pode mudar" em linha contínua | 0 em 52 | 1 em 29 | **1 em 81** (tracejadas reconhecidas: 3,8 %) |
| Saída de faixa: acerto (alarmes falsos) | 41,0 % (0) | 44,9 % (0) | **42,9 % (0)** |
| Colisão: acerto; alerta precisão / recall | 95,9 %; — / 0 % (4 marcados) | 92,5 %; 100 / 50 % | **94,2 %; 100 / 36 %** |

* Os veículos são quase todos encontrados; os falsos positivos repetem-se: caixas duplicadas em carros estacionados, o suporte do lidar e sinais como "stop sign".
* As linhas são o ponto fraco (5.1.5, 5.4.8): quase só a mais próxima, muito precisa na autoestrada; na estrada, os lancis contam como erro (regra do CULane).
* Os avisos falham sobretudo por falta de linhas e pela área circulável: berma larga dada como faixa LIVRE na autoestrada, carros estacionados como OCUPADA em estrada. Na amostra, não houve alarmes falsos de saída de faixa e cinco dos catorze alertas de colisão marcados foram detetados, sem falsos positivos de colisão.
* Limites da medida: uma sessão, de dia e com tempo seco; marcação a olho.

![Referência e processamento](docs/img/referencia_exemplo.jpg)
*Original | referência | processamento (câmara 5, trecho 3): o carro e a área circulável são encontrados; o CLRNet não vê as linhas nesta imagem.*

**Linhas: CLRNet vs UFLDv2** (ramo `Extra-Line-Comparison`, as mesmas 200 imagens e o mesmo critério): o CLRNet fica.

| Modelo (ResNet34, CULane) | Precisão | Recall | F1 | Tempo por imagem (GPU) |
|---|---|---|---|---|
| **CLRNet** | **70,4 %** | **17,0 %** | **27,3 %** | **24 ms** |
| UFLDv2 | 1,2 % | 0,4 % | 0,7 % | 46 ms |

O UFLDv2 procura as linhas em posições fixas, pensadas para uma câmara virada para a frente: nas câmaras laterais dá linhas em zigue-zague (1 certa em 80).

![CLRNet vs UFLDv2](docs/img/linhas_clrnet_ufldv2.jpg)
*Original | CLRNet | UFLDv2 | referência (verde: certa; vermelho: errada).*

**Calibração** (2.1): erro RMS de 0,48 px (câmara 5, 38 fotos) e 0,46 px (câmara 8, 44 fotos). A lente distorce pouco: até ~10 px (câmara 5) e ~15 px (câmara 8) na zona coberta pelo xadrez, em 640×480. Na câmara 8 a distorção é assimétrica (coeficientes tangenciais estáveis numa reamostragem das fotos): é da lente, não da calibração.

![Deslocamento da correção da distorção](docs/img/calibracao_deslocamento.png)

**Frequência em offline nos dois PCs.** Medições de 02/12 com os portáteis ligados à corrente e as duas câmaras do mesmo bag. Os ensaios GPU cobrem 900–940 s (~31,4 s de vídeo nos trechos 13 e 14), e os de CPU, 900–910 s. Os registos confirmam CUDA nos três modelos nas corridas GPU.

O PC do Alexandre reportou 16 CPUs lógicas, 14 GiB de RAM e 6141 MiB de VRAM com o controlador NVIDIA 595.99.02. O PC do Rodrigo usou o controlador NVIDIA 581.29.

| Offline | Rodrigo · Windows, Ryzen 9 6900HX, RTX 3050 Ti Laptop (4 GB) | Alexandre · Ubuntu, Ryzen 7 7840HS, RTX 4050 Laptop (6 GB) |
|---|---|---|
| GPU, com janela | 106,0 ms · 6,33 img/s | 38,8 ms · 16,50 img/s |
| GPU, sem janela | 105,5 ms · **9,21 img/s** | 38,0 ms · **25,75 img/s** |
| CPU, com janela | 541,3 ms · 1,64 img/s | 243,7 ms · 3,68 img/s |
| CPU, sem janela | 485,1 ms · **2,04 img/s** | 250,1 ms · **3,98 img/s** |

O tempo médio por imagem exclui o desenho. A frequência efetiva soma as duas câmaras e inclui a janela, quando ativa. Sem janela, o PC do Alexandre processou **2,80×** mais imagens/s em GPU e **1,95×** em CPU. As medições comparam os dois PCs e os respetivos ambientes de software. No Rodrigo, em 599 imagens comuns às corridas sem janela, CPU e GPU devolveram o mesmo número de linhas em 599 e o mesmo número de objetos em 593. A diferença máxima na área circulável foi de 0,049 pontos percentuais.

![Tempo por imagem e frequência offline nos dois PCs](docs/img/frequencia_offline.png)

**Reprodução online no Docker (Alexandre, ramo `Main-2`, commit `65fae16`).** O mesmo bag, duas câmaras, trecho 900–940 s a 1×. As latências são da chegada da imagem à perceção até à publicação das deteções.

| Corrida | Objetos / linhas / estrada / decisão (ms) | Total (ms) | img/s (5 / 8) | % das recebidas processadas (5 / 8) | Latência mediana / p95 (ms), câmaras 5 e 8 |
|---|---|---:|---|---|---|
| A1 GPU, com janela | 7,3 / 10,0 / 18,8 / 1,9 | 39,9 | 12,35 / 12,29 | 42,4 / 41,6 | 56,9 / 74,5 · 56,3 / 75,5 |
| A2 GPU, sem janela | 7,4 / 10,0 / 18,0 / 1,9 | 39,0 | **12,67 / 12,61** | 44,7 / 43,8 | 57,6 / 75,7 · 55,7 / 75,0 |
| A3 CPU, com janela | 41,1 / 117,1 / 125,9 / 2,9 | 289,8 | 1,72 / 1,73 | 9,2 / 8,9 | 337,8 / 392,2 · 337,8 / 428,3 |
| A4 CPU, sem janela | 41,5 / 105,1 / 125,6 / 2,9 | 277,7 | 1,80 / 1,80 | 8,9 / 8,6 | 314,3 / 379,3 · 315,3 / 387,3 |
| A5 GPU, sem janela e sem gravar | 7,1 / 9,9 / 17,9 / 1,7 | 38,2 | 11,67 / 11,80 | 59,2 / 54,6 | 59,2 / 94,5 · 57,7 / 92,8 |

Em A5 chegaram menos imagens ao nó (19,73 / 21,61 img/s, contra 28,40 / 28,82 em A2). A maior fração das recebidas coexistiu com uma frequência de deteção inferior.

**Online vs offline no mesmo PC** (`tools/comparar_modos.py`, pares A1/B1 a A4/B4). O offline analisou o vídeo ao seu ritmo. Na janela comum, o online processou **41,1–42,6 %** das imagens do vídeo em GPU (900–940 s) e **5,3–6,0 %** em CPU (900–910 s). Nas imagens comuns em GPU, o número de linhas coincidiu em 100 % e o de objetos em pelo menos 99,2 %. Em A2/B2, os estados coincidiram em 99,6–99,9 % na mudança de faixa, 90,1–91,6 % na saída de faixa e 95,5 % na colisão. Nesse par observaram-se 18 inícios de alerta de colisão em offline e 11 em online. Os episódios podem fundir-se ou fragmentar-se entre modos. Nas subamostras CPU, a concordância dos estados de colisão foi de 81,8–85,7 %.

### Demonstração

O intervalo 900–940 s abrange parte dos trechos 13 e 14 da sessão de 27/11, em estrada com ultrapassagens. No registo offline correspondem aos trechos 1 e 2. Para reproduzir o intervalo no Docker, consulte [3.11](#311-reproduzir-um-bag-no-docker-sem-câmaras). Para ver a grelha e o caminho A\* no Lichtblick, consulte [3.13.1](#3131-grelha-e-caminho-no-lichtblick). Para abrir o Resumo e o Percurso, consulte [4.10](#410-janela-de-resultados-gui_resultadospy).

![Avisos ao longo do tempo](docs/img/avisos_900_940_offline.png)

| Aviso | % das imagens em cada estado (900–940 s) |
|---|---|
| Mudança de faixa (esq. / dir.) | OCUPADA 88 %, LIVRE 12 % / SEM FAIXA 60 %, LIVRE 28 %, OCUPADA 12 % |
| Saída de faixa (esq. / dir.) | OK 69 %, SEM LINHA 31 % / OK 69 %, SEM LINHA 27 %, PERTO 3 % |
| Colisão | LIVRE 47 %, PERIGO 30 %, AVISO 23 % |

### Parte 2: plano

*(Exercícios 4 a 6 da aula 11; por preencher pela equipa. Figura da manobra: `python tools/figura_manobra.py data/<bag> --grupo g05`, 3.16.)*

**Contributo do grupo para a estrada** (Exercício 4):

| | G5 |
|---|---|
| Produzimos a estrada? Como, e a partir de que tópico? | |
| Frame, frequência e alcance da estrada que publicamos | |
| Consumimos a estrada? Em que nó, para quê? | a `percecao` (`/estrada/centro`): os três avisos em coordenadas de Frenet (5.4.3 a 5.4.5) |
| O que fazem os nós do grupo quando a estrada falha | voltam ao modo da parte 1 (linhas detetadas ou centro), sem a estrada (`idade_max_estrada_s`, 1 s) |

**Afinar e avaliar a manobra** (Exercício 5, `tools/figura_manobra.py`):

| Parâmetro | Valores | Distância mín. (m) | Intervalo de tempo (s) | Desvio lateral máx. (m) | Observação |
|---|---|---|---|---|---|
| `tempo_seguranca` | 1,0 / 1,8 / 2,5 | | | | |
| `ganho_distancia` | 0,1 / 0,3 / 0,8 | | | | |
| `lookahead_ganho` | 0,3 / 0,8 / 1,5 | | | | |
| cenário `parado` | por omissão | | | | |

**Plano da parte 2** (Exercício 6):

| | Manobra 1 | Manobra 2 |
|---|---|---|
| Manobra (seguir, manter distância ao de trás, ultrapassar, estacionar, ...) | | |
| Deteções do grupo usadas (tópico, tipo) | | |
| Deteções de outros grupos (grupo, tópico) | | |
| Fonte da estrada | | |
| Critério de sucesso (métrica e valor) | | |
| Como testar: simulador → bag → Gazebo | | |

### Limitações

Chão plano, modelos treinados com câmaras viradas para a frente, posições aproximadas (a câmara não mede distâncias nem velocidades), tempo até contacto lento em CPU e o planeador A\* sem informação à frente do carro (5.4.3, 5.4.9). Como cada aviso fica melhor com os outros sensores do carro: 5.4.10.

## Índice

| Secção | Conteúdo | Onde corre |
|---|---|---|
| [1](#1-visão-geral) | Visão geral: os dois modos, ficheiros, pré-requisitos, preparação do PC Linux, testes (CI), branches | — |
| [2](#2-preparação-calibração-das-câmaras) | Calibração das câmaras | Windows ou Linux, com Python |
| [3](#3-modo-online-aquisição-e-processamento-no-veículo-docker) | **Modo online**: câmaras → processamento ao vivo → gravação dos trechos → resumo; reprodução de um bag; hora certa (NTP); parte 2: outros sensores e simulador da aula 11 | Linux com Docker (CPU ou GPU NVIDIA) |
| [4](#4-modo-offline-processar-os-bags-gravados-em-qualquer-sistema) | **Modo offline**: processar → registar → reproduzir → janela de resultados; métricas contra uma referência marcada à mão | Windows, Linux ou macOS, com `venv` |
| [5](#5-modelos-de-deteção-comuns-aos-dois-modos) | Modelos (CLRNet, YOLO, YOLOP) e decisão local: montagem das câmaras, grelha, avisos, planeador, outros sensores | dentro do processamento |
| [6](#6-referência-rápida-comandos-opções-teclas-e-pastas) | Referência rápida: comandos, opções, teclas e pastas | — |

---

## 1. Visão geral

### 1.1 Dois modos, ligados pelo bag gravado no veículo

```mermaid
flowchart LR
    CAM["Câmaras Astra 5 e 8"]

    subgraph ON["Modo online: Docker, Linux (secção 3)"]
        DRV["drivers das câmaras<br/>(ou reprodutor de um bag)"]
        PROC["percecao<br/>(deteção, grelha, avisos)"]
        PLAN["planeador A*"]
        VIS["visualizador (janela)<br/>e RViz"]
        BAG[("data/g05_camaras_*/<br/>vídeo em JPEG + deteções,<br/>só nos trechos (.mcap)")]
        RO["resumo (resumo_online.py)"]
        DRV --> PROC
        PROC --> PLAN
        PROC --> VIS
        PROC --> BAG
        PROC --> RO
    end

    subgraph OFF["Modo offline: venv, qualquer sistema (secção 4)"]
        PB["offline/processar_bag.py"]
        REG[("data/offline/…<br/>registo das deteções")]
        RR["reproduzir_registo.py<br/>juntar_registos.py"]
        GUI["gui_resultados.py<br/>Resumo + Percurso"]
        PB --> REG
        REG --> RR
        REG --> GUI
    end

    CAM --> DRV
    BAG -->|"cópia verificada (4.2)"| PB
    BAG -.->|"reprodução sem câmaras<br/>(scripts/online.sh --bag, 3.11)"| DRV
```

A **aquisição** faz-se uma vez, no online: nos **trechos** (tecla **R**) grava-se num `.mcap` o vídeo original em JPEG, as deteções, a grelha, os avisos, o planeador e o TF (3.9), com os instantes do relógio do PC (3.12). O mesmo bag serve depois o **offline** (todas as imagens, os mesmos trechos, 4.6) e a **reprodução no online** (3.11), onde o nó de perceção corre sem alterações com os dados do bag real, como pede o enunciado.

| | Offline (secção 4) | Online (secção 3) |
|---|---|---|
| **Entrada** | um bag gravado | as câmaras ou um bag (reprodução) |
| **Imagens processadas** | **todas**, ao ritmo do PC | as que houver tempo de processar, como num sistema real (3.7) |
| **O que grava** | o registo das deteções nos trechos (`data/offline/`) | o vídeo em JPEG e as deteções, **só nos trechos** (`data/`) |
| **Interação** | pausa, ligar/desligar modelos e correção; limiares, classes e trechos por opção | **R** trecho, **D** câmara da direita, **Espaço** pausa (reprodução), **Q** termina |
| **Resultados** | vídeos `.mp4`, janela com Resumo e **Percurso no mapa** | tópicos ROS e um resumo no fim, por trecho |
| **Onde corre** | Windows, Linux ou macOS (`venv`) | Linux com Docker (CPU ou GPU NVIDIA) |

**Igual nos dois modos:** a correção da distorção (secção 2), os três modelos com as mesmas classes e limiares (secção 5), a grelha e os avisos (5.4), o JSON das deteções (3.9, 4.7), o desenho do ecrã (`painel.py`, `visual.py`) e o resumo (`registo.py`, `gui_comum.py`).

### 1.2 Quando usar cada modo
* **No veículo corre sempre o online:** ao vivo (`bash scripts/online.sh 5 8`), gravando os trechos (**R**) ou tudo (`--registar-tudo`); num PC fraco, só gravação (`--sem-processamento`); em reprodução (`--bag`) para rever uma viagem, testar alterações com dados reais ou deixar outros grupos correr o nó sem câmaras.
* **O offline serve para:** processar **todas** as imagens; afinar a deteção (4.4) e a montagem das câmaras (5.4.8); analisar, reproduzir e exportar trechos (4.6 a 4.9); ver o percurso no mapa (4.10.2); medir o desempenho (4.11).

### 1.3 Relevância do online para a parte 2
O online é o que os outros grupos vão usar:
* **segue a arquitetura pedida:** tudo no Docker (ROS 2 Jazzy), com a estrutura do modelo dos docentes (workspace `src/` com `colcon`, `compose.yaml` com perfis, `.env`, CI), tipos standard (`sensor_msgs/Image` e `CompressedImage`, `nav_msgs/OccupancyGrid`, `tf2_msgs/TFMessage`) e gravação em MCAP;
* **separa processamento e visualização:** a perceção só processa e publica; o visualizador e o RViz só mostram (3.2);
* **corre com ou sem câmaras** sem mudar o nó (3.11): os bags reais agora, o simulador mais tarde;
* **mostra os limites do tempo real** (deteções por segundo, peso de cada modelo, CPU vs GPU);
* **grava tudo no mesmo bag e com o mesmo relógio**, só nos trechos; outros sensores (por exemplo, o GPS) entram como mais um tópico.

### 1.4 Ficheiros do repositório

O workspace segue o modelo `va-projeto-g00` e é construído com `colcon`. O offline e as ferramentas usam a biblioteca comum do G5 em Python.

| Caminho | Conteúdo |
|---|---|
| `Dockerfile`, `compose*.yaml`, `docker/`, `.env` | Imagem do G05, overlays leves do G01 (`compose.lidar_frontal.yaml`, `docker/Dockerfile.g01-leve`) e G07 (`compose.gnss_odom.yaml`, `docker/Dockerfile.g07-leve`), serviços e configuração (3.2–3.3, 3.15) |
| `src/va_g05/` | Nós ROS 2, biblioteca comum (incluindo `lidar_frontal.py`, `estado_veiculo.py`, `aviso_ultrapassagem.py`), modelos, calibração, montagem, layout RViz e testes |
| `src/va_planeamento/` | Planeador A* comum (5.4.6) |
| `src/va_manobras/` | Pacote comum do simulador e das manobras (3.16) |
| `scripts/` | Arranque do online, controlo de trechos e câmara direita |
| `offline/` | Processamento e revisão dos bags, exportação, GUI, referência manual e métricas |
| `tools/figura_manobra.py` e `tools/rota_de_bag.py` | Métricas da manobra e exportação de rota (3.16) |
| `tools/` | Calibração, geração de figuras e vídeos, comparação de modos e exportação do CLRNet |
| `docs/` e `data/` | Figuras e layout partilhados em `docs/`. Os bags, ensaios e anotações ficam locais (6.3) |
| `.github/workflows/ci.yml` | Construção e testes no GitHub Actions (1.7) |

**Caminhos** (`caminhos.py`). Os scripts encontram a configuração e os modelos a partir da sua localização. No Docker, o código fica em `/ws/src/va_g05` e os dados em `/data`. Fora do Docker, ficam em `src/va_g05/` e `data/`.

### 1.5 Pré-requisitos
* **Online:** Linux (Ubuntu 24.04) com Docker e Docker Compose (1.6); GPU opcional: placa NVIDIA e NVIDIA Container Toolkit (3.3).
* **Offline:** Python 3 com `venv`, em Windows, Linux ou macOS; GPU NVIDIA opcional (4.5).
* **Calibração:** Python 3 com `opencv-python` e `numpy`, a câmara por USB e um xadrez impresso.
* **Percurso no mapa (4.10.2):** internet (OpenStreetMap).

### 1.6 Preparar o PC Linux do Docker (uma vez)
1. **Docker e Docker Compose:** [docs.docker.com/engine/install/ubuntu](https://docs.docker.com/engine/install/ubuntu/).
2. **Docker sem `sudo`:** `sudo usermod -aG docker $USER` e voltar a entrar na sessão.
3. **Confirmar:** `docker compose version` e `docker run --rm hello-world`.
4. **Obter o projeto** (as gravações ficam dentro dele):
   ```bash
   git clone https://github.com/afv2003/aquisi-o_astra_orbec
   cd aquisi-o_astra_orbec
   ```
   Para atualizar: `git pull` e `docker compose build`. Os modelos vêm com o repositório.
5. **Imagem:** `docker compose build` (3.6). Para CUDA, consulte 3.3. Verifique o desvio NTP com `python3 src/va_g05/va_g05/relogio.py` (3.12).

**Disco externo:** conte com **0,3 a 0,6 GB por minuto de trecho**. Indique a pasta no `.env` (`DADOS=/media/<utilizador>/<disco>/g05`, montada em `/data`), não um *symlink* em `data/`. Use um disco USB 3 (ext4, ou exFAT se também for lido no Windows), numa porta do lado oposto às câmaras.

### 1.7 Testes automáticos (CI)
A cada `git push`, o GitHub Actions (`.github/workflows/ci.yml`) constrói a imagem e corre os testes dentro dela; no PC, depois do `docker compose build`:
```bash
docker compose run --rm --no-deps planeador python3 -m pytest -q /ws/src
```
* `src/va_planeamento/test`: o planeador comum;
* `src/va_g05/test/test_avisos.py`: o contrato da grelha (`int8`, só −1 / 0 / 100, as dimensões do `montagem_camaras.yaml`) e os três avisos em **cenas sintéticas** (linhas e veículos postos no chão e projetados nas câmaras com a calibração e a montagem): faixa ao lado ocupada, a aproximar-se ou já ao lado, deriva para a linha, berma, colisão por trás, tipo de linha tracejada / contínua, corte do topo do CLRNet;
* `src/va_g05/test/test_modelos.py`: os três modelos ONNX correm com o `onnxruntime` da imagem;
* `src/va_g05/test/test_gravacao.py`: gravação MCAP, carimbos da sessão de origem, grelha e avisos;
* `src/va_g05/test/test_relogio.py`: a medição da hora (3.12) com servidores NTP falsos;
* `src/va_g05/test/test_estrada.py` (parte 2): os avisos numa curva, com e sem a estrada (Frenet), a saída de faixa pela estrada e o GNSS gravado e lido de um bag;
* `src/va_g05/test/test_lidar_frontal.py` (parte 2): leitura de `PointCloud2` e `MarkerArray` do G01, seguimento/TTC frontal medido com filtro `min_frames_confirmacao`, fusão na grelha local (`x` até +20 m), colisão frontal, decisão de ultrapassagem (`aviso_ultrapassagem.py` combinando G01 + câmaras G05) e gravação MCAP;
* `src/va_g05/test/test_gnss_odom.py` (parte 2): estado cinemático do G07 (`estado_veiculo.py`: velocidade ESKF 3D, direção CAN, prioridade sobre GNSS bruto), adaptação dos avisos à velocidade e direção (regra dos 2 s, supressão a baixa velocidade, manobra intencional, obstáculo parado vs. em movimento), mapa `ler_gnss` com prioridade ESKF 3D e gravação MCAP de `AckermannDriveStamped` / `PoseStamped`;
* `src/va_manobras/test`: o pacote comum da aula 11.

No `venv`: `pip install pytest` e `python -m pytest -q src/va_g05/test`. Os testes confirmam que uma alteração não estragou a grelha, os avisos ou os modelos; os resultados medem-se com dados reais (4.11, 3.13). O `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` (`Dockerfile`) evita os plugins de testes do ROS, que o `venv` da imagem não vê.

### 1.8 Branches e fluxo de trabalho

| Ramo | Utilização |
|---|---|
| `main` | Versão de referência da parte 1 |
| ramo de tarefa (ex.: `resultados`) | Validação local e CI antes de integrar |
| `Main-2` | Integração da parte 2 e atualizações comuns |
| `Extra-Line-Comparison` | Comparação CLRNet vs UFLDv2 a partir da `main` |

Trabalhe num ramo a partir da `main` e teste localmente. Para receber alterações em bundle, verifique-o com `git bundle verify <ficheiro>` e importe os ramos com `git fetch <ficheiro> <ramo>:<ramo>` antes de os testar. Publique o ramo da tarefa e confirme o CI em **Actions**. Integre então na `main` com `git merge --ff-only <ramo>`. Se o bundle já incluir as atualizações dos ramos derivados, publique-os juntamente com a `main`.

| Alteração | Pasta | Depois |
|---|---|---|
| código comum ou do online; calibração, montagem e parâmetros; modelos | `src/va_g05/va_g05/`, `src/va_g05/config/`, `src/va_g05/modelos/` | `docker compose build` (estão dentro da imagem) |
| arranque do online; offline; ferramentas; testes | `scripts/`, `offline/`, `tools/`, `src/va_g05/test/` | — (os testes correm no CI) |
| dependências Python | `requirements.txt` (sistema: `Dockerfile`) | `docker compose build` e `pip install` no `venv` |
| bags, registos, referência marcada à mão | `data/`, `docs/referencia/` | fora do git (os números vão para Resultados) |

---

## 2. Preparação: calibração das câmaras

A calibração mede a distorção da lente **uma vez por câmara**; nos dois modos, cada imagem é corrigida antes das deteções, com os mesmos ficheiros e o mesmo código.

### 2.1 Gerar a calibração (uma vez por câmara)
Num PC com a câmara por USB e um xadrez impresso (Windows ou Linux, sem ROS):
```bash
pip install opencv-python numpy
python tools/calibrar_astra.py --listar                                                   # ver o número de cada câmara
python tools/calibrar_astra.py --camara 5 --cam 1 --colunas 9 --linhas 7 --quadrado 25 --auto
```
* `--camara`: a câmara física (**5** ou **8**); `--cam`: o número no PC (`--listar`); `--colunas`/`--linhas`: os **cantos internos** do xadrez (10x8 quadrados → 9x7); `--quadrado`: lado em mm; `--auto`: tira as fotos quando o xadrez para numa posição nova. Outras opções: 6.1.
* Mostre o xadrez em várias posições (centro, cantos, perto, longe, inclinado) até as 4 barras (X, Y, Tam, Incl) ficarem verdes ou haver 40 fotos (o critério do `camera_calibration` do ROS). Como no ROS, estimam-se só k1 e k2 e ignora-se o xadrez a menos de 8 px da borda.
* Depois: **R** (revisão, com o erro de cada foto) → **O** (remove os outliers; **Enter** volta) → **C** (calibra) → **U** (opcional: imagem corrigida; `lin.` = desvio das linhas do xadrez a uma reta) → **Q** (grava e sai). **Esc** sai sem gravar. Teclas: 6.2.
* Resultado em `calibracoes/camara<N>_<data_hora>/`: `camera_astra_<N>.yaml` (K e D no formato `camera_info` do ROS), `calibracao.json` (erro RMS, por foto, fotos rejeitadas) e `imagens/`.

**Como funciona:** `findChessboardCornersSB` + `cornerSubPix`, fotos de posições novas (critério do ROS) e `calibrateCameraExtended` (modelo `plumb_bob`).

### 2.2 Copiar a calibração para o projeto
Copie o ficheiro de cada câmara para `src/va_g05/config/` e faça commit (no PC do veículo, `docker compose build`):
```
src/va_g05/config/camera_astra_5.yaml
src/va_g05/config/camera_astra_8.yaml
```

### 2.3 Como a calibração é usada
* **Offline:** o `camera_astra_<N>.yaml`; sem ele, o `/camera_info` do bag; sem nenhum, não corrige e avisa. `--calib`, `--sem-correcao` e a tecla **C** (4.4).
* **Online:** o mesmo ficheiro; sem ele, avisa e não corrige essa câmara; `--sem-correcao`.
* As deteções são feitas na imagem **corrigida** (campo `corrigida` no JSON); o vídeo gravado é sempre o **original**. Os mapas calculam-se uma vez (`initUndistortRectifyMap`) e aplicam-se a cada imagem (`remap`).

> **Importante:** a calibração só vale para a resolução usada (640x480, a do `usb_cam`). Se mudar a resolução, a focagem ou a lente, repita-a.

---

## 3. Modo online: aquisição e processamento no veículo (Docker)

A **aquisição** (câmaras e gravação) e o **processamento ao vivo**, tudo no Docker, sem nada instalado no PC além dele. O mesmo Docker **reproduz um bag sem câmaras** (3.11).

```
 no veículo (Linux + Docker), durante a viagem
 ────────────────────────────────────────────────────────────────────────────────────────────────────────────────
 3.6 scripts/online.sh 5 8  ─▶ drivers das câmaras ─▶ /camara<N>/image_raw  +  /camara<N>/image_raw/compressed (JPEG)
     (ou --bag <bag.mcap>: o reprodutor publica as imagens do bag, 3.11)  │                           │
                                                                          ▼                           │
                          percecao (processar_tempo_real.py): SÓ PROCESSA E PUBLICA                    │
                            ├─ deteção SEMPRE: correção → 3 modelos → /camara<N>/processamento/dados_deteccoes
                            ├─ grelha local → /g05/grelha_local ─▶ planeador A* → /g05/estado, caminho_local
                            ├─ 3 avisos → /g05/aviso_faixa, aviso_saida_faixa, aviso_colisao;  /tf_static
                            └─ gravação SÓ NOS TRECHOS (R / scripts/trecho.sh / --registar-tudo) ◀────────┘
                               vídeo em JPEG + deteções + grelha + avisos + planeador ────────────────────────┐
                                                                                                              ▼
 3.7 visualizador (visualizador.py): a janela, a partir dos tópicos   3.9 data/g05_camaras_<data_hora>/
     (teclas R, D, Espaço, Q) ;  3.13 RViz (--rviz)                        .mcap (só os trechos) + resumo_online.json
 3.8 fim (Q / Ctrl+C / fim do bag) ─▶ resumo_online.py               3.10 ──▶ o bag vai para o offline (4.4)
```

### 3.1 O que muda em relação ao offline
* **A deteção corre sempre; a gravação só nos trechos** (tecla **R**, `scripts/trecho.sh` ou `--registar-tudo`). Fora deles nada é gravado, mas o resumo final conta tudo.
* **Processamento e visualização são nós diferentes:** a perceção só processa e publica; o visualizador e o RViz só mostram.
* **Não se processam todas as imagens:** os modelos processam a imagem **mais recente** de cada câmara, à vez; as outras ficam só gravadas.
* **Sem limiares por opção nem teclas O/L/E/C:** correm sempre os três modelos com os valores por omissão do offline.

### 3.2 Ficheiros e serviços
* **`Dockerfile`**: a imagem `va/g05` com tudo o que o online precisa: ROS 2 Jazzy, `usb_cam` e `compressed_image_transport`, `rosbag2` em MCAP, `rviz2`, `foxglove_bridge`, OpenCV, o Python do `requirements.txt` em `/opt/venv` e o workspace `/ws` (`va_planeamento` e `va_g05`, com `colcon build`, modelos e configuração). O `ONNX_PKG` (`.env`) escolhe CPU ou GPU. O código está **dentro** da imagem: cada alteração pede um `docker compose build`.
* **`compose.yaml`**: os serviços, na rede do PC (`network_mode: host`), com os dados em `/data` (`DADOS`). Todos os serviços se escolhem com perfis (a `percecao` e o `planeador` com `sensor` ou `reproduzir`; os da aula 11 com `manobra` e `planeamento`, 3.16):

  | Serviço | O que faz | Perfil | Com o `scripts/online.sh` |
  |---|---|---|---|
  | `driver_camara5`, `driver_camara8` | drivers `usb_cam` | `sensor` | ao vivo |
  | `reprodutor` | as imagens de um bag nos tópicos dos drivers | `reproduzir` | com `--bag` |
  | `percecao` | deteções, grelha, avisos, TF e gravação dos trechos (e dos outros sensores, 3.15) | `sensor`, `reproduzir` | sempre |
  | `planeador` | o planeador A\* comum (5.4.6) | `sensor`, `reproduzir`, `planeamento` | sempre (exceto `--sem-processamento`) |
  | `visualizador` | a janela e, no fim, o resumo | `visualizador` | sempre (exceto `-i`) |
  | `gravador` | `ros2 bag record` dos resultados em `data/g05_resultados_<data_hora>/` | `gravar` | com `--gravar` |
  | `rviz` | o RViz com `src/va_g05/config/g05.rviz` | `rviz` | com `--rviz` |
  | `foxglove` | o `foxglove_bridge` em `ws://localhost:8765` | `foxglove` | com `--foxglove` |

  Os executáveis são chamados sem `ros2 run`, porque este não passa o `Ctrl + C` ao nó (que precisa dele para fechar o bag e gravar o resumo).
* **`compose.gpu.yaml`**: dá a GPU à `percecao` (o `scripts/online.sh` junta-o sozinho). **`compose.windows.yaml`**: reprodução de um bag em Windows / macOS, com o Foxglove (3.11).
* **`scripts/online.sh`**: associa as câmaras aos `/dev/video`, verifica a hora (3.12), deteta a GPU, lança os serviços e, no fim, abre o resumo. **Não constrói a imagem.**
* **`processar_tempo_real.py`** (`percecao`): corrige, corre os modelos, publica as deteções, o painel, a grelha, os avisos (`decisao.py`, o mesmo do offline) e o `/tf_static`; recebe `/processamento/comando` (`trecho`, `alternar_direita`, `terminar`) e grava os trechos (`gravacao_online.py`, numa thread à parte).
* **`visualizador.py`**: **não processa nada**: junta cada deteção à sua imagem (`header.stamp`), corrige-a e desenha com o `painel.py`; publica `/camara<N>/processamento/imagem_anotada` se alguém o subscrever.

### 3.3 Preparar a GPU NVIDIA no Docker (opcional, uma vez)
Por omissão corre **em CPU**. Com GPU fica várias vezes mais rápido; o Docker precisa do **NVIDIA Container Toolkit**:

1. **Verificar:** `nvidia-smi` e `docker info | grep -i nvidia`. Se já mostrar `Runtimes: ... nvidia`, passe ao 5.
2. **Repositório da NVIDIA (Ubuntu/Debian):**
   ```bash
   sudo apt-get update && sudo apt-get install -y --no-install-recommends ca-certificates curl gnupg2
   curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
   curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
     sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
     sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
   ```
3. **Instalar e ativar no Docker:**
   ```bash
   sudo apt-get update
   sudo apt-get install -y nvidia-container-toolkit
   sudo nvidia-ctk runtime configure --runtime=docker
   sudo systemctl restart docker
   ```
4. **Confirmar:** `docker info | grep -i nvidia` mostra `nvidia` em `Runtimes:`.
5. **`onnxruntime` da GPU na imagem:** no `.env`, conforme a versão CUDA do `nvidia-smi`, e depois `docker compose build`:
   ```bash
   ONNX_PKG=onnxruntime-gpu[cuda,cudnn]          # CUDA 13 ou mais recente
   ONNX_PKG=onnxruntime-gpu[cuda,cudnn]<1.27     # CUDA 12.x
   ```
   Com uma imagem de CPU num PC com GPU, o `scripts/online.sh` avisa no arranque.

### 3.4 Ligar as câmaras e confirmar os `/dev/video`
1. Ligue as câmaras **antes** de arrancar, em portas USB de **lados diferentes** (`No space left on device` = largura de banda USB).
2. `ls /dev/video*`: as Astra ficam normalmente em **`/dev/video2`** e **`/dev/video4`** (a 1.ª e a 2.ª câmara indicadas ao script).
3. A numeração pode mudar: desligue uma câmara e veja qual desaparece. Outros números: `DEVS_VIDEO` (3.6).

### 3.5 Autorizar o Docker a abrir janelas (uma vez por arranque do PC)
Para o visualizador, o RViz e o resumo (não com `-i`):
```bash
xhost +local:root
```

### 3.6 Iniciar (ao vivo, com as câmaras)
> **Antes:** o Docker (1.6), as câmaras ligadas (3.4) e o `xhost` (3.5).

**1. Construir a imagem** (na 1.ª vez e depois de cada `git pull`, alteração ao código, à configuração ou aos modelos, ou troca entre CPU e GPU):
```bash
docker compose build
```

**2. Iniciar**, com as câmaras **pela ordem dos `/dev/video`**:
```bash
bash scripts/online.sh 5 8                      # câmara 5 em /dev/video2, câmara 8 em /dev/video4
bash scripts/online.sh 8 5                      # se estiverem ao contrário
bash scripts/online.sh 5                        # apenas a câmara 5, em /dev/video2
bash scripts/online.sh 5 8 --rviz               # também o RViz (3.13); --foxglove: o Foxglove; --gravar: ros2 bag dos resultados
bash scripts/online.sh 5 8 --percurso ua_ria    # nome do percurso na sessão: data/g05_camaras_<data_hora>_ua_ria/
bash scripts/online.sh 5 8 -i                   # sem janelas (corre só no terminal); --sem-interface é o mesmo
bash scripts/online.sh 5 8 --sem-correcao       # sem corrigir a distorção da lente
bash scripts/online.sh 5 8 --registar-tudo      # gravar desde o início (um trecho aberto logo no arranque)
bash scripts/online.sh 5 8 --sem-processamento  # só as câmaras e a gravação dos trechos, sem os modelos
USAR_GPU=0 bash scripts/online.sh 5 8           # forçar CPU, mesmo num PC com GPU NVIDIA
DEVS_VIDEO="/dev/video4 /dev/video6" bash scripts/online.sh 5 8   # outros dispositivos
bash scripts/online.sh -h                       # ajuda
```
As opções juntam-se. O terminal mostra as câmaras e os dispositivos, o hardware (GPU ou CPU), a hora do PC (3.12), o modo de gravação e a pasta da sessão e, da `percecao`:
```text
Objetos (YOLOv8n): GPU (CUDA)
Linhas  (CLRNet):  GPU (CUDA)
Estrada (YOLOP):   GPU (CUDA)
Câmara 5: correção da distorção com /ws/src/va_g05/config/camera_astra_5.yaml
Câmara 8: correção da distorção com /ws/src/va_g05/config/camera_astra_8.yaml
Grelha local: /g05/grelha_local (nav_msgs/OccupancyGrid, base_link, 0.2 m, x -30 a 20 m, y -10 a 10 m)
Relógio do PC: sincronizado (desvio de +4 ms face a pool.ntp.org)
TF estático: base_link -> camara5_link, camara5_link -> camara5, base_link -> camara8_link, camara8_link -> camara8
```
Sem o script (câmaras e `/dev/video` do `.env`, sem resumo): `docker compose --profile sensor up` (com a janela: `--profile visualizador`). **`--sem-processamento`** grava sem modelos, grelha nem planeador; os trechos processam-se depois no offline.

### 3.7 Durante a viagem: janela, trechos e câmara da direita
* **Janela `Online - G5`:** a câmara 5 à esquerda e a 8 à direita, **espelhadas como num retrovisor**, com o painel do offline (4.4); à direita, a **grelha local** (vista de cima) e a coluna **Avisos** (5.4). Cada câmara mostra a última imagem processada, com as suas deteções e, nos objetos com aviso de colisão, o tempo até contacto.
* **Frequência:** os modelos processam uma câmara de cada vez; com as duas, cada uma metade das vezes. O painel mostra as deteções por segundo de cada câmara.
* **Trechos:** **R** começa e o **R** seguinte termina (sem janela: `bash scripts/trecho.sh` noutro terminal); aparece `REGISTO · trecho N · tempo`. Num trecho grava-se **tudo o que chega** das câmaras (30 imagens/s cada), e as deteções das imagens processadas:
  ```text
  [01:12.4] Trecho 1 iniciado: a gravar o vídeo original e as deteções
  [01:58.0] Trecho 1 terminado: 01:12.4 a 01:58.0, câmara 5: 1366 imagens, câmara 8: 1368 imagens
  ```
* **Câmara da direita:** **D** desliga-a e volta a ligá-la (sem janela: `bash scripts/alternar_camara.sh`), para a outra ser processada o dobro das vezes. O vídeo dela também deixa de ser gravado; no offline, esse lado aparece escuro (`Câmara 8: desligada no online`).

### 3.8 Terminar e ver o resumo
1. **Q** / **Esc**, fechar a janela, ou **`Ctrl + C`** no terminal (em reprodução, também no fim do bag). Espere uns segundos para fechar o `.mcap`.
2. **Resumo:** o da tab Resumo do offline (4.10.1), com o filtro **Sessão inteira** / **Todos os trechos** / **Trecho N** e, com duas câmaras, **Ambas** / **Câmara 5** / **Câmara 8**. Inclui ainda a sessão (deteções por segundo de cada câmara, períodos desligada, gravação, relógio do PC), os dispositivos dos modelos, o planeador e os trechos gravados.
3. **Sem janela (`-i`)**, o resumo só é gravado (`resumo_online.json`). Para o abrir depois (com o `xhost`):
   ```bash
   docker compose run --rm --no-deps visualizador resumo_online /data/g05_camaras_<data_hora>
   ```
   Ou, no `venv` do offline: `python offline/resumo_online.py data/g05_camaras_<data_hora>`.

### 3.9 O que é gravado
```
data/g05_camaras_<data_hora>/
    g05_camaras_<data_hora>_0.mcap   o bag, só com os trechos: vídeo em JPEG e deteções de cada câmara, grelha, aviso, planeador, TF, estado das câmaras e trechos
    resumo_online.json            os trechos, o relógio e as estatísticas da sessão (o que a janela do resumo mostra)
```
O bag só existe se houver um trecho com imagens e começa no arranque: os tempos "desde o início do bag" são os da sessão.

| Tópico do bag | Conteúdo |
|---|---|
| `/camara<N>/image_raw/compressed` | o vídeo original em JPEG (qualidade 95), **só nos trechos** e com a câmara ligada; o JPEG do driver, sem recodificar |
| `/camara<N>/processamento/dados_deteccoes` | uma mensagem JSON por imagem processada |
| `/g05/grelha_local`, `/g05/aviso_faixa`, `/g05/aviso_saida_faixa`, `/g05/aviso_colisao`, `/g05/aviso_ultrapassagem` | grelha e avisos (5.4, 3.15), um por imagem processada |
| `/g05/estado`, `/g05/caminho_local`, `/g05/zona_proibida`, `/g05/objetivo` | saídas do planeador A\* (5.4.6) e objetivo encaminhado do G07 (se existir) |
| `/tf_static` | posição das câmaras no carro, uma vez no início |
| `/processamento/estado_camaras`, `/processamento/trechos` | câmaras ligadas (tecla **D**); início e fim de cada trecho e da sessão (com o relógio do PC, 3.12) |
| `/fix`, `/odom`, `/tf`, `/estrada/centro`, `/g01/*`, `/localizacao/eskf3d*`, `/novatel/oem7/*`, `/can/steering_angle`, `/g07/*` | parte 2: os outros sensores do carro (G01, G07 e restantes grupos, 3.15), tal como chegam, só nos trechos e só se existirem na rede |

* **Espaço:** **0,3 a 0,6 GB por minuto de trecho** com as duas câmaras (sem compressão seria ~1 GB por minuto por câmara). Se o disco não acompanhar ou encher, a gravação avisa e a deteção continua.
* **Mensagem de deteções** (os campos do registo offline, 4.7):
  ```json
  {
    "objetos": [
      {"classe": "car", "confianca": 0.87, "caixa": [120, 210, 290, 340]}
    ],
    "linhas": [
      [[180.5, 479.0], [215.2, 420.0]]
    ],
    "estrada_percentagem": 0.34,
    "stamp_ns": 1795227005801337824,
    "camara": "5",
    "corrigida": true,
    "estrada_contornos": [[[0, 479], [120, 300], [639, 310], [639, 479]]],
    "estrada_buracos": []
  }
  ```
  `stamp_ns` é o `header.stamp` da imagem e **liga a deteção à imagem gravada**; `corrigida` diz se as coordenadas são da imagem corrigida; `tempos_ms` dá o tempo de cada passo (`linhas`, `estrada`, `objetos`, `decisao`, `total`), `espera_ms` o tempo até começar a ser processada e `latencia_ms` o tempo da chegada até os avisos serem publicados.
* **`resumo_online.json`:** modo, câmaras, modelos, gravação, relógio, trechos, grelha, avisos e planeador, o **desempenho** de cada câmara (imagens recebidas e processadas, fração processada, latência e espera: média, mediana, p95, máximo), o resumo dos avisos (`resumo_avisos.py`, o mesmo do `ensaio.json`) e as estatísticas do resumo, por filtro e por câmara.

### 3.10 Do online para o offline
* **Processar no offline** (4.4), todas as imagens:
  ```bash
  python offline/processar_bag.py data/g05_camaras_<data_hora>/g05_camaras_<data_hora>_0.mcap
  ```
  Os trechos são os do online, com os mesmos números e instantes (ou os de `--trechos`); as deteções são recalculadas. Copie a pasta com verificação (4.2).
* **Usar as deteções do online:** `registo.ler_deteccoes(<.mcap>)` devolve `{câmara: {stamp_ns: dados}}`; junte cada uma à imagem com o mesmo `header.stamp` (`leitura_bag.imagem_bgr`) e corrija a imagem antes de desenhar (`leitura_bag.CorretorDistorcao`).

### 3.11 Reproduzir um bag no Docker, sem câmaras
> **Antes:** a imagem construída (3.6), o `xhost` (3.5; não com `-i`) e um bag do online (3.9).

O `reprodutor` publica as imagens do bag **nos tópicos dos drivers**; a perceção, o planeador, o visualizador e o RViz correm **sem alterações** (é o que o enunciado pede para a parte 2, e o que permite a outros grupos correr o nó sem câmaras).
```bash
bash scripts/online.sh --bag data/g05_camaras_<data_hora>/g05_camaras_<data_hora>_0.mcap
bash scripts/online.sh --bag /media/<disco>/g05_camaras_<data_hora>_0.mcap --rviz   # bag noutro sítio, com o RViz
bash scripts/online.sh --bag <bag.mcap> --taxa 0.5                            # a metade da velocidade
bash scripts/online.sh --bag <bag.mcap> --trechos "900-940"                    # só esta parte (s desde o início da sessão)
bash scripts/online.sh --bag <bag.mcap> --camara 5                            # só uma das câmaras
bash scripts/online.sh --bag <bag.mcap> -i                                    # sem janela
bash scripts/online.sh --bag <bag.mcap> --sem-gravar                          # não grava (só o resumo)
```
* Reproduz **trecho a trecho**, ao ritmo da gravação (ou de `--taxa`), e processa como ao vivo (as imagens que houver tempo de processar; para todas, o offline). **Espaço** pausa, **D** câmara da direita, **Q** termina.
* **Grava como ao vivo** em `data/g05_reproducao_<bag>_<data_hora>/`, com os **números e os tempos da sessão original** (lê-se como uma sessão ao vivo: `figura_bag.py`, `comparar_modos.py`, offline). `--sem-gravar` grava só o resumo.
* **Outros sensores (parte 2):** o GNSS, a odometria, o TF e a estrada gravados no bag (3.15) são publicados outra vez nos seus tópicos: a estrada entra nos avisos e os nós de outros grupos recebem-nos como ao vivo.
* Antes de começar, mostra o bag e os trechos:
  ```text
  Bag: g05_camaras_20261124_101500_0.mcap  ·  45.0 s  ·  câmaras: 5, 8  ·  imagens: /camara5/image_raw/compressed, /camara8/image_raw/compressed
    trecho 1: 9.0 s a 20.7 s
    trecho 2: 23.5 s a 38.5 s
  ```
* **Sem o script**, com o bag em `data/` (`BAG` relativo a `data/`):
  ```bash
  BAG=<sessão>/<bag>.mcap REPRODUCAO=<bag>.mcap CAMARAS_ATIVAS="5 8" docker compose --profile reproduzir --profile visualizador up
  ```
* **Windows / macOS** (Docker Desktop: sem rede `host`, câmaras USB nem janelas X11), na PowerShell, com o Foxglove (3.13):
  ```powershell
  $env:COMPOSE_FILE = "compose.windows.yaml"
  $env:BAG = "g05_camaras_<data_hora>/g05_camaras_<data_hora>_0.mcap"
  docker compose build
  docker compose --profile reproduzir --profile foxglove up
  ```
  No Lichtblick ou no Foxglove: `ws://localhost:8765` e o layout `docs/layout.json`. Num bag de uma só câmara, `$env:CAMARAS_ATIVAS = "5"` antes do `up`.

**Testar a imagem e os modelos** (sem câmaras nem bag); o segundo deve imprimir `GPU (CUDA)` nos três:
```bash
docker compose run --rm --no-deps planeador python3 -m pytest -q /ws/src
docker compose -f compose.yaml -f compose.gpu.yaml run --rm --no-deps percecao python3 -c "from va_g05 import objetos, linhas, estrada; print([d().dispositivo for d in (objetos.DetetorObjetos, linhas.DetetorLinhas, estrada.DetetorEstrada)])"
```

### 3.12 Hora certa do PC (NTP)
O `header.stamp` de cada imagem vem do relógio do PC: um relógio errado desalinha os bags dos de outros grupos (parte 2: fusão de sensores).
* **Uma vez:** `sudo timedatectl set-ntp true`. Mas `System clock synchronized: yes` não garante a hora certa (só diz que sincronizou alguma vez).
* **Medição (`relogio.py`):** pergunta a hora a vários servidores NTP (`pt.pool.ntp.org`, `pool.ntp.org`, ou `SERVIDOR_NTP`), 4 vezes a cada um; cada resposta dá o **desvio** e a **incerteza**, e os servidores juntam-se pelo algoritmo de Marzullo (um servidor errado fica de fora).

  | Resultado | Quando |
  |---|---|
  | **sincronizado** | \|desvio\| + incerteza ≤ 100 ms (as câmaras dão uma imagem a cada ~33 ms) |
  | **NÃO sincronizado** | \|desvio\| − incerteza > 100 ms (ex. `o relógio do PC está 1.21 s atrasado (± 56 ms, 4 de 4 servidores NTP)`) |
  | **não verificado** | rede lenta, servidores que não concordam, ou sem rede |
* **A cada arranque ao vivo**, o `scripts/online.sh` mede e, se o relógio estiver errado, propõe acertá-lo (`Acertar o relógio agora? [S/n]`): reinicia o NTP do sistema e, se ainda for preciso, acerta pelo desvio medido. `IGNORAR_RELOGIO=1` não pergunta.
* **À mão** (com internet):
  ```bash
  python3 src/va_g05/va_g05/relogio.py -v                  # mede e mostra cada servidor
  sudo python3 src/va_g05/va_g05/relogio.py --acertar      # acerta pelo desvio medido
  ```
* **Fica guardado** no bag (`/processamento/trechos`), no `resumo_online.json` e no `ensaio.json` do offline: sabe-se sempre se os instantes de um bag são de confiança.

### 3.13 RViz, Foxglove e figuras para o relatório
* **RViz** (`--rviz`, ao vivo ou com `--bag`): as imagens, o **TF**, a **grelha local** e o **caminho do A\***, no `base_link`. Para os desenhos, use `/camara<N>/processamento/imagem_anotada`. **Câmaras trocadas?** Tape a 5: deve escurecer `/camara5/image_raw`; senão, `bash scripts/online.sh 8 5`.
* **Lichtblick ou Foxglove Studio** (sem ROS): abra o `.mcap` diretamente, ou ao vivo com `--foxglove` (`ws://localhost:8765`); layout `docs/layout.json` (câmaras, vista de cima, avisos).
* **Noutro PC da mesma rede**, com o mesmo `ROS_DOMAIN_ID` (42), os tópicos aparecem sozinhos (`ros2 topic list`).
* **Figuras, GIF e métricas** (`tools/figura_bag.py`, no `venv`, adaptado do modelo da aula 10):
  ```bash
  python tools/figura_bag.py data/g05_camaras_<data_hora>                                # figuras em docs/img/
  python tools/figura_bag.py data/g05_camaras_<data_hora> --gif docs/img/demo.gif         # e um GIF
  python tools/figura_bag.py data/g05_camaras_<data_hora> --mp4 docs/img/demo.mp4         # e um vídeo MP4 (apresentação)
  ```
  Gera `<bag>_avisos.png` (o estado de cada aviso ao longo do tempo), `<bag>_frequencia.png` (imagens por segundo, tempo e latência de cada imagem), `<bag>_instantes.png` (o ecrã nos instantes mais graves) e o ecrã animado: com `--gif`, um GIF leve (4 imagens/s, 960 px); com `--mp4`, um vídeo H.264 fluido (30 imagens/s), ao ritmo real e em tamanho real, que abre no PowerPoint (os intervalos entre trechos são saltados); no terminal, tabelas Markdown (mensagens por segundo, tempos, % em cada estado). Lê também uma **reprodução gravada** (3.11) ou um **ensaio do offline** (4.7, com as imagens do bag original; `--video <bag>` para o indicar):
  ```bash
  python tools/figura_bag.py data/g05_reproducao_<bag>_<data_hora>
  python tools/figura_bag.py data/offline/<bag>/<ensaio>
  ```
* **Online vs offline no mesmo pedaço** (por exemplo, os dois com `--trechos "900-940"`):
  ```bash
  python tools/comparar_modos.py data/g05_reproducao_<bag>_<data_hora> data/offline/<bag>/<ensaio> --saida docs/img
  ```
  Compara a frequência, a latência e os resultados nas imagens comuns. Para cada início de alerta offline procura um início online entre 1 s antes e 3 s depois. O mesmo início online pode corresponder a vários inícios offline. Grava `comparacao_modos.md`, `.json` e `comparacao_modos_avisos.png`.

#### 3.13.1 Grelha e caminho no Lichtblick

Para rever a demonstração de 900–940 s, use o MCAP **gravado durante a reprodução no Docker**. No ensaio A2, o ficheiro é `g05_reproducao_g05_camaras_20261127_122142_0_20261202_222711_0.mcap`, no arquivo de medições do Alexandre. O ficheiro abre diretamente no Lichtblick, com as imagens e as saídas do planeador já gravadas.

1. Em **Layouts → Import from file…**, importe [`docs/layout.json`](docs/layout.json). Abra o MCAP como ficheiro local (`Ctrl+O` no Windows).
2. Na barra de reprodução, avance para cerca de **12:36:46 WET** (trecho 13) ou **12:37:13 WET** (trecho 14) e carregue em **Espaço**. Na sessão de 27/11, os dois trechos aparecem perto do fim da barra, separados por um intervalo sem vídeo.
3. No painel **3D**, a grelha (`/g05/grelha_local`) e o caminho A\* (`/g05/caminho_local`) são vistos de cima. Se desaparecerem depois de avançar na barra, ative **Transforms → Settings → Preload** na roda dentada do painel para carregar os referenciais de `/tf_static`.
4. Para a figura, pause às **12:37:14.985 WET** (930,5 s da sessão, trecho 14), alargue o painel 3D e oculte a malha azul em **Layers** (`g05-grelha-5m`). Mantenha visíveis as duas imagens e a grelha de ocupação, com o caminho roxo inteiro.

Na grelha do Lichtblick, branco indica células livres, preto indica células ocupadas e cinzento indica células desconhecidas. A frente do carro fica à esquerda nesta vista. O A\* pode traçar caminho na zona cinzenta porque está configurado para aceitar células desconhecidas (5.4.6).

### 3.14 Problemas comuns

| Sintoma | Causa e solução |
|---|---|
| `cannot open display` | falta o `xhost +local:root` (3.5), ou use `-i` |
| `could not select device driver "nvidia"` | falta o Container Toolkit (3.3); o script usa CPU |
| Uma alteração não aparece no online | está dentro da imagem: `docker compose build` |
| Modelos em `CPU` num PC com GPU | imagem de CPU (`ONNX_PKG`, 3.3); `nvidia-smi`, `docker info \| grep -i nvidia`, `USAR_GPU=0`? |
| `no configuration file provided: not found` | o `docker compose` fora da pasta do projeto |
| `FileNotFoundError` nos modelos | confirme `src/va_g05/modelos/` e reconstrua a imagem |
| `camera_astra_<N>.yaml não existe` | falta a calibração dessa câmara (secção 2) |
| `à espera da primeira imagem` | a `percecao` não carregou os modelos ou as câmaras não publicam (`--rviz`) |
| `Não foi gravado o resumo` | a `percecao` não arrancou (veja os erros dela) |
| `Nenhum trecho gravado` | nenhum trecho marcado (**R**, `scripts/trecho.sh`, `--registar-tudo`) |
| `comprimidas pelo processamento` | o driver não publicou o JPEG: reconstrua a imagem |
| `Aviso: a gravação falhou` | disco cheio ou lento: liberte espaço |
| `NÃO sincronizado` | 3.12 |
| Colisão tarde ou nunca | poucas imagens por câmara em CPU (5.4.5): GPU ou offline |
| Saída de faixa sempre `SEM LINHA` | o CLRNet não vê as linhas laterais, ou a montagem está errada (5.4.8) |
| `No space left on device` numa câmara | largura de banda USB (3.4) |
| Poucas deteções por segundo | GPU (3.3), **D**, `-i`; num PC fraco, `--sem-processamento` e o offline |
| Perfil `manobra`: o carro não arranca, estado `SEM DADOS` | falta a estrada (serviço `estrada`) ou a grelha (`percecao_simulada`); o cenário só começa com o primeiro `/cmd_vel` |
| `docker compose up` não arranca a perceção | no `Main-2`, a `percecao` e o `planeador` têm perfis: use o `scripts/online.sh`, ou `--profile sensor` / `--profile reproduzir` |

#### Ecrã preto ou PC bloqueado quando começa a deteção
Os três modelos partilham a VRAM e correm em sequência em cada imagem. Para isolar a causa, compare o mesmo trecho em CPU e em GPU com memória reduzida, com uma câmara, a meia velocidade e sem janela (reconstrua antes a imagem):

```bash
bag=/caminho/para/trecho.mcap
USAR_GPU=0 bash scripts/online.sh --bag "$bag" --camara 5 --taxa 0.5 -i
USAR_GPU=auto CUDA_MEMORIA_REDUZIDA=1 bash scripts/online.sh --bag "$bag" --camara 5 --taxa 0.5 -i
```

No Windows com Docker Desktop (backend WSL 2; a segunda corrida precisa da imagem de GPU, 3.3, passo 5):

```powershell
$env:BAG = "sessao/trecho.mcap"  # caminho dentro de data/
$env:CAMARAS_ATIVAS = "5"
$env:TAXA = "0.5"
docker compose -f compose.windows.yaml build
$env:USAR_GPU = "0"
docker compose -f compose.windows.yaml --profile reproduzir up --abort-on-container-exit
$env:USAR_GPU = "auto"
$env:CUDA_MEMORIA_REDUZIDA = "1"
docker compose -f compose.windows.yaml -f compose.gpu.yaml --profile reproduzir up --abort-on-container-exit
```

`CUDA_MEMORIA_REDUZIDA=1` usa uma pesquisa mais leve dos algoritmos cuDNN e menos memória temporária (também ao vivo: `CUDA_MEMORIA_REDUZIDA=1 bash scripts/online.sh 5 8 -i`). Se for estável, passe à velocidade normal e às duas câmaras, comparando `deteccoes_por_segundo` no `resumo_online.json`. Se o PC continuar a bloquear, veja os registos do sistema nessa hora: `journalctl -k -b -1` (procure `NVRM`, `Xid`, `oom`, `thermal`) no Ubuntu; `perfmon /rel` e o log **Sistema** no Windows. Referências: [ONNX Runtime CUDA](https://onnxruntime.ai/docs/execution-providers/CUDA-ExecutionProvider.html) · [Docker Desktop GPU](https://docs.docker.com/desktop/features/gpu/) · [NVIDIA Xid](https://docs.nvidia.com/deploy/xid-errors/latest/index.html).

### 3.15 Integração multi-sensor (parte 2): G05 + G01 (LiDAR frontal) + G07 (GNSS/ESKF/CAN/Rota)

Na parte 2, o G05 pode correr sozinho, receber os outros grupos pela rede (`ROS_DOMAIN_ID=42` e relógio sincronizado por NTP, 3.12), ou **arrancar os 3 grupos juntos no mesmo portátil Linux** usando os overlays Docker leves deste repositório. Sem o G01 ou o G07 ativos, o G05 funciona normalmente como na parte 1.

#### 3.15.1 Como os 3 grupos interagem

```mermaid
flowchart LR
    subgraph G05_S["G05 · Câmaras laterais (traseira/lados)"]
        CAM["Astra 5 e 8 (USB)<br/>/camara5,8/image_raw"]
    end
    subgraph G01_S["G01 · LiDAR 3D frontal (frente)"]
        VEL["Velodyne VLP-16 (Ethernet)<br/>/g01/estrada, /g01/obstaculos,<br/>/g01/caixas_obstaculos, /g01/limites_estrada"]
    end
    subgraph G07_S["G07 · GNSS/ESKF 3D + CAN + Encoder"]
        NAV["NovAtel + USB2CAN + Arduino<br/>/localizacao/eskf3d, /localizacao/eskf3d/odom,<br/>/can/steering_angle, /g07/objetivo"]
    end

    CAM --> PROC["percecao (G05)<br/>fusão, grelha [-30..+20 m],<br/>avisos + gravação MCAP"]
    VEL --> PROC
    NAV --> PROC

    PROC --> GR["/g05/grelha_local + /g05/objetivo"] --> ASTAR["planeador A* (local_astar)"]
    PROC --> AV["/g05/aviso_faixa · saida_faixa<br/>colisao · aviso_ultrapassagem"]
    PROC --> VIS["visualizador (janela) · RViz · Foxglove"]
    PROC --> BAG[("Disco externo (DADOS)<br/>bag MCAP único dos 3 grupos")]
```

**Papel complementar de cada grupo na decisão e nas ultrapassagens:**

| Função / Decisão | Câmaras laterais (**G05**) | LiDAR 3D frontal (**G01**) | GNSS / ESKF 3D / CAN (**G07**) |
|---|---|---|---|
| **Faixa ao lado `LIVRE` / `SEM_FAIXA` atrás e ângulo morto** | **Principal** — máscara densa YOLOP + veículos YOLO atrás (`aviso_faixa`) | — | Adapta `ttc_mudanca_s` acima de 36 km/h |
| **Linhas e legalidade (`PODE MUDAR` vs. linha contínua)** | **100% G05** — CLRNet + `tipo_linha.py` + `aviso_saida_faixa` | Não vê pintura | Suprime falsos alertas de saída < 11 km/h; deteta `manobra_intencional` pelo ângulo das rodas CAN |
| **Obstáculo à frente + faixa de ultrapassagem livre à frente** | Não vê à frente | **Principal** — `/g01/caixas_obstaculos` + `/g01/obstaculos` (`x ∈ [0; 15] m`), TTC frontal e zona `frente` em `aviso_colisao` | Velocidade real (`v_abs = v_carro + vx_rel`) distingue obstáculo parado de veículo lento; regra dos 2 s |
| **Decisão de ultrapassagem (`/g05/aviso_ultrapassagem`)** | Garante trás/ângulo morto `LIVRE` + sem linha contínua | Garante obstáculo à frente na própria faixa + faixa ao lado livre à frente | Fornece velocidade (`km/h`), direção (`°`) e estado parado/em movimento |
| **Grelha `/g05/grelha_local` e Planeador A\*** | Preenche zona lateral/traseira (`x ∈ [-30; +2] m`) | Preenche estrada e obstáculos frontais (`x ∈ [-2; +20] m`) | Encaminha `/g07/objetivo` → `/g05/objetivo` para o A\* seguir a rota global |
| **Mapa offline (`gui_resultados.py`)** | Registo de deteções e avisos | — | `/localizacao/eskf3d` (preferencial, funciona em túneis) → reserva `/novatel/oem7/fix` → `/fix` |

**Tópicos subscritos e gravados automaticamente (nos trechos MCAP, tanto em tempo real como em `--sem-processamento`):**

| Variável no `.env` | Tópicos por omissão (vazio = ativos; `nenhum` = desliga) | Tipo ROS 2 |
|---|---|---|
| `OUTROS_SENSORES` | `/estrada/centro`, `/fix`, `/odom`, `/tf` | `Path`, `NavSatFix`, `Odometry`, `TFMessage` |
| `LIDAR_FRONTAL` | `/g01/estrada`, `/g01/obstaculos`, `/g01/caixas_obstaculos`, `/g01/limites_estrada`, `/g01/estado` | `PointCloud2`, `MarkerArray`, `String` |
| `GNSS_ODOM` | `/localizacao/eskf3d`, `/localizacao/eskf3d/odom`, `/novatel/oem7/fix`, `/novatel/oem7/odom`, `/can/steering_angle`, `/g07/rota_local`, `/g07/objetivo` | `NavSatFix`, `Odometry`, `AckermannDriveStamped`, `Path`, `PoseStamped` |

* **Referenciais:** G05 e G01 partilham exatamente o mesmo `base_link` (chão ao centro do eixo traseiro; desvios `0.0` em `montagem_camaras.yaml`, secção `lidar_frontal`). As TF estáticas do G01 (`base_link → velodyne`) e do G07 (`base_link → imu_link`, `base_link → gps`) não colidem com as das câmaras do G05 (`base_link → camara<N>_link`).
* **Filtro contra falsos positivos:** as caixas do G01 passam por seguimento temporal (`min_frames_confirmacao: 2`) e objetos de ameaça `low` (muros/sebes) ficam na grelha sem disparar falsas ultrapassagens nem colisão frontal. Todos os limiares ajustam-se em `src/va_g05/config/montagem_camaras.yaml` (`lidar_frontal`, `aviso_ultrapassagem`, `estado_veiculo`).

#### 3.15.2 Diferentes maneiras de montar os Dockers (otimizado para discos ~30 GB)

As imagens leves do G01 (`docker/Dockerfile.g01-leve`) e do G07 (`docker/Dockerfile.g07-leve`) **partilham a mesma imagem base `ros:jazzy-ros-base`** do G05 e **omitem `rviz2` e `foxglove-bridge` duplicados** (poupam ~3 GB no conjunto), montando o código-fonte dos repositórios externos em só leitura sem copiar código para este repositório.

| Cenário de montagem | Quando usar | O que clonar e construir |
|---|---|---|
| **A) Só G05** | Parte 1, ou no carro quando G01 e G07 correm noutros portáteis na mesma rede (`ROS_DOMAIN_ID=42`) | Só este repositório + `docker compose build` |
| **B) G05 + G01 no mesmo PC** | Câmaras laterais + LiDAR 3D frontal juntos | Clonar `G01_LiDAR_3D_Frontal` ao lado + construir G05 e overlay `compose.lidar_frontal.yaml` |
| **C) G05 + G07 no mesmo PC** | Câmaras laterais + GNSS/ESKF 3D/CAN juntos | Clone leve (`sparse-checkout`, < 1 MB) do `G7-GNSS-e-Odometry` (`prod`) + construir G05 e overlay `compose.gnss_odom.yaml` |
| **D) Os 3 grupos (G05 + G01 + G07) num único PC** | Aquisição completa num único portátil Linux no ATLASCAR2 | Clonar G01 + clone leve do G07 + construir as 3 imagens leves e limpar a cache intermédia |

**Passo a passo para montar os 3 grupos num único PC Linux (poupança máxima de espaço):**

```bash
# 0. (Opcional) Libertar espaço de imagens/cache Docker antigas
docker compose down --remove-orphans
docker system prune -af && docker builder prune -af

# 1. Configurar .env: disco externo para todas as gravações (DADOS) e motor ONNX (CPU ou GPU, 3.3)
#    Exemplo no .env: DADOS=/media/<utilizador>/<disco_externo>/g05

# 2. Clonar G01 ao lado deste repositório (sem histórico)
git clone --depth 1 https://github.com/VA-2026-2027/G01_LiDAR_3D_Frontal.git ../G01_LiDAR_3D_Frontal

# 3. Clonar G07 (branch prod) com sparse-checkout: evita ~350 MB de bags/PDFs antigos (< 1 MB em disco!)
git clone --depth 1 --branch prod --filter=blob:none --sparse \
    https://github.com/VA-2026-2027/G7-GNSS-e-Odometry.git ../G7-GNSS-e-Odometry
git -C ../G7-GNSS-e-Odometry sparse-checkout set --no-cone /src /outros/docker /.env

# 4. Construir as 3 imagens (partilham ros:jazzy-ros-base; só é preciso repetir se mudar código/Dockerfile)
docker compose build
docker compose -f compose.yaml -f compose.lidar_frontal.yaml --profile lidar_frontal build
docker compose -f compose.yaml -f compose.gnss_odom.yaml --profile gnss_odom build

# 5. Limpar cache intermédia de build e confirmar espaço livre
docker builder prune -f
docker system df && df -h /
```

* Se só for reproduzir bags do G01 (sem o driver Velodyne ao vivo), pode ainda poupar o pacote do driver com `G01_COM_VELODYNE=0 docker compose -f compose.yaml -f compose.lidar_frontal.yaml --profile lidar_frontal build`.
* Se os clones estiverem noutras pastas, basta ajustar `G01_DIR` e `G07_DIR` no `.env`.
* **Sem `scripts/online.sh` (diretamente com `docker compose`):** os mesmos overlays podem ser combinados manualmente com perfis — por exemplo, `docker compose -f compose.yaml -f compose.lidar_frontal.yaml -f compose.gnss_odom.yaml --profile sensor --profile visualizador --profile lidar_frontal --profile lidar_driver --profile gnss_odom up` (remova `--profile visualizador` para correr sem interface, ou adicione `--profile gnss_rota` para o nó de rota do G07).

#### 3.15.3 Comandos para correr em todos os modos (com/sem interface × com/sem processamento)

O `scripts/online.sh` combina livremente as opções dos sensores (`--lidar-frontal`, `--lidar-driver`, `--gnss-odom`, `--gnss-rota`), da interface (`-i`), do processamento (`--sem-processamento`), da gravação (`--registar-tudo`, `--percurso <nome>`, `--gravar`) e da visualização (`--rviz`, `--foxglove`):

| Modo | O que corre | Comando (exemplo com os 3 grupos: G05 + G01 + G07) |
|---|---|---|
| **1. Tempo real + COM interface** *(visualização completa ao vivo)* | Drivers G05/G01/G07 + YOLO/CLRNet/YOLOP + G01 perceção + G07 ESKF 3D + planeador A\* + janela `visualizador` (com **Ultrapassagem** e **Veículo G07**) | `bash scripts/online.sh 5 8 --lidar-frontal --lidar-driver --gnss-odom` *(juntar `--rviz`, `--foxglove` ou `--gnss-rota` se quiser)* |
| **2. Tempo real + SEM interface (`-i`)** *(poupa CPU/X11, mantém processamento completo)* | Igual ao modo 1, mas sem janela `visualizador`; trechos por `bash scripts/trecho.sh` e câmara direita por `bash scripts/alternar_camara.sh` noutro terminal | `bash scripts/online.sh 5 8 -i --lidar-frontal --lidar-driver --gnss-odom --registar-tudo` |
| **3. SÓ gravação (`--sem-processamento`) + COM interface** *(sem modelos de visão, com janela para tecla R)* | Drivers G05/G01/G07 + G01 perceção + G07 ESKF 3D + gravação sincronizada em MCAP no disco externo; **sem** YOLO/CLRNet/YOLOP nem planeador | `bash scripts/online.sh 5 8 --sem-processamento --lidar-frontal --lidar-driver --gnss-odom --percurso ua_estrada` |
| **4. SÓ gravação (`--sem-processamento`) + SEM interface (`-i`)** *(mais leve para viagens longas num só portátil)* | Drivers + G01 + G07 + gravação contínua (`--registar-tudo`) de câmaras JPEG + `/g01/*` + `/localizacao/eskf3d*` + `/novatel/oem7/*` + `/can/steering_angle` num único MCAP em `DADOS` | `bash scripts/online.sh 5 8 -i --sem-processamento --registar-tudo --lidar-frontal --lidar-driver --gnss-odom --percurso ua_estrada` |
| **5. Só G05 local (G01/G07 noutros PCs na rede)** | Só contentores do G05; subscreve e grava automaticamente `/g01/*` e G07 se existirem na rede (`ROS_DOMAIN_ID=42`) | `bash scripts/online.sh 5 8` *(ou com `-i` / `--sem-processamento`)* |
| **6. Só G05 + G01** *(sem G07)* | Câmaras G05 + LiDAR frontal G01 | `bash scripts/online.sh 5 8 --lidar-frontal --lidar-driver` |
| **7. Só G05 + G07** *(sem G01)* | Câmaras G05 + GNSS/ESKF/CAN G07 | `bash scripts/online.sh 5 8 --gnss-odom` |
| **8. Reprodução online de um bag gravado** *(sem sensores ligados)* | Reproduz câmaras + todos os tópicos G01 e G07 gravados no bag através da mesma perceção e janela (ou `-i`) | `bash scripts/online.sh --bag /media/<user>/<disco>/g05/<sessao>/<bag>.mcap` |
| **9. Processamento offline do bag gravado** *(Windows/Linux, no `venv`)* | Processa **todas** as imagens com fusão automática dos tópicos G01 e G07 do bag; mapa **Percurso** usa `/localizacao/eskf3d` | `python offline/processar_bag.py /media/<user>/<disco>/g05/<sessao>/<bag>.mcap` |

* **Sem driver Velodyne local:** se `/velodyne_points` já estiver na rede (ou a vir de um bag do G01), use apenas `--lidar-frontal` sem `--lidar-driver`.
* **Rota global no A\*:** acrescente `--gnss-rota` (junto com `--gnss-odom`) para lançar o nó de rota do G07 (`/g07/objetivo` → `/g05/objetivo`).
* **Controlo durante a execução:** com janela aberta use **R** (iniciar/terminar trecho), **D** (desligar/ligar câmara direita), **Espaço** (pausa em reprodução) e **Q** / **Esc** (terminar e fechar o bag limpamente). Sem janela (`-i`), use `bash scripts/trecho.sh`, `bash scripts/alternar_camara.sh` e **Ctrl + C** no terminal principal.

#### 3.15.4 Checklist de ligações no carro e guias dedicados

Antes de arrancar os 3 grupos juntos no ATLASCAR2, confirme:
1. **Disco externo** montado e apontado em `DADOS` no `.env` (`df -h` para confirmar).
2. **Câmaras Astra (G05):** ligadas por USB (`/dev/video2` e `/dev/video4`; confirmar com `ls /dev/video*` ou ajustar `DEVS_VIDEO`).
3. **Velodyne VLP-16 frontal (G01):** Ethernet do PC com IP estático `192.168.0.100/24` (sensor em `192.168.0.203:2368`).
4. **NovAtel + USB2CAN + Arduino encoder (G07):** ligados por USB (`ls /dev/serial/by-id/*`, `ip link show can0`); os parâmetros calibrados do CAN/NovAtel são lidos automaticamente do `.env` dentro de `G07_DIR`.
5. **Relógio e X11:** `python3 src/va_g05/va_g05/relogio.py` (NTP sincronizado) e `xhost +local:root` (para janelas `visualizador` e RViz).

Detalhes adicionais nos guias dedicados: [docs/integracao_lidar_frontal.md](docs/integracao_lidar_frontal.md) e [docs/integracao_gnss_odom.md](docs/integracao_gnss_odom.md).

### 3.16 Estrada e manobra em simulação (aula 11)
O pacote comum `src/va_manobras` (sem alterações) traz a estrada como referência (coordenadas de Frenet), a ocupação da faixa (`faixa_livre`), uma manobra de exemplo (`seguir` o carro da frente) e um simulador 2D. Corre-se com o perfil `manobra`:
```bash
docker compose build
docker compose --profile manobra --profile foxglove up                       # Lichtblick / Foxglove: ws://localhost:8765
docker compose --profile manobra --profile planeamento --profile foxglove up  # e o A* comum, com o objetivo ao longo da estrada
docker compose --profile manobra --profile gravar up                         # grava 50 a 60 s (Ctrl+C) em data/g05_resultados_<data_hora>/
python tools/figura_manobra.py data/g05_resultados_<data_hora> --grupo g05   # figura e métricas da manobra (docs/img/)
```
* **`percecao_simulada`:** o simulador gera um LiDAR 2D (`/scan`), não imagens; no perfil `manobra`, a grelha `/g05/grelha_local` vem do `scan_to_grid` do modelo (`grelha_scan.py`). O `scripts/online.sh` e a parte 1 não mudam.
* **Com as câmaras:** a grelha do G5 olha para trás e o `faixa_livre` e o `seguir` procuram o carro da **frente**; a manobra de exemplo não serve com estas câmaras. O contributo do G5 é dizer se uma mudança de faixa é segura e manter a distância a quem vem atrás (Exercício 4b).
* **Com o bag da parte 1** (Exercício 6b): `bash scripts/online.sh --bag <bag>` e, noutro terminal, `docker compose run --rm faixa faixa_livre --ros-args -r __ns:=/g05 -p modo:=reto` (sem estrada no bag, só o modo reto).
* **Rota gravada:** `python tools/rota_de_bag.py data/<bag> --topico /fix --saida data/rota_<percurso>.csv` (ou `--topico /odom`; para a rota sem saltos, grave o percurso com `--registar-tudo`); no `params.yaml`, `rota: /data/rota_<percurso>.csv` em `sim_estrada` e em `estrada_rota`, e `docker compose build`.
* **Parâmetros** (`params.yaml`): `scan_to_grid`, `sim_estrada`, `estrada_rota`, `faixa_livre`, `objetivo_estrada` e `seguir`, com os valores do modelo, exceto `estrada_rota.atras` = 30 m (em vez de 5 m), para a estrada chegar à zona que as câmaras veem atrás do carro.

---

## 4. Modo offline: processar os bags gravados (em qualquer sistema)

O offline começa nos **dados já gravados** pelo online: sem câmaras nem Docker, num `venv` em Windows, Linux ou macOS.

```
 no veículo (Linux + Docker, secção 3)                    em qualquer PC (venv)
 ─────────────────────────────────────                    ─────────────────────────────────────────────────────────────
 scripts/online.sh ──▶ data/g05_camaras_*/ ──── 4.2 ────▶ 4.4 offline/processar_bag.py ──▶ vídeo com as deteções (janela)
 (câmaras 5 e 8: vídeo em JPEG e   .mcap       cópia          │
  deteções, só nos trechos)                    verificada     └── 4.6 registo ──▶ data/offline/<sessão>/<ensaio>/
                                                                                           │
                                                      4.8 offline/reproduzir_registo.py ◀──┤  (rever / exportar .mp4)
                                                      4.9 offline/juntar_registos.py    ◀──┤  (sessões de cada câmara)
                                                      4.10 offline/gui_resultados.py    ◀──┘  (Resumo + Percurso no mapa)
```

### 4.1 Os bags de entrada
* **Nome:** `data/g05_camaras_<data_hora>[_<percurso>]/g05_camaras_<data_hora>[_<percurso>]_0.mcap`; o registo fica em `data/offline/<sessão>/...`.
* **Conteúdo:** o vídeo de cada câmara em **JPEG** (`/camara<N>/image_raw/compressed`), só nos trechos, e os trechos em `/processamento/trechos`. Outro formato é recusado (`o bag não está no formato atual (...)`).

### 4.2 Copiar os bags com verificação
Uma cópia pode estragar um bag sem aviso (o tamanho fica certo, mas há blocos danificados). Por isso:
1. **No PC da gravação**, guarde a "impressão digital" de cada bag:
   ```bash
   sha256sum data/g05_camaras_<data_hora>/*.mcap > data/g05_camaras_<data_hora>/sha256.txt
   ```
2. **Envie diretamente do Linux da gravação** (`scp`, disco de rede, ou zip num serviço de transferência), com o `sha256.txt`. Pen ou disco USB: ejete sempre (`sync` antes). Em dual boot, não passe os bags por uma partição NTFS partilhada.
3. **No destino, antes de processar:**
   ```bash
   sha256sum -c data/g05_camaras_<data_hora>/sha256.txt                               # Linux
   certutil -hashfile data\g05_camaras_<data_hora>\g05_camaras_<data_hora>_0.mcap SHA256   # Windows (comparar à mão)
   ```
4. Ponha a pasta da sessão em `data/` (é aí que os scripts procuram o bag).

### 4.3 Preparar o `venv` (apenas na 1.ª vez)
Um `venv` por sistema. O `requirements.txt` instala `opencv-python`, `numpy`, `mcap-ros2-support`, `pyyaml`, `pillow`, `customtkinter`, `tkintermapview`, `matplotlib`, `imageio-ffmpeg` (vídeo MP4) e o `onnxruntime`.

**Linux / macOS:**
```bash
python3 -m venv venv
source venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```
**Windows** (Linha de Comandos):
```
python -m venv venv
venv\Scripts\activate
python -m pip install --upgrade pip
pip install -r requirements.txt
```
* Vem em **CPU**; para **GPU NVIDIA**, veja 4.5 antes de instalar.
* Em cada terminal novo, ative o ambiente (`source venv/bin/activate` ou `venv\Scripts\activate`; aparece `(venv)`).
* Quando o `requirements.txt` ganhar uma biblioteca, instale só essa (`pip install <nome>`), sobretudo num `venv` de GPU.

### 4.4 Processar um bag (`processar_bag.py`)
> **Antes:** o `venv` ativado (4.3) e o bag verificado (4.2). O caminho do bag é relativo à pasta do terminal.

1. **Encontrar o bag:** `find data/ -name "*.mcap"` (Linux / macOS) ou `dir /s /b data\*.mcap` (Windows).
2. **Confirmar as câmaras** (opcional): devem aparecer `/camara5/image_raw/compressed` e `/camara8/image_raw/compressed` (~1800 mensagens por minuto de trecho) e `/processamento/trechos`.
   ```bash
   python -c "from mcap.reader import make_reader; s=make_reader(open('data/<pasta>/<ficheiro>.mcap','rb')).get_summary(); [print(c.topic, s.statistics.channel_message_counts.get(i,0), 'mensagens') for i,c in s.channels.items()]"
   ```
3. **Processar:**
   ```bash
   python offline/processar_bag.py data/<pasta>/<ficheiro>.mcap
   ```
   *(Exemplo: `python offline/processar_bag.py data/g05_camaras_20261124_101500/g05_camaras_20261124_101500_0.mcap`)*

**Em cada imagem:** descodifica o JPEG → corrige a distorção → deteta linhas, área circulável e objetos na imagem corrigida → regista (4.6) → desenha com o `painel.py`, o mesmo do online.

* **Câmaras:** por omissão, todas as do bag, **a 5 à esquerda e a 8 à direita**, cada uma com o seu painel e **espelhada como num retrovisor** (só no desenho, `visual.ESPELHAR`). `--camara 5` / `--camara 8` processa só uma; com as duas, demora o dobro.
* **Bags com problemas:** vazio (`não é um ficheiro MCAP válido`), sem índice (lê até ao corte) ou com blocos estragados (salta-os e diz quantos segundos faltam; copie e verifique de novo, 4.2).
* **Parte 2:** se o bag tiver a estrada (`/estrada/centro`, 3.15), os avisos usam-na (`Estrada da parte 2 (/estrada/centro) no bag: os avisos usam-na`).

**Ligar e desligar cada deteção** (as opções juntam-se; a tecla deixa de calcular, a opção nem carrega o modelo):

| Deteção | Desligar ao arrancar | Tecla | Confiança mínima (omissão) | Mais opções |
|---|---|---|---|---|
| Objetos (YOLO) | `--sem-objetos` | **O** | `--conf-objetos` (0.25) | `--classes-objetos` (5.2.1) |
| Linhas (CLRNet) | `--sem-linhas` | **L** | `--conf-linhas` (0.4) | `--corte-linhas` (5.1.1) |
| Estrada (YOLOP) | `--sem-estrada` | **E** | `--conf-estrada` (classe mais provável) | — |
| Todas | `-v` (só vídeo) | **V** | — | — |

**Teclas:** **Espaço** pausa, **C** correção, **O**/**L**/**E**/**V** deteções, **G** grelha e avisos, **Q**/**Esc** termina. **Sem janela (`--sem-interface`):** o mais depressa possível, com o progresso no terminal (**Espaço** e **Q** no terminal).

**No vídeo:**
* **Painel** de cada câmara: tempo e progresso, câmara e correção (a laranja se não corrigida), o resultado e o tempo de cada modelo, as imagens processadas por segundo e o ritmo da gravação; a vermelho, `REGISTO · trecho N · tempo`.
* **Grelha local e avisos** (à direita): a vista de cima e a coluna **Avisos**, as mesmas do online (5.4); `--sem-grelha` desliga.
* **Cores fixas** (`visual.py`), iguais nos dois modos:

  | Modelo (nome no painel) | Deteta | Desenho | Cor |
  |---|---|---|---|
  | `YOLOP` | área circulável | área semitransparente com o contorno a cheio | verde |
  | `CLRNet` | linhas da estrada | linhas com um contorno escuro fino | amarelo |
  | `YOLOv8n` | objetos | caixa com os cantos reforçados e `classe confiança%` | uma por classe: `car` azul, `truck` índigo, `bus` roxo, `motorcycle` rosa, `bicycle` rosa-claro, `person` vermelho, `traffic light` laranja, `stop sign` laranja-claro |

Todas as opções: 6.1.

### 4.5 Desempenho e GPU
* **CPU** (Ryzen 9 6900HX, sem janela): objetos ~73 ms, linhas ~179 ms, estrada ~224 ms, cerca de 2 imagens/s nas duas câmaras. O offline processa as imagens ao seu ritmo.
* **GPU** (RTX 3050 Ti Laptop, sem janela): objetos ~24 ms, linhas ~24 ms, estrada ~48 ms, decisão ~5 ms. Em corrente, 9,21 imagens/s sem janela e 6,33 com janela. A comparação dos dois PCs está em [Resultados](#resultados).

**Usar a GPU NVIDIA:**
1. `nvidia-smi`: veja `CUDA Version`.
2. No `requirements.txt`, comente `onnxruntime` e descomente **uma** linha de GPU: `onnxruntime-gpu[cuda,cudnn]` (CUDA 13 ou superior) ou `onnxruntime-gpu[cuda,cudnn]==1.26.0` (CUDA 12.x). O extra `[cuda,cudnn]` instala as bibliotecas da NVIDIA pelo `pip`.
3. Crie o `venv` (4.3) ou, se já tinha a versão de CPU:
   ```bash
   pip uninstall -y onnxruntime onnxruntime-directml
   pip install -r requirements.txt
   ```
4. No arranque, as três deteções devem dizer `GPU (CUDA)`.

> **Atenção:** `onnxruntime` e `onnxruntime-gpu` instalados juntos fazem os modelos passar para CPU sem erro. Se ficar lento de repente (linhas e estrada acima de 150 ms com GPU), veja `pip list | grep onnxruntime` (`findstr` no Windows) e, com os dois, desinstale ambos e reinstale só o de GPU:
```bash
pip uninstall -y onnxruntime onnxruntime-gpu
pip install "onnxruntime-gpu[cuda,cudnn]"          # ou ==1.26.0 se o driver for CUDA 12.x
```
* Não use o `onnxruntime-directml` (não corre o modelo das linhas).
* No Windows, o `gpu.py` junta ao `PATH` as bibliotecas cuDNN instaladas no `venv`.
* No arranque, cada modelo corre uma vez numa imagem neutra: se a GPU falhar, passa para CPU com um aviso, e o dispositivo registado é o que fica em uso.

### 4.6 Registar as deteções (trechos)
O `processar_bag.py` guarda as deteções de cada imagem no **formato do online** (3.9), por **trechos**; os trechos de uma execução formam um **ensaio**.
```bash
python offline/processar_bag.py <bag>.mcap                                   # os trechos do online (com janela)
python offline/processar_bag.py <bag>.mcap --sem-interface                   # o mesmo, sem janela (mais rápido)
python offline/processar_bag.py <bag>.mcap --sem-interface --trechos "10-20,35.5-50,60-"   # só estes trechos
python offline/processar_bag.py <bag>.mcap --sem-interface --registar-tudo   # todas as imagens do bag, num só trecho
python offline/processar_bag.py <bag>.mcap --camara 5                        # só a câmara 5
python offline/processar_bag.py <bag>.mcap --pasta-registo outra_pasta       # registos noutra pasta
```
* **Sem opções, os trechos são os do online**, com os mesmos números e instantes.
* **`--trechos`**: em segundos desde o início da sessão (`60-` = até ao fim); as imagens fora deles **saltam-se** sem correr os modelos. `--registar-tudo` = `--trechos 0-`. Um pedaço que atravessa vários trechos do online é cortado nos limites destes (entre eles não há vídeo): por exemplo, `900-940` na sessão de 27/11 dá o trecho 1 (= 13 do online) e o trecho 2 (= 14), cada um com o seu percurso (4.10.2).
* Com as duas câmaras, um só ensaio, com trechos comuns. Desligar um modelo ou a correção a meio fica indicado imagem a imagem.

### 4.7 Onde fica o registo e formato
```
data/offline/<viagem>/camaras5e8_<data_hora>/     (duas câmaras; com uma: camara5_<data_hora>/ ou camara8_...)
    deteccoes.mcap    as deteções de todas as imagens de todos os trechos (de todas as câmaras)
    ensaio.json       bag de origem, câmaras, calibração de cada câmara, modelos e limiares, e a lista de trechos
    trecho_<N>.mp4    (só depois de exportar com o reproduzir_registo.py, 4.8)
```
* **`deteccoes.mcap`**: uma mensagem por imagem em `/camara<N>/processamento/dados_deteccoes` (JSON) e, com a decisão local, os **mesmos tópicos do online** para a grelha e os avisos, com o instante da imagem; o `figura_bag.py` e o `comparar_modos.py` leem o offline como o online. O planeador não corre no offline.

  | Campo | Conteúdo | No online (3.9) |
  |---|---|---|
  | `objetos` | `[{"classe": "car", "confianca": 0.84, "caixa": [x1, y1, x2, y2]}, ...]` | sim |
  | `linhas` | pontos de cada linha, `[[[x, y], ...], ...]` | sim |
  | `estrada_percentagem` | fração da imagem que é área circulável (0 a 1) | sim |
  | `stamp_ns` | instante da imagem no bag original (ns): liga a deteção à imagem | sim |
  | `camara`, `corrigida` | câmara (`"5"` / `"8"`); se as coordenadas são da imagem corrigida | sim |
  | `trecho`, `modelos_ativos` | número do trecho; modelos que correram | não |
  | `estrada_contornos`, `estrada_buracos` | contorno da área circulável | sim |
  | `tempos_ms` | `linhas`, `estrada`, `objetos`, `decisao`, `total` (ms) | sim (e `espera_ms`, `latencia_ms`) |
* **`ensaio.json`**: o necessário para refazer os vídeos (bag, câmaras, calibração, modelos, limiares e o **dispositivo** em uso), os tempos médios (`processamento`: cada passo, `total` e `ciclo`, este com o desenho; `imagens_por_segundo` e `imagens_por_segundo_real`) e cada trecho, com as imagens por câmara e o **resumo dos avisos** (estados, alertas por nível e os de nível 2 ou 3 com o instante). É atualizado ao fim de cada trecho.
* **Tamanho:** ~3 KB por imagem (~300 MB por hora de vídeo de uma câmara).

### 4.8 Rever ou exportar um trecho (`reproduzir_registo.py`)
Refaz o ecrã do `processar_bag.py` a partir de um registo, **sem correr os modelos**: lê as imagens do bag e junta-lhes as deteções com o mesmo `stamp_ns`, a grelha e os avisos registados (vista de cima e coluna dos avisos; `--sem-grelha`: só as câmaras).
```bash
python offline/reproduzir_registo.py                                     # lista os registos e os seus trechos
python offline/reproduzir_registo.py data/offline/<viagem>/<ensaio>             # mostra todos os trechos, por ordem
python offline/reproduzir_registo.py data/offline/<viagem>/<ensaio> --trecho 2  # só o trecho 2 (pode repetir: --trecho 1 --trecho 3)
python offline/reproduzir_registo.py data/offline/<viagem>/<ensaio> --exportar  # grava trecho_<N>.mp4 na pasta do ensaio
python offline/reproduzir_registo.py data/offline/<viagem>/<ensaio> --exportar --sem-interface   # só grava, sem janela
python offline/reproduzir_registo.py data/offline/<viagem>/<ensaio> --camara 8  # registo de duas câmaras: só a câmara 8
python offline/reproduzir_registo.py data/offline/<viagem>/<ensaio> --bag <caminho do .mcap>     # bag mudado de sítio
python offline/reproduzir_registo.py data/offline/<viagem>/<ensaio> --ritmo processamento --exportar   # ao ritmo da análise
```
**Teclas:** **Espaço** pausa, **N** trecho seguinte, **1**/**2**/**3** velocidade (tempo real, 2x e 3x mais lento), **-**/**+** passos de 0.5x, **Q**/**Esc** sai. **Ritmo** (`--ritmo`, na janela e no `.mp4`): `gravacao` (omissão, tempo real); `processamento`, em que cada imagem dura o tempo que levou a processar (`tempos_ms` do registo: a frequência de análise, ~9 imagens/s com GPU e ~2 em CPU); `janela`, o mesmo mais o desenho da janela (como se viu no `processar_bag.py`). O `.mp4` é o mesmo ecrã, em H.264 (abre no PowerPoint; precisa do `imageio-ffmpeg`). Para um só vídeo de vários trechos, com as figuras do relatório: `tools/figura_bag.py --mp4` (3.13).

### 4.9 Juntar dois registos de uma câmara (`juntar_registos.py`)
Junta registos feitos com `--camara 5` e `--camara 8` do mesmo bag num registo de duas câmaras:
```bash
python offline/juntar_registos.py data/offline/<viagem>/camara5_<data_hora> data/offline/<viagem>/camara8_<data_hora>
python offline/juntar_registos.py <registo da 5> <registo da 8> --pasta-registo outra_pasta   # criar noutra pasta
```
Cria `data/offline/<viagem>/camaras5e8_juntado_<data_hora>/`. Os trechos são a **união** (os sobrepostos passam a um só, com os intervalos de cada câmara); onde só uma câmara foi registada, a outra aparece escura.
O registo juntado contém as deteções das duas câmaras. Para demonstrar a grelha e os avisos calculados em conjunto, use um ensaio processado com ambas as câmaras.

### 4.10 Janela de resultados (`gui_resultados.py`)
```bash
python offline/gui_resultados.py                                      # registos em data/offline (abre o mais recente)
python offline/gui_resultados.py data/offline/<viagem>/<ensaio>       # abre logo este registo no Resumo
python offline/gui_resultados.py --pasta-registo outra_pasta          # registos noutra pasta
```
Num registo de duas câmaras escolhe-se **Ambas**, **Câmara 5** ou **Câmara 8**; com as duas, o vídeo fica lado a lado e os veículos contam-se por **instante** (soma das duas).

#### 4.10.1 Tab Resumo
O mesmo resumo do fim do online (3.8), com filtro por trecho e câmara:
* **Vídeo e registo:** bag e origem, câmaras, duração, correção, trechos.
* **Modelos:** limiares, dispositivo (GPU ou CPU), tempos médios e classes do YOLO. A frequência de processamento e o ritmo efetivo, que inclui a janela, aparecem separadamente quando o registo contém ambas as medições.
* **Linhas e área circulável:** linhas por imagem, % sem linhas, área circulável média, mínima e máxima.
* **Deteções por categoria (YOLO):** deteções, média e máximo por imagem, % de imagens e confiança média (contadas imagem a imagem).
* **Veículos por imagem** (com **Ambas**, por instante): média, máximo e % em cada gama de cores do mapa.
* **Avisos:** a % das imagens em cada estado de cada aviso e os alertas por nível; por baixo, os **alertas mais graves** (nível 2 ou 3, no máximo 8) com o instante (mm:ss), o aviso, o lado, a duração e o estado mais grave. Um alerta junta as imagens seguidas do mesmo aviso e lado (a menos de 1 s). Níveis: mudança de faixa 1 ocupada, 2 no ângulo morto ou a aproximar-se; saída de faixa 1 a aproximar, 2 perto, 3 a pisar (+1 com a faixa desse lado ocupada); colisão 1 atenção, 2 aviso, 3 perigo.

#### 4.10.2 Tab Percurso
Sem GPS, o vídeo liga-se ao mapa à mão, por trecho (com GNSS no bag, ver o fim desta secção):

0. **Escolha:** o registo, o trecho (ou «Todos os trechos»), o intervalo entre referências (5 s) e as câmaras.
1. **Trajeto:** as coordenadas de início (`latitude, longitude`, ex. `40.6405, -8.6538`, como no Google Maps) e **Ir**; depois, clique no mapa ponto a ponto, pela ordem do percurso, com pontos suficientes nas curvas («Desfazer ponto», «Limpar»).
2. **Referências:** a janela mostra a imagem em cada múltiplo do intervalo (5, 10, 15 s… desde o início da gravação) e clica-se onde o carro está; o ponto é encostado ao trajeto. **Saltar** se não reconhecer o sítio; **Desfazer** apaga a última; **«Acrescentar curva»** (ou o botão direito) se o trajeto cortar uma esquina.
3. **Mapa, vídeo e intervalos:** o trajeto, o vídeo e a tabela de **intervalos** (tempo, coordenadas, média de veículos e drift); em baixo, o resumo do trecho (distância, duração, velocidade média, veículos, drift). **Run**, **Parar**, **Repetir**.

Cada intervalo tem a cor da **média de veículos por imagem** (`car`, `motorcycle`, `bicycle`, `bus`, `truck`; com as duas câmaras, por instante):

| Média de veículos (arredondada) | 0 | 1–2 | 3–5 | 6 ou mais |
|---|---|---|---|---|
| Cor | verde | amarelo | laranja | vermelho |

* **Posição e drift:** em cada intervalo, a posição parte da referência e avança à velocidade média do trecho; o **drift** é a diferença entre onde a estimativa chegou e a referência seguinte (negativo: o troço em falta fica cinzento).
* **Guardar e carregar:** `trajeto_trecho<N>.json` e `referencias_trecho<N>.json`, na pasta do ensaio.
* Gamas: `GAMAS_VEICULOS` (`registo.py`); cores: `CORES_GAMAS` (`gui_comum.py`); intervalo: `INTERVALO_REFERENCIAS_S` (`gui_resultados.py`). O mapa (OpenStreetMap) precisa de internet.
* **Com GNSS no bag** (parte 2, 3.15): no passo 1 aparece «GNSS no bag: N posições neste trecho» e o botão **Usar o GNSS**, que faz os passos 1 e 2 sozinhos, neste trecho e nos seguintes com GNSS: o trajeto é o caminho do GNSS (um ponto a cada 2 m) e cada referência é a posição do GNSS nesse instante (a mais de 2 s de uma posição, fica saltada). Sem GNSS (ou com o carro parado), fica o modo à mão.

### 4.11 Métricas de desempenho com uma referência marcada à mão
As métricas (precisão, recall, F1, IoU) comparam o processamento com uma **referência**: o que de facto está em cada imagem, marcado à mão.

```
 bag(s) ──▶ anotar_referencia.py: escolhe N imagens ao acaso ──▶ marcação à mão ──▶ docs/referencia/<nome>/anotacoes/*.json
                                   (metade de cada câmara)       (objetos, linhas, estrada
                                                                  e o estado dos 4 avisos)
 metricas_referencia.py: corre o processamento nessas imagens e compara ──▶ docs/referencia/<nome>/metricas.md (tabelas)
                                                                       ──▶ data/referencia/<nome>/*_comparacao.png
```

**1. Escolher e marcar as imagens:**
```bash
python offline/anotar_referencia.py ref1 --bag data/<sessão>/<bag>.mcap --n 60     # cria o conjunto "ref1" e abre a janela
python offline/anotar_referencia.py ref1                                           # continuar mais tarde (abre na 1.ª por marcar)
```
* **Ao acaso:** metade de cada câmara, pelo menos 2 s entre imagens da mesma câmara (`--intervalo-min`), semente fixa (`--semente`). `--bag` repetível, `--camara 5`, `--entre "900-940"` (só essa parte). 50 a 100 imagens chegam.
* A imagem aparece **corrigida** e **sem as deteções**, para não influenciar a marcação. Marca-se **tudo** o que se vê (o que não é marcado conta como "não existe") e o **estado de cada aviso** do lado da câmara; um aviso por marcar não entra nas métricas. **R** mostra a imagem ~1 s antes (para ver a aproximação).

| Modo | Tecla | Rato |
|---|---|---|
| **Objetos** | **O**; classe com **1**–**8** (peão, bicicleta, carro, mota, autocarro, camião, semáforo, STOP) | arrastar: caixa; botão direito: apagar |
| **Linhas** | **L**; **Enter** termina a linha | clique: ponto; botão direito: termina (ou apaga) |
| **Estrada** | **E**; **Enter** fecha o polígono; **B** "buraco" (tira área) | clique: vértice; botão direito: fecha (ou apaga) |
| **Avisos** | **F** mudança de faixa (LIVRE / OCUPADA / SEM_FAIXA), **T** tipo da linha (TRACEJADA / CONTINUA / NAO_VISIVEL), **S** saída de faixa (OK / A_APROXIMAR / PERTO / A_PISAR / SEM_LINHA), **C** colisão (LIVRE / ATENCAO / AVISO / PERIGO); **R** imagem ~1 s antes | clique no menu e na opção |
| Geral | **N** / **Espaço** guardar e seguinte, **P** anterior, **G** seguinte por marcar, **Z** desfazer, **V** ver/esconder, **I** ignorar a imagem, **Q** sair | — |

Cada imagem fica em `docs/referencia/<nome>/anotacoes/<câmara>_<stamp_ns>.json`, no **formato das deteções**; as imagens, em `data/referencia/<nome>/` (lidas de novo dos bags se faltarem).

**2. Calcular as métricas:**
```bash
python offline/metricas_referencia.py ref1                 # tabelas + imagens de comparação
python offline/metricas_referencia.py ref1 --figuras 3     # e copia 3 comparações para docs/img (para o README e o relatório)
python offline/metricas_referencia.py geral --juntar autoestrada estrada   # o geral a partir de dois conjuntos já calculados
```
Corre o processamento do `processar_bag.py` (opções por omissão) em cada imagem marcada; para os avisos, a decisão passa antes pelas imagens das duas câmaras dos **2 s anteriores** (`--contexto-s`), como no vídeo.

| Deteção | Correspondência | Métricas |
|---|---|---|
| Objetos | **IoU ≥ 0,5** com uma caixa marcada da mesma classe | precisão, recall, F1 por classe, categoria e total; % com a classe certa |
| Linhas | como no **CULane**: linhas com 30 px de largura (em 1640 px), a mesma se o IoU for **≥ 0,5** | precisão, recall, F1 |
| Estrada | píxel a píxel | IoU, precisão, recall |
| Mudança de faixa, tipo de linha, saída de faixa, colisão | o estado do lado da câmara (colisão: o nível mais grave dos objetos dessa câmara) | matriz de confusão, acerto, precisão / recall do alerta (OCUPADA; TRACEJADA; A_APROXIMAR, PERTO ou A_PISAR; AVISO ou PERIGO) |

* Resultados em `docs/referencia/<nome>/metricas.md` e `metricas.json`; imagens (original, referência, processamento e lado a lado) em `data/referencia/<nome>/`.
* **Por tipo de estrada e geral:** um conjunto por tipo (`--entre` nos trechos desse tipo); o geral **soma as contagens** guardadas (`--juntar`) e recalcula as percentagens (não é a média das percentagens).
* **Fora do git:** `docs/referencia/` e `data/referencia/`; os números vão para Resultados e as figuras para `docs/img/`.
* **Interpretação:** os modelos foram treinados com câmaras viradas para a frente (secção 5). A marcação dos avisos é uma estimativa a olho: os erros de um nível pesam menos do que os de alerta / sem alerta, que é o que a precisão e o recall do alerta medem.

---

## 5. Modelos de deteção (comuns aos dois modos)

Os três modelos (`src/va_g05/modelos/`; `objetos.py`, `linhas.py`, `estrada.py`) correm em ONNX, com o `onnxruntime` (CPU) ou o `onnxruntime-gpu`, sobre a imagem corrigida e **antes** de qualquer desenho:

```
imagem da câmara ──▶ correção da distorção (secção 2) ──┬──▶ linhas (CLRNet, 5.1)  ──┐
                                                        ├──▶ estrada (YOLOP, 5.3) ──┼──▶ desenho (visual.py) e JSON das deteções
                                                        └──▶ objetos (YOLO, 5.2)  ──┘
```

| | Offline (`processar_bag.py`) | Online (`processar_tempo_real.py`) |
|---|---|---|
| Ligar/desligar cada modelo | `--sem-objetos`, `--sem-linhas`, `--sem-estrada`, `-v`; teclas **O**, **L**, **E**, **V** | correm sempre os três |
| Confiança mínima | `--conf-objetos` (0.25), `--conf-linhas` (0.4), `--conf-estrada` (classe mais provável) | os mesmos valores |
| Classes do YOLO | `--classes-objetos` (por omissão, `CLASSES_ESTRADA` do `objetos.py`) | `CLASSES_ESTRADA` |
| Corte do topo nas linhas | `--corte-linhas` (por omissão, o `corte_linhas` de cada câmara: 0.16 na 5, 0.46 na 8, 5.4.8) | o `corte_linhas` de cada câmara |
| CPU ou GPU | `onnxruntime` ou `onnxruntime-gpu` no `venv` (4.5) | o `scripts/online.sh` (3.3) |

Para mudar um valor por omissão nos dois modos, altere-o no módulo (`CLASSES_ESTRADA` no `objetos.py`, `src/va_g05/modelos/linhas.json` nas linhas).

### 5.1 Linhas da estrada (CLRNet)

**CLRNet ResNet34** treinado no CULane, do [UnLanedet](https://github.com/zkyntu/UnLanedet), em ONNX (`src/va_g05/modelos/linhas.onnx`). Para usar, basta 5.1.1; 5.1.4 só serve para gerar o modelo de novo.

#### 5.1.1 Utilização
```bash
python offline/processar_bag.py <bag>.mcap --camara 5                       # objetos + linhas
python offline/processar_bag.py <bag>.mcap --camara 5 --corte-linhas 0.5    # ignorar a metade de cima da imagem
python offline/processar_bag.py <bag>.mcap --camara 5 --conf-linhas 0.2     # mostrar linhas com menos confiança
python offline/processar_bag.py <bag>.mcap --camara 5 --sem-linhas          # sem as linhas (tecla L no vídeo)
```
* O terminal diz `Deteção de linhas: ATIVADA (CLRNet ResNet34, ..., GPU (CUDA), ...)` e o corte de cada câmara; as linhas aparecem a amarelo.
* **`--corte-linhas`**: o modelo só vê a parte de baixo da imagem (no CULane corta 46% em cima); dado, vale para todas as câmaras (5.4.8).
* **`--conf-linhas`** (0.4): 0.2 a 0.3 mostra linhas de que o modelo duvida, mas também mais linhas falsas.
* Sem o `linhas.onnx` ou o `onnxruntime`, o script avisa e continua sem linhas.

#### 5.1.2 Como funciona
```
processar_bag.py  ──(cada imagem, já sem distorção)──▶  linhas.py  ──▶  src/va_g05/modelos/linhas.onnx (onnxruntime)
                                                          │               + src/va_g05/modelos/linhas.json (parâmetros)
                                                          └──▶  linhas desenhadas na imagem
```
1. **Pré-processamento:** corta o topo (`corte_topo`), redimensiona para 800×320 e divide por 255.
2. **Rede:** 192 propostas de linha, cada uma com 78 valores (confiança, início, ângulo, comprimento e 72 posições x).
3. **Pós-processamento:** confiança ≥ 0.4, NMS (linhas a menos de 50 px de distância média são a mesma) e no máximo 4 linhas. O NMS do UnLanedet (CUDA) foi reescrito em numpy com o mesmo algoritmo e dá o mesmo resultado.

#### 5.1.3 Como o modelo foi gerado
* **Porquê ONNX:** o UnLanedet só funciona em Linux, com versões antigas de Python e PyTorch e CUDA compilado; exportado uma vez, corre em qualquer PC só com o `onnxruntime`.
* **Modelo:** CLRNet ResNet34 do CULane (F1 78.99), pesos `clrnet_model_best_culane.pth` do Model Zoo do UnLanedet (os links do ResNet34 e do ResNet50 estão trocados na tabela; o ficheiro certo confirma-se pelos parâmetros).
* **Ambiente `.venv-exportar`** (fora do git): Python 3.10 pelo `uv`, PyTorch 2.3.1 para CPU e as bibliotecas do UnLanedet com versões fixas. As partes em CUDA (NMS, DCN) não fazem parte da rede e o `exportar_linhas.py` substitui-as por módulos vazios.
* **Verificação:** o ONNX dá a mesma saída e as mesmas linhas do PyTorch (`EXPORTAÇÃO VERIFICADA COM SUCESSO`); o `linhas.json` regista o modelo, os pesos, a origem e a data.

#### 5.1.4 Gerar o modelo de novo (só se necessário)
Só para trocar de modelo ou recuperar o `linhas.onnx` (cada versão soma ~88 MB ao histórico do git). O UnLanedet é clonado **fora** do repositório.

**Linux (Ubuntu):**
```bash
curl -LsSf https://astral.sh/uv/install.sh | sh                 # instalar o uv (uma vez); abrir um terminal novo
cd <pasta que contém o repositório> && git clone https://github.com/zkyntu/UnLanedet
cd <pasta do repositório>
uv venv --seed --python 3.10 .venv-exportar
source .venv-exportar/bin/activate
pip install torch==2.3.1 torchvision==0.18.1 --index-url https://download.pytorch.org/whl/cpu
pip install "setuptools<70" wheel
pip install "numpy==1.23.1" "scipy==1.10.1" "protobuf==4.25.5"
pip install fvcore cloudpickle omegaconf hydra-core "shapely==2.0.6" "scikit-image==0.21.0" "scikit-learn==1.3.2" "imgaug==0.4.0" p_tqdm tensorboard "timm==1.0.9" einops "opencv-python==4.8.1.78" "onnx==1.16.2" "onnxruntime==1.18.1" "numpy==1.23.1" "scipy==1.10.1" "protobuf==4.25.5"
pip install --no-build-isolation --no-deps "albumentations==0.4.6"
python -c "import numpy, scipy, cv2, imgaug, albumentations, torch, onnx, onnxruntime; print('numpy', numpy.__version__, '| torch', torch.__version__, '| tudo ok')"
python tools/exportar_linhas.py --unlanedet ../UnLanedet
deactivate
```

**Windows** (Linha de Comandos):
```
pip install uv
cd <pasta que contém o repositório>
git clone https://github.com/zkyntu/UnLanedet
cd <pasta do repositório>
uv venv --seed --python 3.10 .venv-exportar
.venv-exportar\Scripts\activate
pip install torch==2.3.1 torchvision==0.18.1 --index-url https://download.pytorch.org/whl/cpu
pip install "setuptools<70" wheel
pip install "numpy==1.23.1" "scipy==1.10.1" "protobuf==4.25.5"
pip install fvcore cloudpickle omegaconf hydra-core "shapely==2.0.6" "scikit-image==0.21.0" "scikit-learn==1.3.2" "imgaug==0.4.0" p_tqdm tensorboard "timm==1.0.9" einops "opencv-python==4.8.1.78" "onnx==1.16.2" "onnxruntime==1.18.1" "numpy==1.23.1" "scipy==1.10.1" "protobuf==4.25.5"
pip install --no-build-isolation --no-deps "albumentations==0.4.6"
python -c "import numpy, scipy, cv2, imgaug, albumentations, torch, onnx, onnxruntime; print('numpy', numpy.__version__, '| torch', torch.__version__, '| tudo ok')"
python tools/exportar_linhas.py --unlanedet ..\UnLanedet
deactivate
```
* O `python -c ...` deve mostrar `numpy 1.23.1 | torch 2.3.1+cpu | tudo ok`. **Não atualize** as bibliotecas do `.venv-exportar`. Se a instalação falhar no Windows, use o WSL2 e os passos de Linux.
* O `exportar_linhas.py` descarrega os pesos para `pesos/` (fora do git), exporta `linhas.onnx` e `linhas.json` e verifica a exportação; `--imagem <png>` grava um teste com as linhas. Outros modelos: `--modelo clrernet_r34` ou `clrnet_r50`.
* No fim deve aparecer **`EXPORTAÇÃO VERIFICADA COM SUCESSO`**; faça commit do `linhas.onnx` e do `linhas.json`.

#### 5.1.5 Condições de utilização e limitações
Treinado no CULane (câmara no carro, virada para a frente), só funciona bem em imagens parecidas:
* **Câmara virada para a frente**, à altura de um carro e alinhada com a estrada, com o **horizonte a meio da imagem ou acima**; noutra montagem, ajuste o corte (nas câmaras laterais: 5.4.8).
* **Deteta** linhas pintadas **no sentido da estrada** (contínuas ou tracejadas), até 4; **não deteta** linhas atravessadas (passadeiras, paragem), setas ou outras marcas; lancis e bermas só às vezes, com confiança baixa.
* Fora destas condições, é preciso afinar o modelo com imagens próprias e exportá-lo de novo (5.1.4).

### 5.2 Objetos (YOLO)

**YOLOv8n** em ONNX (`src/va_g05/modelos/objetos.onnx`, ~12,3 MB), pré-treinado no COCO (80 classes).

#### 5.2.1 Utilização
```bash
python offline/processar_bag.py <bag>.mcap --camara 5                       # com objetos (e linhas e estrada)
python offline/processar_bag.py <bag>.mcap --camara 5 --conf-objetos 0.5    # só objetos com confiança >= 0.5
python offline/processar_bag.py <bag>.mcap --camara 5 --sem-objetos         # sem objetos (tecla O no vídeo)
python offline/processar_bag.py <bag>.mcap --camara 5 --classes-objetos "car,truck,traffic light"   # só estas classes
python offline/processar_bag.py <bag>.mcap --camara 5 --classes-objetos todas                       # as 80 classes
```
* **Classes:** por omissão, só as de estrada: `person`, `bicycle`, `car`, `motorcycle`, `bus`, `truck`, `traffic light` e `stop sign` (`CLASSES_ESTRADA`). `--classes-objetos` aceita nomes do COCO separados por vírgulas; um nome errado mostra a lista.
* **`--conf-objetos`** (0.25, o padrão do YOLOv8): 0.5 esconde as deteções duvidosas.

#### 5.2.2 Como funciona
1. **Pré-processamento:** *letterbox* para 640×640, BGR → RGB, divide por 255.
2. **Rede:** 8400 propostas de 84 valores (caixa e as 80 classes).
3. **Pós-processamento:** filtra pela confiança e pelas classes, NMS por classe (`cv2.dnn.NMSBoxes`), coordenadas da imagem original; os nomes vêm dos metadados do ONNX.

#### 5.2.3 Trocar de modelo
Para mais precisão (e menos velocidade), exporte outra variante num ambiente à parte e substitua o `objetos.onnx` (sem mudar código):
```bash
pip install ultralytics onnx onnxslim
python -c "from ultralytics import YOLO; YOLO('yolov8s.pt').export(format='onnx', imgsz=640, opset=17, simplify=True)"
```

#### 5.2.4 Condições de utilização e limitações
* Funciona com **qualquer posição da câmara** (o COCO tem fotografias de todos os ângulos).
* Objetos pequenos (menos de ~30 px), distantes ou tapados detetam-se pior; classes parecidas confundem-se (carrinha como `truck`); pouca luz e reflexos pioram.
* Usado tal como vem pré-treinado; só conhece o `stop sign` como sinal.

### 5.3 Estrada / área circulável (YOLOP)

**YOLOP** em ONNX (`src/va_g05/modelos/estrada.onnx`): a **área circulável**, pintada a verde.

#### 5.3.1 Utilização
```bash
python offline/processar_bag.py <bag>.mcap --camara 5                  # objetos + linhas + estrada
python offline/processar_bag.py <bag>.mcap --camara 5 --conf-estrada 0.9   # só a estrada de que o modelo tem mais certeza
python offline/processar_bag.py <bag>.mcap --camara 5 --sem-estrada         # sem a estrada (tecla E no vídeo)
```
* **`--conf-estrada`**: por omissão, um píxel é estrada se essa pontuação for a maior; com 0.9, só se for pelo menos 0.9. O efeito é pequeno, porque as pontuações são quase sempre perto de 0 ou de 1.
* É o modelo mais pesado (4.5); se não precisar, `--sem-estrada` ou a tecla **E**.

#### 5.3.2 Como funciona
* [YOLOP](https://github.com/hustvl/YOLOP) (licença MIT), treinado no BDD100K; o `weights/yolop-640-640.onnx` dos autores, sem alterações. Usa-se **só a área circulável** (`drive_area_seg`); os objetos são do YOLOv8 e as linhas do CLRNet.
* *Letterbox* para 640×640, RGB, normalização do ImageNet; a classe mais provável em cada píxel, ao tamanho da imagem.

#### 5.3.3 Condições de utilização e limitações
* **Câmara virada para a frente**, como no BDD100K; noutras posições piora (pode marcar o passeio como estrada).
* **"Área circulável" não é todo o asfalto:** é sobretudo a faixa do veículo e as faixas para onde pode mudar.
* Bordas aproximadas; pode falhar em sombras fortes ou pisos invulgares (empedrado, terra). Não diz em que faixa vai o veículo.

### 5.4 Decisão local: posição das câmaras, grelha local, planeador e avisos

Para o carro decidir é preciso saber **onde** está cada coisa à volta dele e **se se aproxima**. Todos os grupos publicam a **grelha de ocupação local**, usada por um **planeador A\*** comum. As câmaras do G5 fazem de **retrovisores** e dão **três avisos**, com o mesmo código no online e no offline (`decisao.py`):

| Aviso | Pergunta | Com que informação | Módulo |
|---|---|---|---|
| **Mudança de faixa** | posso mudar para a esquerda / direita? | veículos na faixa ao lado, do ângulo morto até 20 m atrás, e os que se aproximam | `aviso_faixa.py` (5.4.3) |
| **Saída de faixa** | o carro está a sair da sua faixa? | as linhas da própria faixa, projetadas no chão | `aviso_saida_faixa.py` (5.4.4) |
| **Colisão** | algum veículo ou peão vai embater no carro? | o tempo até contacto de cada objeto e a faixa onde está | `aviso_colisao.py` (5.4.5) |

```
 imagem (5 | 8) ──▶ YOLOP, YOLO, CLRNet ──▶ projeção no chão (geometria.py, chão plano) ──▶ grelha local (grelha_local.py)
                     │                         ▲ posição da câmara no carro                 │ /g05/grelha_local ──▶ planeador A*
                     │                         │ src/va_g05/config/montagem_camaras.yaml                │                       (src/va_planeamento)
                     │                         └── /tf_static                                ▼
                     │                     linhas da faixa ──▶ faixas (pelas linhas, ou pelo centro) ──┬─▶ mudança de faixa  /g05/aviso_faixa
                     └── caixas do YOLO ──▶ seguimento entre imagens + tempo até contacto (seguimento.py) ├─▶ saída de faixa    /g05/aviso_saida_faixa
                                                                                                      └─▶ colisão           /g05/aviso_colisao
```

**Distâncias e velocidades:** a câmara não as mede. Os avisos usam **posições aproximadas no chão** (calibração + montagem + chão plano), só para saber **em que faixa** está cada coisa (por cada píxel de erro, ~0,1 m a 10 m e ~0,6 m a 25 m), e o **tempo até contacto** (TTC), pelo ritmo a que a caixa cresce na imagem (5.4.5).

#### 5.4.1 A grelha local
* Uma **vista de cima** à volta do carro, em quadrados de **0,2 m**, no `base_link` (x para a frente, y para a esquerda, origem no chão ao centro do eixo traseiro), com **-1** (desconhecido), **0** (livre) ou **100** (ocupado).
* Com a **posição da câmara no carro**, a **calibração** e o **chão plano**, cada píxel abaixo do horizonte dá um ponto do chão (`geometria.py`).
* **Livre / ocupado** (`grelha_local.py`): cada quadrado é projetado na imagem e lê-se a máscara do YOLOP; cada veículo ou peão do YOLO dá uma "pegada" a partir do meio da base da caixa, **alinhada com a estrada**, com as dimensões típicas (carro 1,8 x 4,5 m, camião 2,5 x 8 m, autocarro 2,6 x 10 m, mota 0,8 x 2 m, bicicleta 0,7 x 1,8 m, peão 0,6 x 0,6 m). **Desconhecido:** o que nenhuma câmara vê (entre 2,5 m e 25 m, abaixo do horizonte, não tapado por um veículo).
* As **linhas** não entram na grelha (atravessam-se numa mudança de faixa); aparecem a amarelo na vista de cima. As duas câmaras juntam-se: ocupado ganha a livre, livre ganha a desconhecido.

#### 5.4.2 Posição das câmaras: `src/va_g05/config/montagem_camaras.yaml`
A rotação e a inclinação foram **medidas no vídeo real** (5.4.8); a posição (`x`, `y`, `z`) é estimada e **deve ser medida no carro**:

| Campo (por câmara: `"5"` esquerda, `"8"` direita) | Valor | Significado |
|---|---|---|
| `lado`, `sentido` | `esquerda` / `direita`; `tras` | de que lado está e para onde olha antes de rodar |
| `x`, `y`, `z` | 1.55, ±0.60, 1.75 m | posição no `base_link` |
| `rotacao_para_fora_graus` | 20,5 (5) / 20,25 (8) | yaw, a partir de "olhar para trás" |
| `inclinacao_baixo_graus` | 16,25 (5) / 15,25 (8) | pitch |
| `rotacao_eixo_graus` | 0 | roll |
| `mascara_carro` | contorno em píxeis (imagem corrigida) | a parte da imagem que mostra o **próprio carro**: as células lá ficam desconhecidas e as caixas do YOLO com mais de metade lá dentro não contam |

Outros campos: `frame_carro` (`base_link`), `carro` (frente 3,0 m, trás -0,6 m, largura 1,5 m) e `grelha` (0,2 m; x de -30 a 10 m, porque as câmaras olham para trás; y de -10 a 10 m; `distancia_maxima`, `distancia_minima`, `validade_s`).

**Referenciais** (`/tf_static`, REP-103/105):
```
base_link ──▶ camara5_link ──▶ camara5      (camara<N>_link: x ao longo do eixo ótico, y à esquerda, z para cima)
          └─▶ camara8_link ──▶ camara8      (camara<N>: referencial ótico, o frame_id das imagens do usb_cam:
                                             z ao longo do eixo ótico, x para a direita, y para baixo na imagem)
```
Confirma-se no Docker com `ros2 run tf2_ros tf2_echo base_link camara5`.

#### 5.4.3 Faixas e aviso de mudança de faixa (`aviso_faixa.py`)
**Porque não é o planeador a decidir:** o A\* procura um caminho até um objetivo **à frente**, mas estas câmaras olham **para trás**: a zona à frente fica desconhecida e um veículo atrás, na faixa ao lado, nunca está no caminho (numa cena sintética, o planeador deu o mesmo estado com a faixa livre, com um carro 10 m atrás e com um carro no ângulo morto). A pergunta é a de um retrovisor: há um veículo na faixa ao lado, junto ao carro ou a aproximar-se por trás?

**Onde está a faixa ao lado** (`modo_faixa`):

| `modo_faixa` | Como |
|---|---|
| `centro` | supõe o carro no centro da sua faixa e faixas de `largura_faixa` (3,5 m); erra se o carro estiver fora do centro |
| `linhas` | usa as **linhas detetadas** projetadas no chão (ajustadas a retas, suavizadas no tempo e guardadas 1,5 s quando a deteção falha); sem linhas desse lado, `SEM_INFORMACAO` |
| `estrada` (parte 2) | a **estrada** de outro grupo (`/estrada/centro`) em **coordenadas de Frenet** (`estrada_local.py`, com `va_manobras.estrada`): cada célula e objeto passam a (s, d); a faixa ao lado é d de 1,75 a 5,25 m e a zona vai de s = −20 a 2 m. Segue a faixa **também nas curvas**; sem estrada recente, `SEM_INFORMACAO (sem estrada)` |
| `auto` (omissão) | `estrada` quando há estrada recente; senão `linhas` quando há linhas desse lado, `centro` quando não há |

A coluna **Avisos** diz a forma usada de cada lado (`pelas linhas`, `pelo centro`, `pela estrada`). Numa curva atrás do carro (`test_estrada.py`), sem a estrada um carro na **nossa** faixa dá a esquerda OCUPADA e a colisão "à esquerda" (errado); com a estrada, o carro está "atrás" (certo).

**Estados** (de cada lado: a faixa ao lado, de 2 m à frente a 20 m atrás, e os seus veículos até 30 m atrás):

| Estado | Quando | Para a mudança de faixa |
|---|---|---|
| **LIVRE** | a zona é bem vista, é circulável, não tem veículos e nenhum se aproxima depressa | não vem ninguém; **se pode mudar** depende da linha (abaixo) |
| **OCUPADA** | um veículo ou peão na zona (`a 10 m atrás`, `no ângulo morto`), ou um veículo dessa faixa que chega em menos de `ttc_mudanca_s` (4 s); mantém-se `manter_ocupada_s` (1,5 s) depois de deixar de ser visto | **não** mudar |
| **SEM_FAIXA** | a zona vista é sobretudo não circulável (passeio, berma) | não há faixa desse lado |
| **SEM_INFORMACAO** | as câmaras veem pouco da zona, ou não há linhas no modo `linhas` | **não** mudar |

**Saída** `/g05/aviso_faixa` (`std_msgs/String`, JSON, um por imagem processada):
```json
{"stamp_ns": 1795522251000000000,
 "esquerda": {"estado": "OCUPADA", "faixa": "linhas", "zona": [[2.0, 1.25], [2.0, 4.75], [-20.0, 4.75], [-20.0, 1.25]],
              "distancia_m": -8.3, "angulo_morto": false, "aproximacao_rapida": true,
              "a_aproximar": {"ttc_s": 2.4, "classe": "car", "x": -8.3}, "vista": 0.73, "vista_angulo_morto": 0.52},
 "direita":  {"estado": "LIVRE", "faixa": "linhas", "tipo_linha": "tracejada", "pode_mudar": true, "zona": [...],
              "vista": 0.83, "vista_angulo_morto": 0.52}}
```
`tipo_linha`: `continua`, `tracejada` ou `null`; `pode_mudar` (só em LIVRE): `true`, `false` ou `null`; `distancia_m`: o x do veículo mais próximo (negativo = atrás); `a_aproximar`: o veículo que chega primeiro.

**Pode mudar? O tipo da linha** (`tipo_linha.py`). O CLRNet dá a posição das linhas, não o tipo. A linha da própria faixa é percorrida no chão, de 0,2 em 0,2 m, de 2 a 22 m atrás; cada ponto é "pintado" se for pelo menos 25 níveis mais claro do que o asfalto a 0,4 m para cada lado, e só contam pontos com estrada dos dois lados (para não confundir um lancil com pintura):
* **contínua** (`NÃO PODE MUDAR`): pelo menos 80% pintada, com um troço de 10 m ou mais e sem interrupções de 1 m ou mais;
* **tracejada** (`PODE MUDAR`): 20 a 70% pintada, com pelo menos dois traços (0,6 a 6 m) e um intervalo;
* **não se sabe**: menos de 4 m de linha vista, pouca pintura, ou outro padrão.

O tipo vem das imagens dos **últimos 2 s** (pelo menos duas a concordar, nenhuma a contradizer) e só se mostra em LIVRE. Na dúvida, a regra é "não se sabe", nunca "pode mudar".

**Limitações:**
* **Só há tipo com linha do CLRNet desse lado**; na câmara 8 (corte de 46%) só se vê a linha até ~7 m atrás, e na autoestrada os traços são compridos para os ~14 m de linha vistos: fica quase sempre "não se sabe".
* **Só se vê a linha atrás do carro**: à frente, onde se vai mudar, pode ser outra.
* **Tracejada diz que a mudança é permitida, não que é segura:** numa estrada de dois sentidos, as câmaras não veem quem vem de frente (o painel di-lo).
* **Estrada sem segunda via:** lancil, passeio ou rail dão `SEM FAIXA`; asfalto que não é faixa (berma larga, zebrado, sentido contrário) pode dar `LIVRE`, e aí é o tipo da linha que avisa. Carros estacionados dão `OCUPADA` (conservador).
* **Veículo que nos ultrapassa:** ao chegar junto do carro sai pela borda da imagem e deixa de ser visto enquanto ainda está ao lado; daí o `manter_ocupada_s`.
* Sem o pisca, a resposta mostra-se sempre.

#### 5.4.4 Aviso de saída de faixa (`aviso_saida_faixa.py`)
Cada câmara vê a **linha da própria faixa junto ao carro** (a primeira quase paralela, a menos de `distancia_max_m`, 2,5 m), ajustada a uma reta. Daí a **distância à linha** (do lado do carro, no ponto mais perto) e o **tempo até à linha** (TLC: a distância a dividir pelo ritmo a que diminui no último segundo).

| Estado (de cada lado) | Quando |
|---|---|
| **A_PISAR** | a linha está debaixo do carro (distância ≤ 0) |
| **PERTO** | a menos de `limiar_perto_m` (0,3 m) |
| **A_APROXIMAR** | a menos de `tlc_aviso_s` (1 s) de lhe chegar |
| **OK** | longe e sem se aproximar (ex. `OK (1.0 m)`) |
| **SEM_LINHA** | nem a linha nem a berma desse lado são vistas a menos de 2,5 m |

* **Sem linha do CLRNet, a berma** (`usar_berma`): a borda da área circulável do YOLOP, procurada na grelha (2 a 10 m atrás) e ajustada a uma reta quase paralela, com salvaguardas contra falhas do YOLOP junto ao carro. O texto diz a fonte (`OK (1.4 m, berma)`). No vídeo real, a berma aumenta as imagens com uma linha (por exemplo, de 3% para 22% do lado direito na autoestrada; de 26–40% para 58–70% nos trechos urbanos), sem dar alertas falsos.
* Com a faixa desse lado **OCUPADA**, a saída é **perigo**: `PERTO (0.1 m) + FAIXA OCUPADA`. Sem o pisca, dispara também numa mudança voluntária.

**Parte 2:** sem a linha desse lado, mas com a estrada (3.15), a linha é a borda da faixa pela estrada e o JSON diz `"fonte": "estrada"`. Ordem: linhas detetadas, berma, estrada, todas até `distancia_max_m`.

**Saída** `/g05/aviso_saida_faixa` (JSON): `{"stamp_ns": ..., "esquerda": {"estado": "PERTO", "distancia_m": 0.21, "tlc_s": 0.7, "perigo": false, "linha": [a, b]}, "direita": {...}}` (`linha`: a reta y = a + b·x, no `base_link`).

#### 5.4.5 Aviso de colisão (`aviso_colisao.py`, `seguimento.py`)
O risco vem do **tempo até contacto** (TTC) de cada objeto, sem medir distâncias nem velocidades:
1. **Seguimento:** cada caixa do YOLO associa-se à da imagem anterior da mesma câmara que mais se lhe sobrepõe (IoU).
2. **TTC:** um objeto que se aproxima fica maior; com s = altura da caixa, **TTC = s / (ds/dt) = 1 / (d ln s / dt)**, por mínimos quadrados de ln(s) no último 1,5 s. Usa-se a altura (de lado, a largura inclui o comprimento); caixas cortadas em cima ou em baixo não contam.
3. **Zona** (com a estrada, em Frenet: a própria faixa é |d| < 1,75 m): **atrás** (a própria faixa), **esquerda** / **direita** (as faixas ao lado) ou **fora** (não dá aviso).
4. **Quem vem atrás, na mesma faixa**, aparece cortado na borda da imagem do lado do carro: a distância sai da altura da caixa (carro 1,5 m, camião e autocarro 3 m). Mais perto, a barra do tejadilho tapa-o (é o papel do LiDAR traseiro, 5.4.10).
5. **Quem já está ao lado** aparece cortado pela borda de fora: a base da caixa dá o lado do veículo virado para o carro, e o centro fica meia largura para lá.

| Nível | Quando |
|---|---|
| **PERIGO** | TTC ≤ `ttc_perigo_s` (1,5 s) numa zona de interesse, ou sem posição mas já muito perto |
| **AVISO** | TTC ≤ `ttc_aviso_s` (3 s) numa zona de interesse |
| **ATENCAO** | um veículo na própria faixa a menos de 8 m (`segue colado`) |
| **LIVRE** | nada disto |

Um objeto que se afasta não tem TTC (com o carro a andar, os objetos parados não dão aviso). No ecrã, os objetos com aviso têm a caixa grossa na cor do nível e o TTC.

**Saída** `/g05/aviso_colisao` (JSON): `{"stamp_ns": ..., "estado": "AVISO", "zona": "atras", "objeto": {"classe": "car", "camara": "5", "ttc_s": 2.3, "x": -14.2, "y": 0.1, "id": 7}, "zonas": {...}, "objetos": [{"id", "classe", "categoria", "caixa", "conf", "ttc_s", "n", "x", "y", "camara", "stamp_ns", "zona", "nivel"}, ...]}`.

**Limites do TTC com a câmara:** precisa de várias imagens do mesmo objeto (em CPU, no online, reage tarde; com GPU ou no offline, funciona); o tremor das caixas dá erros de 10 a 20%; o mesmo veículo nas duas câmaras conta duas vezes.

#### 5.4.6 Planeador A\* comum (`src/va_planeamento`)
* O `va_planeamento` do `va-projeto-g00`, **sem alterações** (com os testes, que correm no CI).
* Serviço **`planeador`**: `local_astar --ros-args -r __ns:=/g05 --params-file .../va_g05/config/params.yaml` (objetivo 25 m à frente, inflação 1 m, desconhecido livre). Lê `/g05/grelha_local` e publica `/g05/estado` (`LIVRE`, `DESVIO <m>` ou `BLOQUEADO`), `/g05/caminho_local` e `/g05/zona_proibida`.
* Com estas câmaras não decide a mudança de faixa (5.4.3); corre para cumprir o contrato comum e para quando houver informação à frente do carro.

#### 5.4.7 Onde aparece
* **Online:** a grelha e os avisos a cada imagem processada; o terminal mostra cada mudança de estado (`[01:15.0] Colisão: AVISO (car atrás, TTC 2.3 s)`); o visualizador mostra a vista de cima e a coluna **Avisos**, o RViz a grelha, o TF e o caminho; nos trechos, tudo fica no bag.
* **Offline:** a mesma grelha e os mesmos avisos (sem o planeador); **G** mostra/esconde, `--sem-grelha` desliga; o resumo dos avisos vai para o `ensaio.json`.
* **Vista de cima:** frente do carro para cima; cinzento = desconhecido, claro = livre, vermelho escuro = ocupado; o carro a verde, as câmaras a laranja, as linhas a amarelo, a faixa ao lado na cor do aviso (verde LIVRE, vermelho OCUPADA, laranja SEM FAIXA, cinzento SEM INFORMAÇÃO) e os objetos seguidos (com o TTC).

#### 5.4.8 Afinar a montagem
**Como foi medida (vídeo de 27/11):**
* **Rotação e inclinação:** o ponto de fuga das linhas retas da estrada é a direção do carro na imagem. A mediana em ~300 imagens por câmara deu 20,5° para fora e 16,25° para baixo (5), e 20,25° e 15,25° (8); com estes valores, as linhas projetadas saem paralelas ao carro.
* **`mascara_carro`:** a mediana das imagens de cada câmara mostra só o que não muda (o próprio carro); sem ela, ~1/3 das caixas do YOLO eram o próprio carro e havia muitos `OCUPADA` e `SEM_FAIXA` falsos.
* **Corte do topo no CLRNet (`corte_linhas`):** o CLRNet foi treinado a ignorar os 46% de cima (o céu, no CULane); nestas câmaras o horizonte está a 12% (5) e 19% (8) da imagem, e cada uma vê a estrada de forma diferente. O corte foi afinado para cada câmara: **16% na câmara 5 e 46% na câmara 8**. Percentagem de imagens com a linha da própria faixa (a 0,5 a 3 m do carro), em ~250 imagens por câmara:

  | Corte | 0.12 | 0.16 | 0.20 | 0.25 | 0.30 | 0.35 | 0.40 | 0.46 (CULane) |
  |---|---|---|---|---|---|---|---|---|
  | Câmara 5 (esquerda) | 10% | **13%** | 11% | 6% | 3% | 2% | — | 1% |
  | Câmara 8 (direita) | 6% | 6% | — | 7% | 11% | 13% | 25% | **28%** |
  | Câmara 5, autoestrada (trecho 3) | 42% | **50%** | 42% | 12% | 2% | 0% | — | 0% |
  | Câmara 8, autoestrada (trecho 3) | 0% | 0% | — | 0% | 2% | 0% | 0% | **0%** |

* **Cada câmara só dá as linhas do seu lado** (a câmara 5 dava linhas falsas à direita, junto à barra do tejadilho).
* Com outra montagem, refaça as medições ou afine com a vista de cima.

**Afinar com a vista de cima:** numa estrada reta, as linhas projetadas (amarelo) devem sair **paralelas ao carro** e a ~**3,5 m** umas das outras. Se **abrem ou fecham** com a distância, a inclinação ou a altura (`z`) estão erradas; se são paralelas mas **tortas**, a rotação para fora; se a **distância entre elas** está errada, a altura. Corrija o `montagem_camaras.yaml` e volte a correr o `processar_bag.py`; com a montagem certa, a saída de faixa dá ~1 m de cada lado ao centro da faixa.

#### 5.4.9 Limitações
* **Chão plano:** em subidas, descidas ou lombas, as posições no chão ficam erradas.
* **Modelos treinados com câmaras viradas para a frente:** o YOLOP e o CLRNet sofrem mais do que o YOLO; sem linhas laterais, a saída de faixa dá `SEM LINHA`.
* As pegadas usam dimensões típicas e supõem o veículo alinhado com a estrada; a precisão piora com a distância (daí os 25 m) e depende da montagem.
* **Mudança de faixa:** não vê a segunda faixa ao lado nem veículos muito rápidos a mais de 30 m. **Saída de faixa:** sem o pisca, não distingue uma mudança voluntária. **Colisão:** os limites do TTC (5.4.5).
* A estrada da parte 2 (`/estrada/centro`) já resolve a de supor a estrada reta junto ao carro (5.4.3).

#### 5.4.10 Complementar os avisos com outros sensores (parte 2)
As câmaras dizem **o quê** e **em que faixa**, mas não medem distâncias nem velocidades. Os outros sensores chegam como tópicos ROS no mesmo `ROS_DOMAIN_ID`, com o TF para o `base_link` e o mesmo relógio (NTP, 3.12), e juntam-se pelo instante (`header.stamp`).

| Aviso | Sensor | O que resolve | Como se junta |
|---|---|---|---|
| Mudança de faixa | **LiDAR / radar traseiro** | distância e velocidade **medidas** até 50–100 m, também de noite | **na grelha**: a grelha do LiDAR junta-se à das câmaras célula a célula (`grelha_local.py`); **nos objetos**: cada aglomerado é projetado na imagem (`geometria.py`) e associado à caixa do YOLO, ficando com a posição e a velocidade do LiDAR e a classe da câmara |
| Mudança de faixa | **Velocidade e pisca** (CAN, odometria + GNSS) | quando a mudança é pedida; objetos parados | aviso **ativo** só com o pisca desse lado; `ttc_mudanca_s` cresce com a velocidade |
| Saída de faixa | **Câmara da frente** (outro grupo) | as linhas **à frente** do carro: orientação e curvatura | as linhas no `base_link` entram no mesmo ajuste (`EstimadorFaixas`), com mais peso à câmara que as vê mais perto |
| Saída de faixa | **IMU / odometria e pisca** | TLC logo na primeira imagem; saída intencional sem aviso | velocidade lateral = v · sin(ângulo da linha); TLC = distância / velocidade lateral; com o pisca, só o perigo |
| Saída de faixa | **LiDAR de 4 feixes** | estradas **sem linhas** pintadas | o lancil (degrau de 10–15 cm) entra no estimador como "limite da estrada" |
| Colisão | **LiDAR / radar traseiro** | **TTC medido** (distância / velocidade de aproximação); um só objeto nas duas câmaras; objetos cortados | associação objeto a objeto e seguimento no `base_link` (por exemplo, filtro de Kalman); o `ttc_s` vem do LiDAR quando há associação |
| Colisão | **Velocidade do carro** | separar o que se move do que está parado (colisão traseira num semáforo) | velocidade absoluta = relativa + a do carro; limiares e `segue colado` em segundos (regra dos 2 segundos) |

**No código:** o `decisao.DecisaoLocal` passa a receber também essas medições (um `atualizar_lidar(pontos ou objetos, t_ns)` e o estado do carro: velocidade, taxa de viragem, pisca); os avisos ficam iguais por fora (os mesmos tópicos e estados), com valores melhores.

**Já feito:** estrada em Frenet (`DecisaoLocal.atualizar_estrada`), **LiDAR 3D frontal do G01** (`lidar_frontal.py` + `aviso_ultrapassagem.py`, [docs/integracao_lidar_frontal.md](docs/integracao_lidar_frontal.md)) na grelha frontal, colisão frontal e ultrapassagens (`/g05/aviso_ultrapassagem`), e **GNSS/ESKF 3D + Odometria + direção CAN + rota do G07** (`estado_veiculo.py`, [docs/integracao_gnss_odom.md](docs/integracao_gnss_odom.md)) adaptando distâncias/TTC à velocidade, distinguindo obstáculos parados, suprimindo saídas a baixa velocidade, alimentando `/g05/objetivo` e o mapa Percurso offline. **Por fazer:** pisca (CAN) e testes de campo em conjunto.

---

## 6. Referência rápida: comandos, opções, teclas e pastas

### 6.1 Comandos e opções

**Preparação**

| Comando | Opções (valor por omissão) |
|---|---|
| `python tools/calibrar_astra.py` (2.1) | `--camara 5\|8` (obrigatório); `--listar`; `--cam N` (0); `--largura`, `--altura`, `--fps` (640, 480, 30); `--mjpg`; `--colunas`, `--linhas` (cantos internos: 9, 6); `--quadrado`, `--unidade` (25, mm); `--auto`; `--frames-estaveis` (8), `--limiar-movimento` (1.5 px); `--novidade` (0.2); `--intervalo` (1.0 s); `--nitidez-min` (30); `--k-coeficientes` (2); `--zero-tangente`; `--alpha` (0: recorta as bordas pretas); `--erro-max` (1.0 px); `--preview-largura` (960); `--saida` (`calibracoes`) |
| `python tools/exportar_linhas.py` (5.1.4, no `.venv-exportar`) | `--unlanedet <pasta>` (obrigatório); `--modelo` (`clrnet_r34`, `clrnet_r50`, `clrernet_r34`); `--pesos <.pth>`; `--imagem <png>`; `--saida` (`src/va_g05/modelos`); `--opset` (17) |

**Modo offline (`venv`)**

| Comando | Opções (valor por omissão) |
|---|---|
| `python offline/processar_bag.py <bag>.mcap` (4.4) | `--camara 5`, `8`, `5,8` ou `todas` (todas as do bag); `--calib <.yaml>` (só com uma câmara); `--sem-correcao`; `--sem-objetos`, `--sem-linhas`, `--sem-estrada`, `-v` (só vídeo); `--conf-objetos` (0.25); `--classes-objetos "car,truck"` ou `todas` (`CLASSES_ESTRADA`); `--conf-linhas` (0.4); `--corte-linhas` (o de cada câmara: 0.16 / 0.46); `--conf-estrada` (classe mais provável); `--sem-interface`; `--trechos "10-20,35.5-50,60-"` (os do online); `--registar-tudo`; `--sem-grelha`; `--pasta-registo` (`data/offline`) |
| `python offline/reproduzir_registo.py [<ensaio>]` (4.8) | sem argumentos lista os registos; `--trecho N` (repetível); `--camara 5\|8`; `--exportar`; `--sem-interface` (com `--exportar`); `--sem-grelha`; `--ritmo gravacao\|processamento\|janela`; `--bag <.mcap>`; `--pasta-registo` |
| `python offline/juntar_registos.py <registo 5> <registo 8>` (4.9) | `--pasta-registo` (ao lado dos originais) |
| `python offline/gui_resultados.py [<ensaio>]` (4.10) | `--pasta-registo` (`data/offline`) |
| `python offline/resumo_online.py <sessão>` (3.8) | — |
| `python offline/anotar_referencia.py <nome>` (4.11) | `--bag <.mcap>` (repetível; sem ele, continua a marcar); `--n` (60); `--camara 5\|8`; `--semente` (1); `--intervalo-min` (2 s); `--entre "a-b"`; `--imagem N` |
| `python offline/metricas_referencia.py <nome>` (4.11) | `--figuras N`; `--sem-imagens`; `--juntar A B ...`; `--contexto-s` (2) |
| `python tools/figura_bag.py <sessão, .mcap ou ensaio>` (3.13) | `--gif <ficheiro>`, `--largura-gif` (960), `--fps-gif` (4); `--mp4 <ficheiro>`, `--largura-mp4` (até 1920), `--fps-mp4` (30); `--instantes N`, `--saida <pasta>`, `--video <bag>` |
| `python tools/comparar_modos.py <sessão do online> <ensaio do offline>` (3.13) | `--saida <pasta>` |

**Modo online (Linux, Docker)**

| Comando | Opções |
|---|---|
| `docker compose build` (3.6) | imagem do G05 (de novo depois de mudar código, configuração ou modelos); overlays parte 2 (3.15.2): `docker compose -f compose.yaml -f compose.lidar_frontal.yaml --profile lidar_frontal build` (G01) e `docker compose -f compose.yaml -f compose.gnss_odom.yaml --profile gnss_odom build` (G07) |
| `bash scripts/online.sh` (3.6) | ao vivo: `5 8`, `8 5`, `5`, `8`; `--bag <.mcap>` (3.11); `-i` / `--sem-interface`; `--rviz`, `--foxglove`, `--gravar` (3.13); `--lidar-frontal`, `--lidar-driver` (`docs/integracao_lidar_frontal.md`); `--gnss-odom`, `--gnss-rota` (`docs/integracao_gnss_odom.md`); `--sem-correcao`; ao vivo: `--percurso <nome>`, `--registar-tudo`, `--sem-processamento`; em reprodução: `--taxa X`, `--trechos "a-b,..."`, `--camara N`, `--sem-gravar`; `-h` |
| | variáveis antes do comando: `USAR_GPU=0` (força CPU), `DEVS_VIDEO="/dev/videoA /dev/videoB"` (`/dev/video2 /dev/video4`), `IGNORAR_RELOGIO=1`, `SERVIDOR_NTP=<servidor>` (`pool.ntp.org`), `CUDA_MEMORIA_REDUZIDA=1` (3.14) |
| `bash scripts/trecho.sh`, `bash scripts/alternar_camara.sh` (3.7) | noutro terminal, com o `online.sh` a correr: trecho; câmara da direita |
| `docker compose run --rm --no-deps visualizador resumo_online /data/<sessão>` (3.8) | — |
| `docker compose --profile sensor [--profile visualizador] up` (3.6) | `--profile gravar`, `foxglove`, `rviz` |
| `docker compose run --rm --no-deps planeador python3 -m pytest -q /ws/src` (1.7) | — |
| `docker compose --profile manobra [--profile planeamento] [--profile foxglove] up` (3.16) | `--profile gravar` |
| `python tools/figura_manobra.py <pasta do bag> --grupo g05` (3.16, `venv`) | `--instante S` |
| `python tools/rota_de_bag.py <bag> --saida data/rota_<percurso>.csv` (3.16, `venv`) | `--topico /odom` (omissão) ou `/fix`; `--passo` (1 m) |

**`.env`:** `GRUPO` (`g05`), `ROS_DOMAIN_ID` (42), `ONNX_PKG` (`onnxruntime`; GPU: 3.3), `CAMARAS` (`5 8`), `DEV_CAMARA5` / `DEV_CAMARA8` (`/dev/video2`, `/dev/video4`), `DADOS` (`./data`, 1.6), `BAG` (`--profile reproduzir` sem o script), `OUTROS_SENSORES` (3.15), `LIDAR_FRONTAL` / `G01_DIR` (G01) e `GNSS_ODOM` / `G07_DIR` (G07).

### 6.2 Teclas

| Janela | Teclas |
|---|---|
| **Calibração** | **Espaço** foto, **A** captura automática, **R** revisão, **C** calibra, **U** imagem corrigida, **Q** grava e sai, **Esc** sai sem gravar |
| **Calibração, revisão** | **←**/**A** e **→**/**D**/**Espaço** foto anterior / seguinte, **X**/**Delete** rejeita / aceita, **O** rejeita os outliers, **Enter**/**Esc** volta |
| **Processamento offline** | **Espaço** pausa, **C** correção, **O**/**L**/**E** modelos, **V** todas as deteções, **G** grelha, **Q**/**Esc** termina (sem janela: **Espaço**, **Q** no terminal) |
| **Reprodução de um registo** | **Espaço** pausa, **N** trecho seguinte, **1**/**2**/**3** velocidade, **-**/**+** passos de 0.5x, **Q**/**Esc** sai |
| **Marcação da referência** | **O**/**L**/**E** modo, **1**–**8** classe, **Enter** termina a linha / fecha o polígono, **B** buraco, **F**/**T**/**S**/**C** avisos, **R** imagem ~1 s antes, **N**/**Espaço** guardar e seguinte, **P** anterior, **G** por marcar, **Z** desfazer, **V** ver, **I** ignorar, **Q** sair |
| **Janela de resultados (Percurso)** | **Enter** nas coordenadas = **Ir**; rato: clique ponto / referência, arrastar move, roda aproxima, botão direito ponto de curva |
| **Online: visualizador** | **R** trecho (não em reprodução), **D** câmara da direita, **Espaço** pausa (reprodução), **Q**/**Esc** termina e abre o resumo |
| **Online sem janela** (`-i`) | **Ctrl + C** termina; trechos e câmara da direita: `scripts/trecho.sh`, `scripts/alternar_camara.sh` |

### 6.3 Pastas e ficheiros gerados

| Pasta | O que tem | Criada por | No git? |
|---|---|---|---|
| `src/va_g05/config/` | `camera_astra_<N>.yaml`, `montagem_camaras.yaml`, `params.yaml`, `g05.rviz` | à mão (2.2, 5.4.2) | sim |
| `src/va_g05/modelos/` | `objetos.onnx`, `linhas.onnx` + `linhas.json`, `estrada.onnx` | já incluídos (secção 5) | sim |
| `calibracoes/camara<N>_<data_hora>/` | calibração, relatório e fotos | `tools/calibrar_astra.py` | — |
| `data/g05_camaras_<data_hora>[_<percurso>]/` | bag (vídeo JPEG + deteções, só nos trechos) e `resumo_online.json` | `scripts/online.sh` | não |
| `data/g05_reproducao_<bag>_<data_hora>/` | gravação de uma reprodução (3.11) | `scripts/online.sh --bag` | não |
| `data/g05_resultados_<data_hora>/` | `ros2 bag record` dos resultados | `scripts/online.sh --gravar` | não |
| `data/offline/<sessão>/<ensaio>/` | `deteccoes.mcap`, `ensaio.json`, vídeos, trajetos e referências do percurso | `offline/processar_bag.py` e os outros scripts do offline | não |
| `data/rota_<percurso>.csv` | rota da estrada (x,y), para o `estrada_rota` e o simulador (3.16) | `tools/rota_de_bag.py` | não |
| `docs/img/` | figuras e GIF do README, do relatório e da apresentação | `tools/figura_bag.py`, `metricas_referencia.py --figuras` | sim (as usadas) |
| `docs/referencia/<nome>/`, `data/referencia/<nome>/` | marcações e métricas; imagens da referência | `anotar_referencia.py`, `metricas_referencia.py` | não (os números vão para Resultados) |
| `relatorio/` | imagens e notas só para o relatório | à mão | não |

A pasta `data/` pode ser outra (o disco externo): `DADOS` no `.env` (1.6).

---

## Créditos
* CLRNet: Zheng et al., *CLRNet: Cross Layer Refinement Network for Lane Detection*, CVPR 2022.
* Implementação e pesos: [UnLanedet](https://github.com/zkyntu/UnLanedet) (licença Apache 2.0).
* Conjunto de dados de treino das linhas: CULane.
* Deteção da estrada: [YOLOP](https://github.com/hustvl/YOLOP), Wu et al., *YOLOP: You Only Look Once for Panoptic Driving Perception* (licença MIT), treinado no BDD100K.
* Deteção de objetos: [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics) (licença AGPL-3.0), pré-treinado no COCO e utilizado em formato ONNX.
* Mapa da janela de resultados: [OpenStreetMap](https://www.openstreetmap.org/copyright) (© contribuidores do OpenStreetMap), com o [TkinterMapView](https://github.com/TomSchimansky/TkinterMapView); janelas com o [CustomTkinter](https://github.com/TomSchimansky/CustomTkinter).
* Verifique as condições de utilização do CULane, do BDD100K, do UnLanedet, do YOLOP e do Ultralytics antes de usar os modelos fora do contexto académico.
