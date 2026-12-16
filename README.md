# Wi-Fi RSSI Heatmap para AgileX LIMO PRO (ROS 2 Foxy)

Este repositório contém os pacotes ROS 2 Foxy **`limo_wifi_heatmap_interfaces`** e **`limo_wifi_heatmap`**, portados do projeto original `rosbot-demo-wifi-heatmap` (ROS 2 Galactic + Docker + Husarnet + `ros1_bridge` + plugin C++ do Nav2) para rodar **nativamente no AgileX LIMO PRO** (NVIDIA Jetson Orin Nano, Ubuntu 20.04, ROS 2 Foxy, Nav2 + Cartographer).

> Os arquivos originais do ROSbot (`nav2-wifi-heatmap/`, `mapper-packages/`, `docker-compose/`) foram mantidos apenas como referência. Para o LIMO PRO, utilize apenas `limo_wifi_heatmap_interfaces/` e `limo_wifi_heatmap/`.

---

## O que mudou na portabilidade para o LIMO PRO (ROS 2 Foxy)

| Componente | Original (ROSbot 2 PRO) | Portado (AgileX LIMO PRO — ROS 2 Foxy) |
| :--- | :--- | :--- |
| **Navegação / Waypoints** | Plugin C++ `nav2_core::WaypointTaskExecutor` + `nav2_params.yaml` customizado (Galactic) | Action client ROS 2 Foxy direto no `/navigate_to_pose` do `limo_nav2.launch.py` (sem alterar o Nav2 do LIMO) |
| **Leitura de RSSI** | C++ lendo arquivo espelhado por `net_expose.sh` via volume Docker | Leitura nativa de `/proc/net/wireless` (com fallback para `iw` e `iwconfig`) em Python |
| **Infraestrutura** | Docker + Husarnet VPN + `ros1_bridge` + PC separado | Execução nativa na Jetson Orin Nano (8 GB RAM, Ubuntu 20.04), acesso via NoMachine ou SSH |
| **Interpolação / Heatmap** | `RBFInterpolator` (SciPy >= 1.7, incompatível com SciPy 1.3.3 do Ubuntu 20.04) | Compatível com Ubuntu 20.04 / SciPy 1.3.3 (fallback para `scipy.interpolate.Rbf`) + vetorizado em NumPy |
| **Correções aplicadas** | Bug de transposição em mapas não-quadrados, divisão por zero sem leitura de RSSI, caminho relativo do `.pgm` | Corrigidos + ordenação em zigue-zague (*boustrophedon*), timeout por waypoint, exportação em CSV e figuras prontas com barra de cores |

---

## Pré-requisitos no LIMO PRO

1. **Selecione ROS 2 em cada terminal**: conforme a Seção 6 do manual do LIMO PRO, como ROS 1 e ROS 2 estão instalados, ao abrir um novo terminal digite **`2`** e pressione **Enter** para ativar o ambiente **ROS 2 Foxy**.
2. **Conecte o LIMO PRO à rede Wi-Fi** cujo sinal RSSI você deseja mapear (Seção 1.10.2 do manual).
3. **Recomendado — Modo Diferencial 4WD** (Seção 1.8 do manual):
   - Puxe as travas frontais, gire 30° no sentido horário (linha curta apontando para frente) e encaixe até o LED ficar **amarelo** (modo diferencial 4WD), que gira no próprio eixo e navega com mais precisão entre waypoints em ambientes internos.
   - *(Os modos Mecanum e esteira usam o mesmo `limo_nav2.launch.py`; para modo Ackermann, utilize `limo_nav2_ackmann.launch.py`.)*
4. **Dependências Python 3** (na Jetson Orin Nano):
   ```bash
   sudo apt-get update
   sudo apt-get install -y python3-numpy python3-scipy python3-matplotlib python3-opencv python3-yaml wireless-tools iw
   ```

---

## Instalação no LIMO PRO

Copie ambos os pacotes para `/home/agilex/limo_ros2_ws/src/` e compile com `colcon build`:

```bash
cp -r /caminho/para/rosbot-demo-wifi-heatmap/limo_wifi_heatmap_interfaces /home/agilex/limo_ros2_ws/src/
cp -r /caminho/para/rosbot-demo-wifi-heatmap/limo_wifi_heatmap /home/agilex/limo_ros2_ws/src/
cd /home/agilex/limo_ros2_ws
colcon build --packages-select limo_wifi_heatmap_interfaces limo_wifi_heatmap
source install/setup.bash
```

---

## Passo a passo para realizar medições

> Lembre-se de digitar **`2`** + **Enter** ao abrir cada terminal no LIMO PRO para selecionar o ROS 2 Foxy.

### 1. Mapear o ambiente de teste (Cartographer)
Siga a Seção 5.2 do manual do LIMO PRO:

- **Terminal 1** (base + LiDAR T-mini Pro):
  ```bash
  ros2 launch limo_bringup limo_start.launch.py
  ```
- **Terminal 2** (SLAM Cartographer):
  ```bash
  ros2 launch limo_bringup cartographer.launch.py
  ```
- Conduza o LIMO PRO lentamente pelo ambiente (via app Bluetooth ou teleop).
- **Terminal 3** (salvar o mapa):
  ```bash
  cd /home/agilex/limo_ros2_ws/src/limo_ros2/limo_bringup/maps
  ros2 run nav2_map_server map_saver_cli -f meu_mapa
  ```
- Encerre os terminais do mapeamento (`Ctrl+C`).

### 2. Iniciar a navegação (Nav2)
Siga a Seção 6.2 do manual do LIMO PRO:

- Atualize o nome do mapa (`meu_mapa.yaml`) em `/home/agilex/limo_ros2_ws/src/limo_ros2/limo_bringup/launch/limo_nav2.launch.py` e recompile com `colcon build` (conforme Seção 6.2 do manual).
- **Terminal 1**:
  ```bash
  ros2 launch limo_bringup limo_start.launch.py
  ```
- **Terminal 2**:
  ```bash
  ros2 launch limo_bringup limo_nav2.launch.py
  ```
- No **RViz2**, use **2D Pose Estimate** para alinhar a pose inicial do LIMO PRO até o scan do LiDAR coincidir com as paredes do mapa.
- Certifique-se de que o LIMO PRO está em **modo comando** (e não bloqueado no modo controle remoto manual).

### 3. Executar a coleta autônoma de RSSI e geração do heatmap

- **Terminal 3**:
  ```bash
  source /home/agilex/limo_ros2_ws/install/setup.bash
  ros2 launch limo_wifi_heatmap wifi_heatmap.launch.py \
    map_yaml:=/home/agilex/limo_ros2_ws/src/limo_ros2/limo_bringup/maps/meu_mapa.yaml \
    density:=40 \
    collision_range:=6 \
    num_measurements:=10 \
    show_gui:=false
  ```

### Parâmetros configuráveis

| Parâmetro | Padrão | Descrição |
| :--- | :--- | :--- |
| `map_yaml` | `~/limo_ros2_ws/src/limo_ros2/limo_bringup/maps/map11.yaml` | Caminho para o `.yaml` do mapa salvo |
| `output_dir` | `~/heatmaps` | Pasta onde serão salvos os heatmaps e o CSV |
| `density` | `10` | Espaçamento entre waypoints em pixels (`10 px` = `0,50 m` na resolução `0,05 m/px`) |
| `collision_range` | `6` | Margem de segurança em pixels ao redor de obstáculos (`6 px` = `0,30 m`) |
| `num_measurements` | `10` | Quantidade de leituras de RSSI tiradas em cada waypoint para calcular a média |
| `measurement_interval` | `0.5` | Intervalo (s) entre leituras consecutivas em cada waypoint |
| `goal_timeout` | `60.0` | Tempo máximo (s) por waypoint antes de cancelar e pular |
| `wifi_interface` | `""` (auto) | Interface Wi-Fi (ex.: `wlan0`). Vazio detecta automaticamente |
| `show_gui` | `false` | Se `true` (com NoMachine/monitor), exibe as janelas interativas do Matplotlib |

---

## Arquivos gerados (`~/heatmaps/`)

Ao concluir a varredura, o sistema salva automaticamente:
- `waypoints_preview_<data>.png`: mapa com waypoints válidos (verde) e descartados por proximidade a obstáculos (vermelho).
- `rssi_measurements_<data>.csv`: tabela com coordenadas reais `(x, y)` em metros, pixels `(col, row)` e RSSI médio (dBm).
- `figure_absolute_heatmap_<data>.png`: mapa de calor absoluto (`-100` a `0` dBm) com eixos em metros e barra de cores.
- `figure_relative_heatmap_<data>.png`: mapa de calor relativo (`min` a `max` medido) filtrado, com eixos em metros e barra de cores.
- `figure_waypoints_<data>.png`: mapa com os pontos efetivamente medidos coloridos por intensidade.
- `heatmap_<data>.png`, `rel_heatmap_<data>.png`, `map_with_waypoints_<data>.png`: imagens brutas sobrepostas ao mapa.

---

## Testando no Gazebo no seu computador (macOS / Linux / Windows via Docker)

Foi adicionado o pacote **`limo_gazebo_sim/`** e o ambiente **`gazebo-sim/`** (Docker ROS 2 Foxy + Gazebo 11 + Nav2 + RViz2 + noVNC no navegador) para testar toda a navegação autônoma e geração de heatmaps sem precisar do robô físico.

### 1. Subir o ambiente Gazebo + Desktop noVNC
```bash
docker compose -f gazebo-sim/docker-compose.yml up -d --build
```
Abra no navegador: **http://localhost:6080/vnc.html** (clique em *Connect*).

### 2. Iniciar o Gazebo 11 + Nav2 + RViz2 com o modelo do LIMO PRO
```bash
docker exec -d -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp limo-gazebo-sim bash -c \
  "source /opt/ros/foxy/setup.bash && source /ros2_ws/install/setup.bash && ros2 launch limo_gazebo_sim gazebo_nav2.launch.py"
```
Aguarde ~15 segundos até o LIMO PRO aparecer na arena do Gazebo e o mapa/costmap carregar no RViz2 (a pose inicial `/initialpose` é publicada automaticamente).

### 3. Executar a varredura autônoma de RSSI simulado
```bash
chmod +x gazebo-sim/run_survey.sh
./gazebo-sim/run_survey.sh
```
No modo simulação (`simulate_rssi:=true`), o sinal Wi-Fi é simulado com modelo *log-distance path loss* + atenuação por paredes a partir do roteador virtual em `(2.4, -1.8)` (visível em verde no canto inferior direito da arena no Gazebo). Todos os heatmaps e o CSV são salvos automaticamente na pasta local **`sim_outputs/`**.

Para encerrar o container quando terminar:
```bash
docker compose -f gazebo-sim/docker-compose.yml down
```
