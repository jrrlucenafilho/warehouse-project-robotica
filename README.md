# Projeto de Robótica — Armazém

Solução completa para o **projeto de transporte de pacotes em um galpão** (ROS 2
Humble + Gazebo Classic 11 + AWS RoboMaker Small Warehouse).

O repositório contém:

- o pacote do desafio v0.4.9, com configuração local para a equipe, em
  [`src/warehouse_task_challenge`](src/warehouse_task_challenge/README.md);
- um pacote novo, [`src/warehouse_robotica`](src/warehouse_robotica), com o robô
  diferencial, a configuração do Nav2 e o planejador de tarefas baseado em
  árvore de comportamentos.

> **Resultado da última execução:** **29,60/30** (tempo 71,0 s), com 7/7
> tarefas concluídas, plano inicial e dinâmico válidos, `replan_ack`
> reconhecido e nenhuma tentativa de navegar para `PACK_A` bloqueada.
> A única perda relevante foi temporal, porque a execução levou 71,0 s dos
> 600 s disponíveis. Detalhes na seção [Pontuação](#8-pontuação-e-vídeo).

---

## 1. Estrutura do repositório

```text
warehouse-project-robotica/
├── src/
│   ├── warehouse_task_challenge/        # pacote ORIGINAL do professor (intacto)
│   │   ├── config/                      # missão, estações, obstáculos
│   │   ├── launch/arena.launch.py       # mundo + avaliador + marcadores
│   │   ├── warehouse_task_challenge/    # avaliador, spawner, obstáculos
│   │   └── README.md                    # documentação original
│   └── warehouse_robotica/              # SOLUÇÃO DA EQUIPE
│       ├── config/nav2_params.yaml      # AMCL, costmaps, DWB, BT navigator
│       ├── launch/                      # solution / robot / nav2
│       ├── rviz/solution.rviz
│       ├── test/test_planner.py
│       ├── urdf/warehouse_robot.urdf.xacro
│       └── warehouse_robotica/
│           ├── planner.py               # planejamento de tarefas (sem ROS)
│           └── task_planner.py          # árvore de comportamentos ROS 2
├── docs/                                # relatório e checklist do projeto
├── scripts/                             # build, execução e verificação
├── LICENSE
└── Instrucoes_Projeto_ROB_2026-2.pdf
```

O pacote `warehouse_task_challenge` fica em `src/` para que o repositório seja
um workspace ROS 2 padrão. Está atualizado para a versão do professor
**v0.4.9**, do repositório
[`davihdsantos/warehouse_task_challenge`](https://github.com/davihdsantos/warehouse_task_challenge)
(commit `d9b3a7b`). O único arquivo adaptado é `config/challenge.yaml`, que o
próprio professor manda editar: nome do robô, envio de plano e evento dinâmico.

O baseline [`docs/checksums_original.sha256`](docs/checksums_original.sha256)
é gerado a partir do upstream e o script
[`scripts/verify_challenge_unmodified.sh`](scripts/verify_challenge_unmodified.sh)
compara o pacote com ele. Para atualizar o baseline depois de uma nova versão
do professor, use
[`scripts/update_upstream_baseline.sh`](scripts/update_upstream_baseline.sh):

```bash
# Confere o pacote contra o baseline do upstream (offline)
./scripts/verify_challenge_unmodified.sh

# Clona o repositório do professor e compara ao vivo
./scripts/verify_challenge_unmodified.sh --upstream

# Refaz o baseline a partir do upstream (após atualização do professor)
./scripts/update_upstream_baseline.sh
```

O script falha se qualquer arquivo do upstream for alterado, e no modo
`--upstream` também verifica o `challenge.yaml`: as chaves precisam ser as
mesmas do professor e só os três valores da equipe podem diferir.

---

## 2. Dependências

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11 (`gazebo_ros_pkgs`)
- Nav2 (`navigation2`, `nav2_bringup`)
- `py_trees` (árvore de comportamentos de alto nível)
- `xacro`, `robot_state_publisher`, `rviz2`

Instalação dos pacotes de sistema:

```bash
sudo apt update
sudo apt install -y \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-py-trees ros-humble-gazebo-ros-pkgs \
  ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-rviz2
```

O mundo AWS é uma dependência externa. O repositório já é um workspace ROS 2
completo (contém `src/`); clone-o como raiz do workspace e adicione o mundo AWS
em `src/`:

```bash
git clone https://github.com/jrrlucenafilho/warehouse-project-robotica.git ~/warehouse_ws
cd ~/warehouse_ws
git clone --depth 1 --branch ros2 \
  https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git \
  src/aws_robomaker_small_warehouse_world

rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

> Se você já tem um workspace, copie (ou faça symlink dos) diretórios
> `src/warehouse_task_challenge` e `src/warehouse_robotica` deste repositório
> para o `src/` do seu workspace.

> O mapa usado pelo Nav2 é o mapa pré-construído `maps/005/map.yaml` do pacote
> AWS. Ele já está alinhado com as coordenadas de `config/stations.json`
> (frame `world`, origem `[-7.0, -10.5]`, resolução `0.05 m`).

---

## 3. Como executar

### 3.1 Versão completa — 30 pontos (T1–T7)

É o modo padrão (`mode:=full`): a versão avaliada do projeto, com o pacote do
professor **v0.4.9** (commit `d9b3a7b`) e o `challenge.yaml` do repositório:

- `challenge.require_plan_submission: true` — a equipe envia o plano e espera `PLAN_ACCEPTED`;
- `dynamic_event.enabled: true` — em 45 s o evento bloqueia `PACK_A` e adiciona T6/T7;
- `dynamic_obstacles.enabled: true` e `simulation.mapping_mode: false` — três obstáculos móveis no corredor.

Para a versão curta do vídeo do professor (T1–T5, 21 pontos), veja a
**seção 3.2 — Versão demonstração**.

As estações e as atribuições das tarefas são predefinidas
(`mission.randomize: false`); os três obstáculos móveis percorrem os corredores
durante toda a missão.

Antes de cada execução, limpe processos que possam ter sobrado de uma corrida
anterior. Um `kill -9` no `ros2 launch` deixa o `gzserver`, o avaliador, o
gerenciador de obstáculos e os nós do Nav2 vivos; esses órfãos continuam
publicando `/challenge04/mission` (muitas vezes já em fase `DYNAMIC`), movem os
carrinhos e respondem aos serviços de ciclo de vida. O resultado é uma missão
fantasma, RViz vazio e relocalizações sem fim.

Comandos, a partir da raiz do repositório:

```bash
cd /home/jrrlu/Downloads/warehouse_task_challenge   # ou o caminho do seu clone

# 1) compilar (primeira vez ou após mudar código/configuração)
./scripts/build.sh

# 2) limpar processos de execuções anteriores
./scripts/cleanup.sh

# 3) subir tudo: Gazebo, avaliador, robô, Nav2, planejador, RViz e rqt_console
./scripts/run.sh headless:=false show_rviz:=true auto_start:=true
```

Use `headless:=false show_rviz:=true` para abrir Gazebo e RViz; o
`rqt_console` abre por padrão (`show_rqt_console:=true`).

Cada execução do `run.sh` grava seus logs em `log/runs/<data-hora>/` (e
`log/runs/latest` aponta para a mais recente):

- `terminal.log` — tudo o que apareceu no terminal, sem códigos de cor;
- `ros/` — o `launch.log` e um arquivo por nó (planejador, AMCL, Nav2, avaliador);
- `run_info.txt` — data, commit, argumentos e código de saída.

Encerre com **um** Ctrl+C e espere os nós terminarem, para que as últimas
mensagens sejam gravadas. Use `RUN_LOGS=0 ./scripts/run.sh ...` para não salvar.

O planejador chama `/challenge04/start` automaticamente assim que a missão e a
pose do robô estiverem disponíveis. Para iniciar manualmente:

```bash
./scripts/run.sh headless:=false show_rviz:=true auto_start:=false
# em outro terminal:
ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"
```

Em outro terminal, consulte a pontuação a qualquer momento:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"
```

Argumentos úteis:

Na v0.4.9, os modos da prova vêm de
`src/warehouse_task_challenge/config/challenge.yaml`: `require_plan_submission: true`
permite avaliar o plano da equipe e `dynamic_event.enabled: true` habilita a
missão completa de sete tarefas. O cenário permanece estático (`randomize: false`),
com obstáculos ativos e `mapping_mode: false`. 

| Argumento | Padrão | Descrição |
|---|---|---|
| `robot_name` | `student_robot` | nome do modelo no Gazebo (não é namespace) |
| `launch_arena` | `true` | inclui o `arena.launch.py` original |
| `headless` | `False` | executa sem a janela do Gazebo |
| `show_rviz` | `True` | abre o RViz com mapa, robô, LiDAR e marcadores |
| `show_rqt_console` | `True` | abre o rqt_console para ver os logs de todos os nós |
| `auto_start` | `true` | chama `/challenge04/start` sozinho |
| `x`, `y`, `yaw` | `0`, `0`, `0` | pose inicial do robô (HOME) |
| `map` | `maps/005/map.yaml` | mapa do Nav2 |
| `robot_model` | `circular` | `circular` ou `box`; seleciona geometria e perfil Nav2 |
| `nav2_params_file` | conforme `robot_model` | substitui explicitamente o perfil Nav2 selecionado |
| `amcl_log_level` | `info` | nível de log só do AMCL (`debug` registra cada atualização do filtro) |
| `challenge_config_file` | `config/challenge.yaml` | configuração do desafio |
| `mode` | `full` | `full` = T1–T7/30 pontos; `demo` = T1–T5/21 pontos |
| `arrival_tolerance` | `0.65` | tolerância do avaliador |
| `max_time_sec` | `600.0` | tempo máximo do projeto |
| `dynamic_event_delay_sec` | `45.0` | atraso do evento dinâmico |

### 3.2 Versão demonstração — 21 pontos (T1–T5)

O vídeo do professor mostra a versão curta da prova: apenas as cinco tarefas
iniciais, sem o evento dinâmico. O avaliador encerra sozinho depois de T5 com
`COMPLETED_INITIAL_MISSION` e o teto cai de 30 para 21 (sem os pontos de
replanejamento dinâmico e de rota dinâmica). Os três carrinhos continuam se
movendo: `dynamic_obstacles` é independente do evento.

Não é preciso editar `challenge.yaml`: basta passar `mode:=demo` no launch.

```bash
./scripts/cleanup.sh
./scripts/run.sh headless:=false show_rviz:=true auto_start:=true mode:=demo
```

O `mode:=demo` repassa `enable_dynamic_event:=false` ao `arena.launch.py`, que
já sobrescreve o valor do YAML sem alterar o pacote do professor. O launch
mostra no início qual modo está ativo:

```text
Modo da prova: demo (T1-T5, 21 pontos, evento dinamico desligado)
```

Saída esperada:

```text
[AVALIADOR] Tarefa T5 validada ... total=5/5
[AVALIADOR] Objetivo visual: DONE em HOME (ALL_TASKS_COMPLETED)
[AVALIADOR] Prova 04 finalizada: COMPLETED_INITIAL_MISSION - 20.xx/21.0
```

Para voltar à versão de 30 pontos, omita o `mode` ou use `mode:=full`:

```bash
./scripts/run.sh headless:=false show_rviz:=true auto_start:=true mode:=full
```

> O vídeo do professor também usa `challenge.require_plan_submission: false`
> (sequência automática do avaliador). Aqui mantemos `true`, porque é o modo
> avaliado e o planejador da equipe envia o plano; isso não altera o teto de
> 21 pontos.

### 3.3 Execução em partes

Caso o professor já tenha aberto o mundo/avaliador:

```bash
# Terminal 1 — mundo + avaliador (pacote original)
ros2 launch warehouse_task_challenge arena.launch.py robot_name:=student_robot

# Terminal 2 — robô diferencial
ros2 launch warehouse_robotica robot.launch.py robot_name:=student_robot

# Terminal 3 — Nav2
ros2 launch warehouse_robotica nav2.launch.py

# Terminal 4 — planejador
ros2 run warehouse_robotica task_planner --ros-args \
  -p robot_name:=student_robot -p auto_start:=true

# Terminal 5 (opcional) — console de logs
ros2 run rqt_console rqt_console
```

### 3.4 Build somente dos pacotes deste repositório

Se o workspace tiver outros pacotes e você quiser compilar apenas estes:

```bash
cd ~/warehouse_ws
colcon build --symlink-install \
  --packages-select warehouse_task_challenge warehouse_robotica
source install/setup.bash
```

---

## 4. O que foi implementado

### 4.1 Robô diferencial (`urdf/warehouse_robot.urdf.xacro`)

- Chassi diferencial com duas rodas motrizes e duas casters.
- Plugin `libgazebo_ros_diff_drive.so` (`/cmd_vel`, `/odom`, TF `odom`).
- LiDAR 2D de 720 raios, 12 m, ruído gaussiano de 1 cm, no tópico `/scan`,
  montado em um mastro a 0,42 m do chão. Essa altura é a mesma usada para
  gerar o mapa 005; baixar o sensor para o nível do chassi piorou muito o
  casamento scan/mapa, então a montagem alta foi mantida.
- Câmera de profundidade opcional (o sensor Gazebo fica desativado por padrão
  para não comprometer o tempo real; o link visual `camera_link` permanece).
- IMU em `/imu` na altura original. O IMU continua no robô e publicando, mas
  não dispara mais recuperação: um pico de aceleração isolado não é evidência
  confiável de colisão.
- **Rodas encostadas no chassi, sem clipping:** bitola de 0,46 m e colisão
  cilíndrica alinhada ao eixo da roda. O chassi visível tem raio 0,21 m, que é
  exatamente a face interna da roda (centro 0,23 m − meia largura 0,02 m):
  as rodas não se sobrepõem ao corpo e não fica vão visível entre eles. O
  contorno circular total do robô é dado pelas rodas (0,25 m); o Nav2 planeja
  com `robot_radius = 0.24`. Um raio de planejamento maior que o corpo
  (usávamos 0,30) cria uma faixa "letal" artificial onde o robô cabe
  fisicamente mas o SMAC se recusa a planejar ("start in lethal space"); a
  margem de segurança fica no controlador (`BaseObstacle.scale = 0.15`).
- **Estabilidade anti-tombo:** quatro casters esféricos de 2 cm em
  `(±0,134, ±0,134)`, 2 mm acima do chão e com atrito ≈0,001. Ficam dentro do
  raio do chassi (0,21 m), então só aparecem por baixo do robô, e ampliam o
  polígono de apoio de 0,113 m para 0,134 m de raio interno. Uma placa de 4 kg
  na base e a inércia do chassi deslocada para `z = −0,05` baixam o centro de
  massa de ≈0,104 m para ≈0,068 m; o ângulo estático de tombamento na direção
  fraca sobe de ≈47° para ≈63°.
- Odometria por encoders (`odometry_source=0`), corrigida pelo AMCL.
- **Modelo retangular:** `robot_model:=box` seleciona
  `warehouse_box_robot.urdf.xacro`, com chassi de 40 × 20 × 10 cm, duas rodas
  motrizes e um apoio traseiro, além de `config/nav2_box_params.yaml`, com
  footprint retangular nos costmaps. O modelo circular acima continua sendo
  o padrão; os comandos de seleção e teste estão na seção 3.1.

### 4.2 Nav2 (`config/nav2_params.yaml`)
- AMCL diferencial (`nav2_amcl::DifferentialMotionModel`) no mapa 005.
- Costmaps global e local com camada de obstáculos vinda do LiDAR; os três
  obstáculos móveis do desafio são vistos pelo sensor e desviados.
- Planejador SMAC 2D (A* em grade, `nav2_smac_planner/SmacPlanner2D`) e
  controlador DWB. O NavFn era instável em corredores estreitos entre
  prateleiras e falhava com "legal potential was found".
- `bt_navigator` com a árvore de navegação padrão do Nav2 (replanejamento,
  recuperações, limpeza de costmap, rotação e ré).
- `velocity_smoother` limitando aceleração e velocidade.

### 4.3 Planejamento de tarefas (`planner.py` + `task_planner.py`)

- **Plano inicial:** a primeira tarefa é sempre a **mais próxima** entre as
  liberadas; o restante da rota é resolvido de forma exata com Held-Karp. Isso
  evita o traçado "passa pela estação próxima e vai até a mais longe", que o
  plano puramente euclidiano produz, e mantém a rota perto do ótimo do
  avaliador (ratio previsto ≈ 0,98 no plano inicial). A estratégia aceita
  `planning_strategy:=optimal` (Held-Karp puro) ou `nearest` (padrão).
- **Plano dinâmico:** após `DYNAMIC_CHANGE`, busca a missão atualizada, recalcula
  a ordem a partir da pose atual com `PACK_A` bloqueada, `T2/T4` redirecionadas
  para `PACK_B` e `T6/T7` adicionadas, submete o plano e envia `replan_ack`.
- **Execução:** cada tarefa é uma subárvore
  `NavigateToStation -> CompleteTask`. A chegada é confirmada pelo evento
  `ARRIVED` do avaliador (pose real no Gazebo), não pela pose do AMCL.
  O `ARRIVED` é usado **somente** para concluir a tarefa: ele não reinicializa
  o AMCL nem move a âncora de pose, porque é derivado da verdade do Gazebo. A
  navegação continua baseada apenas em LiDAR, odometria e mapa.
- **Segurança:** nenhuma navegação é enviada para estação bloqueada depois do
  evento dinâmico; o goal do Nav2 é cancelado imediatamente.
- **Fuga de obstáculos móveis (LiDAR, em qualquer fase da missão):**
  `obstacle_avoidance.py` detecta objetos em movimento por *violação de espaço
  livre*: cada raio marca como livres as células que atravessou, e um ponto só
  é considerado móvel se cair numa célula vista livre há menos de 3 s que não
  vinha sendo atingida de forma constante. Estantes e paredes nunca aparecem
  em espaço que um raio acabou de cruzar, qualquer que seja a pose do robô; a
  frente de um carrinho avançando, sim. Tudo é feito no referencial da
  odometria, então um erro do AMCL não cria obstáculos falsos. Os pontos
  móveis são agrupados e rastreados, com velocidade estimada por mínimos
  quadrados no último segundo. Se a trajetória prevista de um objeto passa a
  menos da distância de segurança do robô, o `ObstacleEvasionGuard` cancela o
  Nav2 e simula manobras de "girar e andar" (de frente ou de ré), escolhendo a
  mais barata que mantém a folga, só em direções que o LiDAR mostra livres.
  O robô se afasta, espera o objeto passar e retoma a missão. O costmap local
  foi ampliado para 6 × 6 m (alcance 4,0 m) para o DWB também começar a
  desviar mais cedo. Nenhum estado do mundo no Gazebo é usado.
- **Vigia da localização (`map → odom`):** o AMCL publica `map → odom` a
  cada scan, com o horário do scan + 1 s. Em algumas runs o horário mais novo
  que chegava ao Nav2 parou de avançar (o AMCL às vezes seguia funcionando), e
  o Nav2 dirigiu alguns segundos sobre a correção congelada, sem erro, até
  bater. O planejador mede a idade da correção como o Nav2 a vê: horário do
  último scan menos o da `map → odom` mais nova (descontado o 1 s). Acima de
  0,8 s o `AmclWatchdogGuard` cancela o Nav2 e para o robô; se a correção
  voltar, a missão segue. Acima de 1,5 s o vigia reinicia a localização pelo
  `lifecycle_manager_localization` (PAUSE + RESUME; se não bastar, RESET +
  STARTUP), re-semeia o AMCL com a última correção + odometria e retoma.
  As mensagens têm o prefixo `[AMCL] Vigia` e dizem se as correções pararam
  de chegar ou chegaram com horário antigo.
- **DDS e vigia do Nav2:** com o Fast DDS (padrão do Humble), sob carga no
  WSL um nó do Nav2 às vezes para de receber a `map → odom` do AMCL de vez:
  o `controller_server` ("Transform data too old") ou o `planner_server`, que
  passa a planejar a partir de uma pose velha ("Resulting plan has 0 poses").
  O `run.sh` usa o Cyclone DDS se estiver instalado
  (`sudo apt install ros-humble-rmw-cyclonedds-cpp`); senão, Fast DDS só com
  UDP (`scripts/fastdds_udp_only.xml`). O `run_info.txt` registra qual foi
  usado. Como rede de segurança, o planejador compara os tópicos
  `/received_global_plan` e `/transformed_global_plan` do controller: se há
  mais de 3 s ele recebe planos mas não consegue segui-los, para o robô e
  reinicia a navegação (`lifecycle_manager_navigation`: RESET + STARTUP),
  depois retoma a missão. Mensagens com o prefixo `[NAV2] Vigia`.
- **Falha física:** um empurrão muito violento ainda pode tombar o robô. Nesse
  caso nenhuma pose valida (o LiDAR aponta para o chão/teto); após 3 ciclos o
  robô para em vez de navegar errado.

### 4.4 Árvore de comportamentos

```text
RetryMission
└── Sequence WarehouseMission
    ├── WaitForSystem              # missão + pose + serviços
    ├── StartChallenge             # /challenge04/start
    ├── ObstacleEvasionGuard       # sai da rota de objetos móveis (LiDAR)
    │   └── AmclWatchdogGuard      # para o robô enquanto o AMCL é reiniciado
    │       └── PoseRecoveryGuard  # pausa a missão durante recuperação de pose
    │           └── Selector PlanOrReplan
    │               ├── Sequence InitialMission
    │               │   ├── SubmitInitialPlan  # vizinho mais próximo + submit_plan
    │               │   ├── ExecuteTasks
    │               │   └── WaitForDynamic     # aguarda o evento das 45 s, se preciso
    │               └── Sequence DynamicReplan
    │                   ├── SubmitDynamicPlan  # get_mission + submit + replan_ack
    │                   └── ExecuteTasks
    └── LogFinalScore
```

Cada `ExecuteTasks` constrói, por tarefa:

```text
Sequence Task[Tn]
├── NavigateToStation   # navigate + ação NavigateToPose
└── CompleteTask        # complete + espera TASK_COMPLETED
```

### 4.5 Papel de cada prática na tarefa final

| Prática / competência | Onde aparece na solução |
|---|---|
| Modelagem URDF e TF | robô diferencial, frame `base_footprint → base_link → laser` |
| Sensores e simulação | LiDAR 2D, IMU e câmera (link visual/opcional), plugins Gazebo |
| Localização e mapas | AMCL + mapa 005 do armazém |
| Navegação autônoma | Nav2, costmaps, SMAC 2D, DWB, recuperações |
| Árvore de comportamentos | planejador de tarefas e `bt_navigator` do Nav2 |
| Planejamento de tarefas | vizinho mais próximo com precedências e replanejamento |
| Integração ROS 2 | tópicos, serviços, ações, QoS *transient-local* da missão |

### 4.6 Localização e validação LiDAR/mapa

O ponto mais frágil do armazém é a localização: as prateleiras são fileiras
repetidas e o AMCL pode convergir para a linha errada com covariância baixa.

- **Verificação *through-wall*:** a cada 0,5 s o scan é comparado com o mapa
  estático usando uma travessia DDA exata célula a célula. Um raio que
  atravessa uma parede mapeada antes do ponto medido indica pose errada. Um
  carrinho só pode *ocultar* um raio (medida mais curta), nunca fazê-lo
  atravessar uma parede — por isso esse sinal é imune aos obstáculos móveis.
- **Critério combinado:** só há recuperação quando a fração de raios que
  atravessam parede é alta (≥ 50%) **ou** quando ela é moderada (≥ 30%) e a
  fração de inliers também cai (< 40%). Isso evita os 360° causados por
  carrinhos e por encostar em estantes.
- **Correção de curso por scan matching (estilo SLAM):** a cada 0,5 s, se o
  scan não concorda com o mapa, os pontos do LiDAR são ajustados ao campo de
  distância do mapa por Gauss-Newton (12 iterações, ~220 raios). Em testes
  sintéticos, partindo de erros de 0,15–0,42 m e 5–11°, o método retorna a
  menos de 0,10 m e 0,3° do pose verdadeiro. A correção só é publicada como
  `/initialpose` quando é realmente significativa (≥ 0,30 m ou ≥ 8,6°), no
  máximo a cada 2 s: correções minúsculas em sequência faziam o AMCL oscilar
  em yaw e reiniciar a navegação perto das estações. Também desligamos a
  injeção aleatória de partículas do AMCL (`recovery_alpha_fast/slow = 0`),
  que em fileiras de prateleiras repetidas saltava para hipóteses giradas.
- **Busca multi-start na recuperação:** quando a pose não se confirma, o mesmo
  matcher roda a partir de 9 sementes (predição âncora+odometria, deslocamentos
  de ±0,6 m e rotações de ±0,35/0,7 rad) e a melhor hipótese só é aceita se o
  scan também passar na verificação *through-wall*.
- **Revarredura 360° real:** quando a pose não se confirma, o robô executa um
  giro completo medido por odometria, reinicializa o AMCL global, limpa os
  costmaps e valida a pose antes de voltar a navegar.
- **Validação na recuperação:** o critério decisivo é o scan contra o mapa.
  Covariância alta do AMCL não bloqueia sozinha: depois de um empurrão de
  carrinho o filtro pode continuar espalhado no corredor mesmo com a média
  correta. A pose só é aceita se o scan confere **fortemente** com o mapa
  (≥ 55% inliers e ≤ 25% de raios atravessando parede), se o matcher
  Gauss-Newton concorda (≥ 65%, ≤ 0,40 m e ≤ 0,20 rad) e se a média fica
  estável por ≥ 1 s. Aí o `/initialpose` é republicado com covariância baixa
  (reancorando o filtro e a odometria) e a missão retoma. Se após 3 ciclos nada
  validar, ele para em vez de dirigir errado; a espera é reavaliada a cada 1 s
  e o robô retoma sozinho quando a pose volta a ser válida.
- **Replanejamento após correção:** quando uma correção de pose é aceita
  durante a navegação, o goal do Nav2 é cancelado e reenviado a partir da pose
  corrigida (cooldown de 3 s) e o `/plan` antigo é limpo, para a linha azul do
  RViz voltar a sair do robô em vez de ficar solta.
- **Supervisor de inicialização (`startup_supervisor`):** o
  `lifecycle_manager` do Nav2 às vezes trava ao configurar nós (RViz vazio,
  sem frame `map`, `bt_navigator`/`planner_server` presos em `unconfigured`,
  missão sem pose). O supervisor garante que `map_server`, `amcl` e toda a
  pilha de navegação cheguem a `active`, na ordem do `nav2_bringup`, e publica
  a pose inicial conhecida do HOME apenas se a missão ainda não começou.
  O planejador espera o Nav2 por no máximo 30 s antes de iniciar o relógio do
  avaliador, para não começar o projeto com o robô parado — mas também não fica
  preso para sempre se a pilha não subir.

---

## 5. Protocolo do avaliador

O avaliador original é usado **sem modificações**. Os pontos de integração são:

| Interface | Uso na solução |
|---|---|
| `/challenge04/mission` (latched) | catálogo de tarefas, estações, fase |
| `/challenge04/events` | `STARTED`, `ARRIVED`, `TASK_COMPLETED`, `DYNAMIC_CHANGE`, `FINISHED` |
| `/challenge04/commands` | `navigate`, `complete`, `submit_plan`, `replan_ack` |
| `/challenge04/start` | início do cronômetro |
| `/challenge04/get_mission` | missão fresca no replanejamento |
| `/challenge04/get_score` | log da pontuação final |
| `/gazebo/model_states` | pose real usada no cálculo da rota |
| `navigate_to_pose` (Nav2) | navegação física até a estação |

Diagnóstico:

```bash
ros2 topic echo /challenge04/events
ros2 topic echo /challenge04/score
ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"
ros2 run tf2_ros tf2_echo map base_footprint
ros2 topic hz /scan
```

---

## 6. Estratégia de pontuação

| Critério | Pontos | Como a solução ataca |
|---|---:|---|
| Planejamento e dependências | 8 | plano cobre 100% das pendentes e respeita todas as precedências |
| Eficiência de sequência | 5 | primeira tarefa mais próxima + Held-Karp no restante (ratio previsto ≈0,98) |
| Execução das operações | 8 | 7/7 tarefas, PICK antes de DELIVER, chegada validada pelo avaliador |
| Replanejamento dinâmico | 6 | plano novo válido + `replan_ack` + nenhuma navegação para `PACK_A` |
| Eficiência temporal | 3 | rota curta, velocidade 1,5 m/s, sem paradas desnecessárias |
| **Total** | **30** | |

Observações:

- O plano inicial é submetido depois que a missão, a pose e o servidor de ação
  do Nav2 estão prontos (o supervisor de inicialização garante a pilha ativa).
- O ratio previsto da rota fica em ≈0,98 no plano inicial e ≈0,99 no plano
  dinâmico; a diferença para 1,0 é o traçado mais intuitivo do vizinho mais
  próximo na primeira tarefa.
- Execução validada em 01/12/2026: **29,60/30** em 71,03 s. A perda é apenas a
  parcela temporal (2,64/3).

---

## 7. Testes e verificação

Testes puros do planejador (não precisam de ROS/Gazebo):

```bash
./scripts/test_planner.sh
# ou, manualmente:
cd src/warehouse_robotica
PYTHONPATH=. python3 -m unittest discover -s test -v
```

Verificações rápidas:

```bash
# URDF válido
xacro src/warehouse_robotica/urdf/warehouse_robot.urdf.xacro > /tmp/robot.urdf

# Sintaxe Python
python3 -m py_compile src/warehouse_robotica/warehouse_robotica/*.py

# Parâmetros YAML
python3 -c "import yaml; yaml.safe_load(open('src/warehouse_robotica/config/nav2_params.yaml'))"

# Pacote original intacto (baseline do upstream v0.4.9)
./scripts/verify_challenge_unmodified.sh

# Comparação ao vivo com o repositório do professor
./scripts/verify_challenge_unmodified.sh --upstream

# Atualizar o baseline após uma nova versão do professor
./scripts/update_upstream_baseline.sh
```

### Árvore de TF

Com a simulação em execução, imprima a árvore completa de TF no terminal:

```bash
./scripts/tf_tree.sh
# ou, diretamente:
ros2 run warehouse_robotica tf_tree --ros-args -p duration_sec:=6.0
```

A saída mostra todos os frames, com `map`/`odom` na raiz:

```text
TF tree (N frames)

map
└── odom
    └── base_footprint
        └── base_link
            ├── camera_link
            ├── imu_link
            ├── laser
            ├── left_wheel
            └── right_wheel
```

Para gerar a **imagem** da árvore (o mesmo diagrama do
`ros2 run tf2_tools view_frames`, usado nas atividades de robótica):

```bash
./scripts/tf_tree_image.sh            # gera tf_tree_frames.png e .pdf
./scripts/tf_tree_image.sh --open     # gera e abre a imagem
./scripts/tf_tree_image.sh --wait=8   # escuta o /tf por mais tempo
```

Os arquivos `tf_tree_frames.png` e `tf_tree_frames.pdf` ficam na raiz do
workspace (ignorados pelo Git).

Validação de integração (01/12/2026, Gazebo + Nav2 + avaliador):

```bash
ros2 launch warehouse_robotica solution.launch.py
ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"
```

Resultado: **29,60/30**, 7/7 tarefas, 71,03 s, sem tentativa de navegar para
`PACK_A` após o evento dinâmico.

---

## 8. Pontuação e vídeo

| Item | Valor |
|---|---|
| Data da execução | 01/12/2026 |
| Pontuação final (`/challenge04/get_score`) | **29,60 / 30** (no instante do término) |
| Vídeo — execução completa (T1–T7, 30 pontos) | [`videos/warehouse_30.mp4`](videos/warehouse_30.mp4) — 101 s |
| Vídeo — demonstração (T1–T5, 21 pontos) | [`videos/warehouse_21.mp4`](videos/warehouse_21.mp4) — 61 s |
| Tempo de execução | 71,03 s |
| Tarefas concluídas | 7/7 (T1–T7) |
| Plano inicial / dinâmico | válidos (ratios ≈0,98 / ≈0,99) |
| `blocked_navigation_attempt` | `false` |

Roteiro sugerido para o vídeo (3–5 min):

1. Mostrar o comando `ros2 launch warehouse_robotica solution.launch.py`.
2. Mostrar o RViz com mapa, robô, LiDAR e marcadores das estações.
3. Mostrar o log `Plano inicial (nearest): [...]`.
4. Mostrar a execução das tarefas e as chegadas às estações (a entrega vai a
   `PACK_A` antes das 45 s ou a `PACK_B` depois do evento dinâmico).
5. Mostrar o evento `DYNAMIC_CHANGE`, o novo plano e o `REPLAN_ACKNOWLEDGED`.
6. Mostrar a execução de `T6/T7` em `PACK_B`.
7. Mostrar `ros2 service call /challenge04/get_score ...` com a pontuação final.

---

## 9. Principais problemas encontrados

Durante a análise do repositório original foram encontrados bugs que afetam a
confiabilidade e, em alguns casos, a pontuação. **Nenhum deles foi corrigido
dentro de `src/warehouse_task_challenge`**, para preservar a consistência da
avaliação. Os relatórios detalhados ficam em `prs/` (fora do Git) e o resumo
está em [`docs/PROBLEMAS_ENCONTRADOS.md`](docs/PROBLEMAS_ENCONTRADOS.md).

Destaques:

- comando JSON malformado pode derrubar o avaliador (DoS);
- flag `arrived` “pegajosa” permite concluir tarefa longe da estação;
- pontuação continua caindo depois de `finish`;
- crédito de planejamento pode ser obtido depois da execução;
- configuração de `mission.json` é parcialmente ignorada;
- `marker_spawner` usa o serviço errado de remoção no Gazebo;
- gerenciador de obstáculos pode perder o evento `STARTED`;
- exemplos `ros2 topic pub` do README original estão quebrados por aspas;
- campos de geometria de `dynamic_obstacles.json` são ignorados;
- marcadores iniciais não têm nova tentativa;
- corrida em chamadas de serviço pode derrubar manager/spawner.

---

## 10. O que pode ser melhorado

- **Localização:** substituir o AMCL por SLAM incremental + fusão LiDAR/IMU ou
  usar o mapa 002 em resoluções diferentes.
- **Planejamento:** incorporar o custo real das rotas do Nav2 (não só distância
  euclidiana) e prever obstáculos móveis.
- **Obstáculos dinâmicos:** camada de predição temporal no costmap.
- **Manipulação:** adicionar garra/bancada para simular PICK/DELIVER físico.
- **Robustez:** heartbeat do avaliador, retry exponencial e recuperação de
  localização (`/reinitialize_global_localization`).
- **Multirrobô:** leilão de tarefas e desconfito de corredores.
- **Avaliação:** corrigir os bugs listados via PR no repositório original
  (pontuação extra), sem quebrar a compatibilidade.

---

## 11. Integrantes e contribuições

> **Preencher com os nomes reais.**

| Integrante | Contribuições |
|---|---|
| `Nome 1` | URDF/robô diferencial, plugins Gazebo, sensores |
| `Nome 2` | Nav2/AMCL/costmaps, mapa e ajuste de parâmetros |
| `Nome 3` | planejamento (vizinho mais próximo + Held-Karp), árvore de comportamentos, replanejamento |
| `Nome 4` (opcional) | testes, documentação, vídeo e apresentação |

---

## 12. Documentação adicional

- [`docs/ARQUITETURA.md`](docs/ARQUITETURA.md) — decisões de projeto e fluxo.
- [`docs/CHECKLIST_AVALIACAO.md`](docs/CHECKLIST_AVALIACAO.md) — critério a
  critério, com evidências no código.
- [`docs/PROBLEMAS_ENCONTRADOS.md`](docs/PROBLEMAS_ENCONTRADOS.md) — resumo dos
  bugs.
- [`docs/ROTEIRO_APRESENTACAO.md`](docs/ROTEIRO_APRESENTACAO.md) — roteiro de
  15 minutos.
- [`src/warehouse_task_challenge/README.md`](src/warehouse_task_challenge/README.md)
  — documentação original do desafio, preservada.

---

## 13. Licença e créditos

- Código da equipe: MIT.
- Pacote original do desafio: MIT, Prof. Davi Santos.
- AWS RoboMaker Small Warehouse World: MIT-0, Amazon Web Services.
