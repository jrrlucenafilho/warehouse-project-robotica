# Warehouse Projecto Robótica

Solução completa para a **Prova 04 — transporte de pacotes em um galpão** (ROS 2
Humble + Gazebo Classic 11 + AWS RoboMaker Small Warehouse).

O repositório contém:

- o pacote original do desafio, **sem alterações de conteúdo**, em
  [`src/warehouse_task_challenge`](src/warehouse_task_challenge/README.md);
- um pacote novo, [`src/warehouse_robotica`](src/warehouse_robotica), com o robô
  diferencial, a configuração do Nav2 e o planejador de tarefas baseado em
  árvore de comportamentos.

> **Resultado da última execução:** **29,61/30** (tempo 77,1 s), com 7/7
> tarefas concluídas, plano inicial e dinâmico válidos, `replan_ack`
> reconhecido e nenhuma tentativa de navegar para `PACK_A` bloqueada.
> A única perda foi temporal (2,61/3). O supervisor preditivo de obstáculos
> reduziu o tempo em relação à primeira versão (113,5 s → 77,1 s).
> Detalhes na seção [Pontuação](#8-pontuação-e-vídeo).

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
│           ├── planner.py               # planejamento ótimo (sem ROS)
│           └── task_planner.py          # árvore de comportamentos ROS 2
├── docs/                                # relatório e checklist do projeto
├── scripts/                             # build, execução e verificação
├── LICENSE
└── Instrucoes_Projeto_ROB_2026-2.pdf
```

O pacote `warehouse_task_challenge` foi apenas **movido** para `src/` para que o
repositório inteiro seja um workspace ROS 2 padrão. O conteúdo dos arquivos é o
mesmo do commit original `866d0e0`; há um manifesto de checksums em
[`docs/checksums_original.sha256`](docs/checksums_original.sha256) e um script
de verificação em [`scripts/verify_challenge_unmodified.sh`](scripts/verify_challenge_unmodified.sh).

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

### 3.1 Execução completa (recomendada)

Um único comando sobe o Gazebo, o avaliador, o robô diferencial, o Nav2, o
planejador e o RViz:

```bash
source ~/warehouse_ws/install/setup.bash
ros2 launch warehouse_robotica solution.launch.py
```

O planejador chama `/challenge04/start` automaticamente assim que a missão e a
pose do robô estiverem disponíveis. Para iniciar manualmente:

```bash
ros2 launch warehouse_robotica solution.launch.py auto_start:=false
# em outro terminal:
ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"
```

Argumentos úteis:

| Argumento | Padrão | Descrição |
|---|---|---|
| `robot_name` | `student_robot` | nome do modelo no Gazebo (não é namespace) |
| `launch_arena` | `true` | inclui o `arena.launch.py` original |
| `headless` | `False` | executa sem a janela do Gazebo |
| `start_rviz` | `True` | abre o RViz com mapa, robô, LiDAR e marcadores |
| `auto_start` | `true` | chama `/challenge04/start` sozinho |
| `x`, `y`, `yaw` | `0`, `-0.8`, `0` | pose inicial do robô (à frente do marcador HOME) |
| `map` | `maps/005/map.yaml` | mapa do Nav2 |
| `nav2_params_file` | `config/nav2_params.yaml` | parâmetros do Nav2 |
| `arrival_tolerance` | `0.65` | tolerância do avaliador |
| `max_time_sec` | `600.0` | tempo máximo da prova |
| `dynamic_event_delay_sec` | `45.0` | atraso do evento dinâmico |

### 3.2 Execução em partes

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
```

### 3.3 Build somente dos pacotes deste repositório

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
- LiDAR 2D de 720 raios, 12 m, ruído gaussiano de 1 cm, no tópico `/scan`.
- Câmera de profundidade opcional (o sensor Gazebo fica desativado por padrão
  para não comprometer o tempo real; o link visual `camera_link` permanece).
- IMU em `/imu` para fusão/extensão futura.
- Rodas com colisão esférica e casters elevados 5 mm: garante que as rodas
  fiquem carregadas e tracionem (no Gazebo Classic o contato de cilindro é
  instável e os casters podiam sustentar o robô sem tração).
- Odometria por encoders (`odometry_source=0`), corrigida pelo AMCL.

### 4.2 Nav2 (`config/nav2_params.yaml`)

- AMCL diferencial (`nav2_amcl::DifferentialMotionModel`) no mapa 005.
- Costmaps global e local com camada de obstáculos vinda do LiDAR; os três
  obstáculos móveis do desafio são vistos pelo sensor e desviados.
- Planejador NavFn (A*) e controlador DWB.
- `bt_navigator` com a árvore de navegação padrão do Nav2 (replanejamento,
  recuperações, limpeza de costmap, rotação e ré).
- `velocity_smoother` limitando aceleração e velocidade.

### 4.3 Planejamento de tarefas (`planner.py` + `task_planner.py`)

- **Plano inicial:** resolve o problema de sequenciamento com precedências
  (`T1 < T2`, `T3 < T4`) por programação dinâmica Held-Karp sobre subconjuntos.
  O resultado é a rota euclidiana mínima a partir da pose real do robô.
- **Plano dinâmico:** após `DYNAMIC_CHANGE`, busca a missão atualizada, resolve
  novamente o problema com `PACK_A` bloqueada, `T2/T4` redirecionadas para
  `PACK_B` e `T6/T7` adicionadas, submete o plano e envia `replan_ack`.
- **Execução:** cada tarefa é uma subárvore
  `NavigateToStation -> CompleteTask`. A chegada é confirmada pelo evento
  `ARRIVED` do avaliador (pose real no Gazebo), não pela pose do AMCL.
- **Segurança:** nenhuma navegação é enviada para estação bloqueada depois do
  evento dinâmico; o goal do Nav2 é cancelado imediatamente.
- **Supervisor preditivo de obstáculos dinâmicos:** o robô usa a posição e a
  velocidade publicadas em `/challenge04/dynamic_obstacles/state` e a sua
  própria velocidade para prever a aproximação máxima nos próximos 2,5 s.
  Ele só para se a colisão prevista ficar dentro de 0,95 m (há também um raio
  imediato de 0,65 m). Um carrinho que está perto mas se afastando não bloqueia
  mais o robô. Se ficar 8 s sem progresso, recua 1,2 s e tenta novamente. Isso
  evita tanto a trepidação do DWB quanto o empurrão contra estantes.

### 4.4 Árvore de comportamentos

```text
RetryMission
└── Sequence WarehouseMission
    ├── WaitForSystem              # missão + pose + serviços
    ├── StartChallenge             # /challenge04/start
    ├── Selector PlanOrReplan
    │   ├── Sequence InitialMission
    │   │   ├── SubmitInitialPlan  # Held-Karp + submit_plan
    │   │   ├── ExecuteTasks
    │   │   └── WaitForDynamic     # aguarda o evento das 45 s, se preciso
    │   └── Sequence DynamicReplan
    │       ├── SubmitDynamicPlan  # get_mission + submit + replan_ack
    │       └── ExecuteTasks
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
| Navegação autônoma | Nav2, costmaps, NavFn, DWB, recuperações |
| Árvore de comportamentos | planejador de tarefas e `bt_navigator` do Nav2 |
| Planejamento de tarefas | Held-Karp com precedências e replanejamento |
| Integração ROS 2 | tópicos, serviços, ações, QoS *transient-local* da missão |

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
| Eficiência de sequência | 5 | Held-Karp devolve a rota euclidiana mínima (ratio 1,0) |
| Execução das operações | 8 | 7/7 tarefas, PICK antes de DELIVER, chegada validada pelo avaliador |
| Replanejamento dinâmico | 6 | plano novo válido + `replan_ack` + nenhuma navegação para `PACK_A` |
| Eficiência temporal | 3 | rota curta, velocidade 0,5 m/s, sem paradas desnecessárias |
| **Total** | **30** | |

Observações:

- O plano inicial é submetido **antes** do Nav2 terminar de ativar. Assim os 8
  pontos de planejamento ficam garantidos mesmo se a pilha de navegação demorar.
- A rota inicial ótima a partir da pose de partida (`0, -0.8`) foi de
  **14,79 m**; o plano dinâmico, refeito da pose do evento, ficou em cerca de
  **10 m** (varia com a pose exata no instante do evento).
- Execução validada em 01/12/2026: **29,61/30** em 77,07 s. A perda de
  0,39 ponto é apenas a parcela temporal (2,61/3).

---

## 7. Testes e verificação

Testes puros do planejador (não precisam de ROS/Gazebo):

```bash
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

# Pacote original intacto
./scripts/verify_challenge_unmodified.sh
```

Validação de integração (01/12/2026, Gazebo + Nav2 + avaliador):

```bash
ros2 launch warehouse_robotica solution.launch.py
ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"
```

Resultado: **29,61/30**, 7/7 tarefas, 77,07 s, sem tentativa de navegar para
`PACK_A` após o evento dinâmico.

---

## 8. Pontuação e vídeo

> **Preencher após a execução de sucesso.**

| Item | Valor |
|---|---|
| Data da execução | 01/12/2026 |
| Pontuação final (`/challenge04/get_score`) | **29,61 / 30** (no instante do término) |
| Link do vídeo | _a preencher após a gravação_ |
| Tempo de execução | 77,07 s |
| Tarefas concluídas | 7/7 (T1–T7) |
| Plano inicial / dinâmico | válidos (ratio 1,000) |
| `blocked_navigation_attempt` | `false` |

> O valor de **29,61** é o registrado pelo planejador no instante em que a
> árvore termina. Se você chamar `/challenge04/get_score` alguns segundos
> depois, o avaliador continua contando o tempo e mostra um valor um pouco
> menor (bug 04, documentado na seção 9). Para o relatório, use o valor do
> término.

Roteiro sugerido para o vídeo (3–5 min):

1. Mostrar o comando `ros2 launch warehouse_robotica solution.launch.py`.
2. Mostrar o RViz com mapa, robô, LiDAR e marcadores das estações.
3. Mostrar o log `Plano inicial otimo: [...]`.
4. Mostrar a execução das tarefas e a chegada em `PACK_A`.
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
| `Nome 3` | planejador Held-Karp, árvore de comportamentos, replanejamento |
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
