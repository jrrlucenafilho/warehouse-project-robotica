# Arquitetura da solução

Documento de apoio para a apresentação e para a manutenção do código.

## 1. Visão geral

```text
┌──────────────────────────────────────────────────────────────────────────┐
│ Gazebo Classic 11 — AWS RoboMaker Small Warehouse                        │
│  • mundo original + obstáculos móveis (pacote do desafio)                │
│  • robô diferencial (pacote warehouse_robotica)                          │
└───────────────┬──────────────────────────────────────────────────────────┘
                │ /scan, /odom, /camera/..., /imu, /clock
                ▼
┌───────────────────────────────┐        ┌─────────────────────────────────┐
│ Nav2                          │        │ Avaliador original              │
│  map_server + AMCL            │        │  /challenge04/mission (latched) │
│  planner_server (SMAC 2D)     │        │  /challenge04/events            │
│  controller_server (DWB)      │        │  /challenge04/commands          │
│  bt_navigator + recoveries    │        │  /challenge04/{start,get_score} │
└───────────────┬───────────────┘        └───────────────┬─────────────────┘
                │ navigate_to_pose (ação)                │
                ▼                                        ▼
┌──────────────────────────────────────────────────────────────────────────┐
│ warehouse_robotica/task_planner (py_trees)                               │
│  • vizinho mais próximo com precedências (Held-Karp opcional)          │
│  • submit_plan / replan_ack                                              │
│  • subárvore por tarefa: NavigateToStation → CompleteTask                │
└──────────────────────────────────────────────────────────────────────────┘
```

## 2. Frames e TF

```text
map ──(AMCL)──> odom ──(diff_drive/Gazebo)──> base_footprint ──(URDF)──> base_link
                                                                    ├──> laser
                                                                    ├──> camera_link
                                                                    └──> imu_link
```

- `map` é o frame do mapa 005 do pacote AWS.
- `odom` vem do plugin diferencial (encoders).
- `base_footprint` é a projeção no chão; `base_link` fica 0,12 m acima.
- O LiDAR está a 0,42 m do chão, dentro da faixa dos obstáculos (0,10–1,02 m).

## 3. Nós em execução

| Nó | Pacote | Função |
|---|---|---|
| `challenge04_evaluator` | original | valida pose, tarefas, planos e pontuação |
| `marker_spawner` | original | sinalização visual das estações |
| `dynamic_obstacle_manager` | original | move os três obstáculos |
| `robot_state_publisher` | `robot_state_publisher` | TF do URDF e `/robot_description` |
| `spawn_warehouse_robot` | `gazebo_ros` | cria o modelo `student_robot` |
| `map_server` | `nav2_map_server` | carrega `maps/005/map.yaml` |
| `amcl` | `nav2_amcl` | localização probabilística |
| `planner_server` | `nav2_planner` | SMAC 2D (A*) |
| `controller_server` | `nav2_controller` | DWB |
| `bt_navigator` | `nav2_bt_navigator` | árvore de navegação do Nav2 |
| `behavior_server` | `nav2_behaviors` | recuperações (spin, back-up, wait) |
| `velocity_smoother` | `nav2_velocity_smoother` | limita aceleração/velocidade |
| `warehouse_task_planner` | `warehouse_robotica` | planejamento e execução lógica |

## 4. Planejamento ótimo

O avaliador compara a rota submetida com a menor rota que respeita as
precedências, partindo da pose real do robô no instante da submissão.

O padrão é a heurística do **vizinho mais próximo**: a cada passo escolhe a
tarefa liberada cuja estação está mais perto da posição atual. Ela respeita as
precedências e evita o traçado "passa pela estação próxima e vai até a mais
longe" que o plano euclidiano mínimo produz. Para demonstrar o ótimo exato,
use `planning_strategy:=optimal`.

`warehouse_robotica/planner.py` contém as duas estratégias:

1. Filtra as tarefas pendentes (`tasks - completed_tasks`).
2. Restringe as dependências às tarefas pendentes (dependências já concluídas não
   impõem ordem).
3. `nearest_order` (padrão): a cada passo escolhe a tarefa liberada mais próxima.
4. `optimal_order` (opcional): Held-Karp sobre subconjuntos:
   - `dp[mask][last]` = menor distância para visitar `mask` e terminar em `last`;
   - uma tarefa só pode ser adicionada se todas as suas dependências estiverem
     em `mask`;
   - a distância é euclidiana entre estações, igual à métrica do avaliador.
5. Reconstrói a ordem (backtracking no caso Held-Karp).

Held-Karp tem complexidade `O(2^n · n²)` com `n ≤ 7` e devolve a rota de ratio
1,0; o vizinho mais próximo devolve uma rota um pouco mais longa (ratio ~0,92
no plano inicial), porém com um traçado mais intuitivo.

## 5. Árvore de comportamentos

`task_planner.py` usa `py_trees`:

```text
RetryMission (1000 tentativas)
└── Sequence WarehouseMission
    ├── WaitForSystem         # missão, pose, serviços
    ├── StartChallenge        # /challenge04/start
    ├── Selector PlanOrReplan
    │   ├── Sequence InitialMission
    │   │   ├── SubmitInitialPlan
    │   │   ├── ExecuteTasks
    │   │   └── WaitForDynamic
    │   └── Sequence DynamicReplan
    │       ├── SubmitDynamicPlan
    │       └── ExecuteTasks
    └── LogFinalScore
```

`ExecuteTasks` é um comportamento composto que, a cada tarefa, monta e tica:

```text
Sequence Task[Tn]
├── NavigateToStation
└── CompleteTask
```

`WaitForDynamic` mantém a missão viva quando as cinco tarefas iniciais terminam
antes dos 45 s. Sem ele o nó encerraria e nunca trataria `T6/T7`; ao receber o
evento, o leaf devolve `FAILURE` para o seletor ativar o ramo dinâmico.

### Por que o plano inicial é submetido antes do Nav2?

Os 8 pontos de planejamento dependem apenas da missão e da pose do robô. O nó
chama `/start` e submete o plano assim que esses dados existem; a execução
espera o action server `navigate_to_pose`. Assim, mesmo que o Nav2 demore para
ativar, os pontos de planejamento estão garantidos. O cronômetro começa cedo,
mas o custo temporal disso é pequeno (≈ 0,07 ponto por 15 s).

### Pose usada no planejamento

O planejamento calcula a rota a partir da pose estimada pelo AMCL
(`/amcl_pose`); a solução não lê nenhuma pose do Gazebo. O avaliador mede a
eficiência a partir da pose real, então o ratio previsto no log pode diferir
um pouco do ratio do avaliador quando o AMCL tem erro. A navegação também usa
AMCL/Nav2, com ruído e incerteza normais da pilha.

## 6. Replanejamento dinâmico

Sequência executada quando chega `DYNAMIC_CHANGE` (45 s após o start):

1. `ExecuteTasks` detecta `dynamic_pending`, cancela o goal do Nav2 e retorna
   `FAILURE`.
2. O seletor ativa `DynamicReplan`.
3. `SubmitDynamicPlan` chama `/challenge04/get_mission` para obter a missão
   fresca (`PACK_A` bloqueada, `T2/T4 → PACK_B`, `T6/T7`).
4. Calcula a nova ordem ótima a partir da pose atual.
5. Envia `submit_plan` e espera `PLAN_ACCEPTED` com `phase=DYNAMIC`.
6. Envia `replan_ack` e espera `REPLAN_ACKNOWLEDGED`.
7. Libera `ExecuteTasks` com o novo plano.

`NavigateToStation` também verifica `blocked_stations` antes de publicar
`navigate`; depois do evento, `PACK_A` nunca é enviada como destino. Isso evita
o flag `blocked_navigation_attempt`, que zera os 6 pontos de replanejamento.

## 7. Tratamento de falhas

| Falha | Tratamento |
|---|---|
| Nav2 rejeita/aborta goal | até 3 retentativas com 1 s de intervalo |
| Nav2 chega mas `ARRIVED` não chega | espera 3 s e reenvia o goal |
| `complete` rejeitado | repete a tarefa uma vez; depois falha a subárvore |
| plano inválido | recalcula e reenvia até 3 vezes |
| evento dinâmico durante navegação | cancela goal e vai para o ramo dinâmico |
| `get_mission` indisponível | usa a missão em cache após 0,5 s |
| avaliador reiniciado | `RESET` limpa o estado local e a árvore recomeça |

## 8. Limitações conhecidas

- A navegação depende da qualidade do mapa 005 e da calibração do AMCL.
- O robô não manipula fisicamente caixas; o projeto mede planejamento de alto
  nível, como documentado no README original.
- O planejador usa distância euclidiana (a mesma métrica do avaliador), não o
  custo real do NavFn. Em versões futuras, pode-se usar uma matriz de custos
  pré-computada.
- A câmera de profundidade está com o sensor Gazebo desativado por padrão
  (o link visual permanece); a IMU publica dados, mas ainda não é usada na
  tomada de decisão.
- O supervisor de obstáculos dinâmicos compara o histórico do menor alcance
  frontal com a velocidade do robô e faz um desvio ativo para o lado mais
  livre quando algo se aproxima mais rápido do que o robô poderia; se ficar
  sem progresso por 8 s, recua 2,0 s e tenta novamente.
