# Prova 04 — Planejamento de tarefas no AWS RoboMaker Small Warehouse (v0.4.9)

Pacote ROS 2 Humble / Gazebo Classic 11 (`ament_python`) baseado no mundo `aws_robomaker_small_warehouse_world`. Inclui avaliador de missão logística, serviços ROS 2, placas de identificação das estações, círculo colorido no objetivo ativo e três obstáculos móveis com colisão física, detectáveis por LiDAR 2D.

[Demonstração simples do funcionamento da tarefa com tudo manual e require_plan_submission:= false.](https://drive.google.com/file/d/1wk9o-A0wy7rBiDrNnaD-kFOKjQDnGGEW/view?usp=sharing)

## 1. Instalação

O mundo AWS é uma dependência externa. Compile sua branch `ros2` no mesmo workspace:

```bash
mkdir -p ~/robotica_ws/src
cd ~/robotica_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone git@github.com:davihdsantos/warehouse_task_challenge.git
cd ~/robotica_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

## 2. Configuração e execução

**Todos os parâmetros iniciais devem ser definidos em `config/challenge.yaml`.** Edite esse arquivo antes de iniciar a prova. Não passe parâmetros de configuração pela linha de comando do `ros2 launch`.

Principais parâmetros:

| Seção | Parâmetros |
|---|---|
| `challenge` | `robot_name`, `arrival_tolerance`, `max_time_sec`, `verbose`, `verbose_state_period_sec`, `color_logs`, `visual_debug`, `require_plan_submission` |
| `simulation` | `headless`, `start_rviz`, `mapping_mode`, `warehouse_world` |
| `mission` | arquivos JSON, `randomize`, `random_seed`, `position_jitter_m` |
| `visual` | placas das estações, círculo do objetivo ativo, raio, altura e segmentos |
| `dynamic_obstacles` | habilitação, arquivo de configuração e serviço Gazebo |
| `dynamic_event` | habilitação e atraso do evento logístico |

Exemplos de ajustes em `config/challenge.yaml`:

```yaml
challenge:
  robot_name: "student_robot"
  verbose: true
  color_logs: true
  visual_debug: true
  require_plan_submission: true
  max_time_sec: 600.0

simulation:
  mapping_mode: false          # true: inicia o mundo sem inserir obstaculos dinamicos

mission:
  randomize: false              # false: pontos/tarefas estaticos; true: cenario aleatorio
  random_seed: -1               # -1: nova semente; inteiro >=0: repete o mesmo cenario
  position_jitter_m: 0.25       # deslocamento maximo dos pontos operacionais; HOME fica fixo

dynamic_obstacles:
  enabled: true                 # habilita os obstaculos quando mapping_mode=false

dynamic_event:
  enabled: true
  delay_sec: 45.0
```

Para mapear o armazem sem obstaculos moveis, defina `simulation.mapping_mode: true`. Isso impede a insercao dos modelos com colisao no SDF e nao inicia o `dynamic_obstacle_manager`; o evento logistico e independente e continua sendo controlado por `dynamic_event.enabled`. `dynamic_obstacles.enabled: false` tambem impede os obstaculos, mesmo fora do modo de mapeamento.

Perfis recomendados:

- **Mapeamento:** `simulation.mapping_mode: true` e `mission.randomize: false`.
- **Testes das equipes:** `simulation.mapping_mode: false` e `mission.randomize: false`.
- **Pontuacao com cenario sorteado:** `simulation.mapping_mode: false` e `mission.randomize: true`.

A configuracao padrao (`mission.randomize: false`) usa exatamente `stations.json` e `mission.json`, indicada para desenvolvimento e testes. Para uma rodada de pontuacao com pontos e tarefas aleatorios, altere `mission.randomize: true`. O avaliador desloca cada ponto operacional em um raio maximo de `position_jitter_m` ao redor das coordenadas-base, mantendo `HOME` fixo; escolhe aleatoriamente tres RACKs distintos, os produtos, a area de entrega inicial, a area alternativa de entrega e associa as tarefas T1–T7 a esses pontos. A estrutura de dependencias e os pesos de pontuacao permanecem iguais. `random_seed: -1` gera um cenario novo a cada execucao; um inteiro >= 0 reproduz exatamente o mesmo cenario. A semente e as atribuicoes geradas aparecem em `/challenge04/mission` e `/challenge04/score`. Use o modo estatico para testes e habilite a randomizacao somente para a avaliacao oficial, conforme necessario.

Inicie o mundo e os recursos da prova:

```bash
ros2 launch warehouse_task_challenge arena.launch.py
```

O robô da equipe deve ser iniciado pelo launch/bringup próprio, próximo de `HOME`. O parâmetro `challenge.robot_name` deve corresponder exatamente ao nome do modelo no Gazebo, não ao namespace ROS. O avaliador usa `/gazebo/model_states` para obter a pose verdadeira do robô e não publica `cmd_vel` nem controla a navegação.

## 3. Missão e evento dinâmico

No modo estatico, a missao inicial e definida em `config/mission.json`. No modo aleatorio, esse arquivo serve como modelo da estrutura de tarefas e o avaliador gera atribuicoes/posicoes ao iniciar. A tabela abaixo mostra somente a configuracao estatica padrao:

| ID | Operação | Item | Estação | Dependência |
|---|---|---|---|---|
| T1 | PICK | SKU-A | RACK_A | — |
| T2 | DELIVER | SKU-A | PACK_A | T1 |
| T3 | PICK | SKU-B | RACK_B | — |
| T4 | DELIVER | SKU-B | PACK_A | T3 |
| T5 | INSPECT | — | AUDIT | — |

Com `dynamic_event.enabled: true`, após o atraso configurado contado a partir de `/challenge04/start`, uma das áreas PACK é bloqueada, as entregas pendentes são redirecionadas para a outra e são adicionadas T6 (PICK) e T7 (DELIVER, dependente de T6). No modo estático, a área bloqueada é PACK_A e a alternativa é PACK_B. No modo aleatório, essas duas áreas são sorteadas como bloqueada/inicial e alternativa, e o RACK e o produto de T6 também são sorteados. Se o evento estiver desativado, a missão termina após T1–T5.

As posicoes-base das estacoes estao em `config/stations.json`. No modo estatico, sao usadas sem alteracao; no modo aleatorio, servem como centros dos deslocamentos limitados definidos por `mission.position_jitter_m`. O marcador visual recebe as coordenadas efetivas pelo topico `/challenge04/mission`.

## 4. Avaliação

| Critério | Pontos |
|---|---:|
| Planejamento e dependências | 8 |
| Eficiência da sequência | 5 |
| Execução das operações | 8 |
| Replanejamento dinâmico | 6 |
| Eficiência temporal | 3 |
| **Total** | **30** |

A eficiência da sequência compara a rota avaliada com a menor rota que respeita as dependências, usando distâncias euclidianas entre estações. A eficiência temporal decai linearmente até o limite de tempo. A execução valida pose verdadeira, chegada, dependências e consistência de coleta/entrega. O avaliador registra as operações logicamente; não simula braço manipulador nem movimenta caixas físicas.

Com `dynamic_event.enabled: false`, os critérios exclusivos da fase dinâmica não são aplicáveis e o campo `maximum` de `/challenge04/score` passa a indicar 21 pontos. Nesse modo, a prova serve para testar a missão inicial e não deve ser comparada diretamente com a avaliação completa de 30 pontos.

## 5. Serviços ROS 2

Todos os serviços usam `std_srvs/srv/Trigger`; os dados JSON são retornados no campo `response.message`.

```bash
# Consultar tarefas pendentes, tarefas liberadas, estações e bloqueios
ros2 service call /challenge04/get_task std_srvs/srv/Trigger "{}"

# Consultar a missão completa
ros2 service call /challenge04/get_mission std_srvs/srv/Trigger "{}"

# Iniciar a prova e o cronômetro
ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"

# Consultar a pontuação
ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"

# Reiniciar o avaliador (não reinicia o Gazebo nem teletransporta o robô)
ros2 service call /challenge04/reset std_srvs/srv/Trigger "{}"
```

## 6. Tópicos e publicação manual

| Tópico | Tipo | Conteúdo |
|---|---|---|
| `/challenge04/mission` | `std_msgs/msg/String` | Missão atual e coordenadas (JSON; transient-local) |
| `/challenge04/commands` | `std_msgs/msg/String` | Comandos do planejador (JSON) |
| `/challenge04/events` | `std_msgs/msg/String` | Início, navegação, chegada, tarefas, evento e término |
| `/challenge04/score` | `std_msgs/msg/String` | Pontuação parcial/final (JSON) |
| `/challenge04/visual_objective` | `std_msgs/msg/String` | Tarefa e estação do objetivo ativo (JSON; transient-local) |
| `/challenge04/dynamic_obstacles/state` | `std_msgs/msg/String` | Diagnóstico das posições/velocidades dos obstáculos |

Em terminais separados, acompanhe as publicações:

```bash
ros2 topic echo /challenge04/mission
ros2 topic echo /challenge04/events
ros2 topic echo /challenge04/score
ros2 topic echo /challenge04/visual_objective
```

### Exemplo de execução manual

O exemplo abaixo usa o modo manual (`challenge.require_plan_submission: true` no YAML) e envia o plano `T1, T3, T5, T2, T4`, respeitando as dependências. Primeiro, inicie a prova e submeta a sequência:

```bash
ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"submit_plan\",\"task_order\":[\"T1\",\"T3\",\"T5\",\"T2\",\"T4\"]}'}"
```

Para cada tarefa, envie `navigate` com a estação. A integração da equipe deve converter o destino informado em objetivo do seu sistema de navegação (Nav2 ou outro). **Publicar `navigate` não move o robô por si só.** Aguarde o evento `ARRIVED` em `/challenge04/events` e então envie `complete` para registrar a operação:

```bash
# T1 — PICK SKU-A em RACK_A
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"navigate\",\"station\":\"RACK_A\"}'}"
# Após ARRIVED:
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"complete\",\"task_id\":\"T1\"}'}"

# T3 — PICK SKU-B em RACK_B
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"navigate\",\"station\":\"RACK_B\"}'}"
# Após ARRIVED:
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"complete\",\"task_id\":\"T3\"}'}"

# T5 — INSPECT em AUDIT
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"navigate\",\"station\":\"AUDIT\"}'}"
# Após ARRIVED:
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"complete\",\"task_id\":\"T5\"}'}"

# T2 — DELIVER SKU-A em PACK_A
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"navigate\",\"station\":\"PACK_A\"}'}"
# Após ARRIVED:
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"complete\",\"task_id\":\"T2\"}'}"

# T4 — DELIVER SKU-B em PACK_A (permanece na estação)
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"complete\",\"task_id\":\"T4\"}'}"
```

O protocolo não possui comandos separados `pick`, `deliver` ou `inspect`: a operação é determinada pelo tipo da tarefa e registrada com `complete`. O avaliador só aceita a conclusão quando a pose verdadeira está dentro da tolerância, as dependências foram cumpridas e, para `DELIVER`, o item já foi coletado.

**Os IDs são fixos e não representam a posição na rota.** T1 é sempre o PICK em RACK_A e T5 é a inspeção em AUDIT. No modo automático (`challenge.require_plan_submission: false`), consulte `automatic_reference_order` em `/challenge04/get_task` e use `task_id: "CURRENT"` para concluir a tarefa indicada pelo objetivo ativo:

```bash
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"complete\",\"task_id\":\"CURRENT\"}'}"
```

No modo manual, quando ocorrer o evento dinâmico, consulte novamente `/challenge04/get_task` e `/challenge04/mission`, envie um novo `submit_plan` com as tarefas pendentes (incluindo T6/T7, quando aplicáveis) e confirme o replanejamento:

```bash
ros2 topic pub --once /challenge04/commands std_msgs/msg/String \
  "{data: '{\"action\":\"replan_ack\",\"reason\":\"plano atualizado para PACK_B\"}'}"
```

## 7. Debug visual, verbose e obstáculos

O debug visual mantém placas/postes de identificação nas estações e mostra **um único círculo no piso**, somente na estação da próxima tarefa ativa: azul para `PICK`, verde para `DELIVER` e amarelo para `INSPECT`. O círculo é removido ao avançar a missão, enquanto aguarda início/plano, durante replanejamento sem plano válido e ao terminar. Os marcadores não possuem colisão.

Com `challenge.verbose: true`, o avaliador informa o estado da prova e a leitura de `/gazebo/model_states`. Com `challenge.color_logs: true`, os prefixos são diferenciados: ciano `[AVALIADOR]`, magenta `[DEBUG VISUAL]` e amarelo `[OBSTACULOS]`; mensagens externas mantêm o formato padrão dos respectivos nós.

Os tres obstaculos dinamicos tem colisao fisica e percorrem trajetorias de ida e volta pelos corredores. Sao inseridos no mundo somente quando `simulation.mapping_mode: false` e `dynamic_obstacles.enabled: true`; o `dynamic_obstacle_manager` inicia o movimento com `/challenge04/start`. As trajetórias e dimensões estão em `config/dynamic_obstacles.json` e `config/dynamic_obstacles.sdf`. Os grupos devem detectar os obstáculos pelo próprio `sensor_msgs/msg/LaserScan`; o tópico de estado é apenas diagnóstico.

## 8. Referência de estações

`config/stations.json` define as coordenadas de aproximação no frame `world`:

- `HOME`: referência de largada.
- `RACK_A`: coleta próxima à ShelfF.
- `RACK_B`, `RACK_C`, `RACK_D`: coleta próxima às estantes do corredor direito.
- `PACK_A`, `PACK_B`: áreas de entrega.
- `AUDIT`: ponto de inspeção.

Ajuste essas posições em `stations.json` caso a versão local do mundo, o footprint do robô ou o mapa de navegação exijam pontos de aproximação diferentes.
