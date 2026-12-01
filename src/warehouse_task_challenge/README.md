# warehouse_task_challenge - Planejamento de tarefas no AWS RoboMaker Small Warehouse

Pacote ROS 2 Humble / Gazebo Classic 11 (`ament_python`) que usa o mundo original `aws_robomaker_small_warehouse_world` e acrescenta avaliador, missão logística, serviços, sinalização no Gazebo/RViz e três obstáculos móveis com colisão física, perceptíveis por LiDAR 2D.

## 1. Dependências e instalação

O mundo é uma dependência externa. Recomenda-se compilar a branch `ros2` a partir do código-fonte para que os modelos e caminhos `GAZEBO_MODEL_PATH` sejam exportados corretamente.

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone https://github.com/davihdsantos/warehouse_task_challenge
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to warehouse_task_challenge
source install/setup.bash
```

## 2. Iniciar o mundo e os recursos da prova

```bash
ros2 launch warehouse_task_challenge arena.launch.py robot_name:=student_robot
```

Argumentos opcionais:

- `robot_name`: nome exato do modelo no Gazebo (não é namespace ROS), padrão `student_robot`.
- `headless:=True`: executar sem janela Gazebo.
- `start_rviz:=False`: desativar RViz.
- `arrival_tolerance:=0.65`: distância máxima, em metros, para validar chegada.
- `dynamic_event_delay_sec:=45.0`: atraso até a mudança dinâmica.
- `max_time_sec:=600.0`: tempo máximo contado a partir do serviço start.
- Os três obstáculos móveis são configurados em `config/dynamic_obstacles.json`; por padrão, movem-se a 0,31–0,38 m/s e iniciam com `/challenge04/start`.
- `warehouse_world:=/caminho/para/small_warehouse.world`: permite apontar para outro SDF compatível.

O launch usa o `small_warehouse.launch.py` do pacote AWS. Antes de iniciar o Gazebo, cria uma cópia temporária do SDF original e acrescenta o plugin `libgazebo_ros_state.so`, sem modificar os arquivos instalados do mundo. Assim, o avaliador recebe `/gazebo/model_states` e mede a pose verdadeira do modelo.

O robô da equipe continua sendo carregado pelo launch/bringup da própria equipe. Inicie-o no ponto livre próximo de `HOME=(0,0)` ou altere o ponto inicial no seu launch. O avaliador não publica `cmd_vel` e não controla a navegação.

## 3. Serviços

Todos os serviços usam `std_srvs/srv/Trigger`; o JSON é retornado no campo `response.message`.

```bash
# Obter tarefas pendentes, tarefas liberadas, estações, fase e bloqueios
ros2 service call /challenge04/get_task std_srvs/srv/Trigger "{}"

# Obter a missão completa
ros2 service call /challenge04/get_mission std_srvs/srv/Trigger "{}"

# Iniciar prova e cronômetro
ros2 service call /challenge04/start std_srvs/srv/Trigger "{}"

# Consultar pontuação atual
ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"

# Reiniciar avaliador (não reinicia o Gazebo nem teletransporta o robô)
ros2 service call /challenge04/reset std_srvs/srv/Trigger "{}"
```

`/challenge04/get_task` não escolhe a ordem pelo grupo: retorna o catálogo pendente e `ready_tasks`, permitindo que o planejador da equipe decida a próxima tarefa.

## 4. Tópicos e protocolo de comando

- `/challenge04/mission` (`std_msgs/msg/String`, JSON, QoS transient-local): missão atual e coordenadas.
- `/challenge04/commands` (`std_msgs/msg/String`, JSON): comandos do planejador.
- `/challenge04/events` (`std_msgs/msg/String`): chegada, validação de tarefas, bloqueios e término.
- `/challenge04/score` (`std_msgs/msg/String`): pontuação parcial/final.
- `/challenge04/visual_markers` (`visualization_msgs/msg/MarkerArray`): círculos e rótulos para RViz.

### Solicitar deslocamento para uma estação

O nó de planejamento envia o destino lógico; a equipe deve integrar esse evento à sua própria navegação (por exemplo, convertendo a coordenada da estação em objetivo Nav2 ou no serviço de navegação próprio).

```bash
ros2 topic pub --once /challenge04/commands std_msgs/msg/String "{data: '{"action":"navigate","station":"RACK_A"}'}"
```

O avaliador publica `ARRIVED` quando a pose real no Gazebo estiver dentro da tolerância. Só então a operação pode ser concluída:

```bash
ros2 topic pub --once /challenge04/commands std_msgs/msg/String "{data: '{"action":"complete","task_id":"T1"}'}"
```

### Enviar o plano elaborado pelo grupo

O plano é a lista ordenada das tarefas pendentes. Dependências já concluídas podem ser omitidas.

```bash
ros2 topic pub --once /challenge04/commands std_msgs/msg/String "{data: '{"action":"submit_plan","task_order":["T1","T3","T5","T2","T4"]}'}"
```

Após receber a atualização dinâmica, enviar a nova ordem com as tarefas ainda pendentes mais `T6` e `T7`, depois confirmar:

```bash
ros2 topic pub --once /challenge04/commands std_msgs/msg/String "{data: '{"action":"replan_ack","reason":"plano atualizado para PACK_B"}'}"
```

## 5. Missão logística

### Missão inicial

| ID | Operação | Item | Estação | Dependência |
|---|---|---|---|---|
| T1 | PICK | SKU-A | RACK_A | — |
| T2 | DELIVER | SKU-A | PACK_A | T1 |
| T3 | PICK | SKU-B | RACK_B | — |
| T4 | DELIVER | SKU-B | PACK_A | T3 |
| T5 | INSPECT | — | AUDIT | — |

### Evento dinâmico

45 s após `/challenge04/start` (configurável):

1. `PACK_A` é interditada e sinalizada em vermelho no ambiente.
2. Entregas pendentes `T2` e `T4` são redirecionadas para `PACK_B`.
3. Novas tarefas são adicionadas: `T6` coleta `SKU-C` em `RACK_D`; `T7` entrega `SKU-C` em `PACK_B`, dependendo de `T6`.
4. O grupo deve obter a missão atualizada, submeter um novo plano e enviar `replan_ack`.

Se T2 ou T4 já tiver sido concluída em PACK_A antes do evento, ela permanece concluída; somente tarefas ainda pendentes são redirecionadas.

## 6. Estações e marcadores

O arquivo `config/stations.json` define as coordenadas no frame `world`. Elas foram posicionadas em relação às coordenadas declaradas no SDF do warehouse: a ShelfF está centrada em aproximadamente `(-5.795, -0.957)` e a linha ShelfD/ShelfE em `x=4.732`, com centros distribuídos ao longo de `y`.

- `RACK_A`: ponto de aproximação da ShelfF.
- `RACK_B`, `RACK_C`, `RACK_D`: pontos de aproximação das estantes do corredor direito.
- `PACK_A`, `PACK_B`: áreas de entrega propostas em piso livre.
- `AUDIT`: ponto proposto para inspeção.
- `HOME`: referência de largada.

Os pontos são coordenadas de aproximação, não centros das estantes. Como pequenas variações na versão local do SDF, posição do robô, footprint e mapa de navegação podem exigir ajuste, confira as marcas na primeira execução e edite `config/stations.json` se necessário.

O `marker_spawner` cria no Gazebo discos coloridos, postes e placas sem colisão física. Também publica textos e círculos RViz em `/challenge04/visual_markers`; por padrão, o launch abre RViz com o arquivo `rviz/warehouse_challenge.rviz`. A estação bloqueada recebe sinalização vermelha.

### Obstáculos dinâmicos detectáveis por LiDAR 2D

O mundo temporário também recebe três modelos Gazebo com geometria de colisão real: dois carrinhos/caixas retangulares e um tambor cilíndrico. As dimensões horizontais variam de aproximadamente 0,76 a 0,92 m e a altura é de 0,92 a 1,02 m. As colisões atravessam a faixa vertical habitual de um LiDAR 2D instalado em um robô móvel (aprox. 0,10–0,90 m); portanto, os retornos vêm do sensor simulado e não de marcadores RViz.

O nó `dynamic_obstacle_manager` move os modelos em trajetórias de ida e volta pelos corredores, usando `gazebo_msgs/srv/SetEntityState` fornecido pelo plugin `libgazebo_ros_state.so`, sob o serviço `/gazebo/set_entity_state`. As velocidades nominais configuradas são 0,31, 0,34 e 0,38 m/s. O movimento começa no evento `STARTED` publicado pelo avaliador e é interrompido/reposicionado quando ocorre `RESET`.

O tópico de diagnóstico `/challenge04/dynamic_obstacles/state` (`std_msgs/msg/String`, JSON) informa poses e velocidades para o operador/instrutor; ele não é necessário para a navegação e não deve ser usado pelos grupos como substituto do LiDAR. Os grupos devem detectar os obstáculos pelo tópico `sensor_msgs/msg/LaserScan` do próprio robô.

As trajetórias e dimensões podem ser alteradas em `config/dynamic_obstacles.json`; os modelos físicos são definidos em `config/dynamic_obstacles.sdf`. Se a altura do LiDAR da plataforma for diferente, ajuste a altura dos corpos para que a faixa do scanner intercepte a geometria.


## 7. Critérios de avaliação — 30 pontos

| Critério | Pontos | Regra |
|---|---:|---|
| Planejamento e dependências | 8 | Cobertura das tarefas da missão inicial e precedências respeitadas no plano submetido. |
| Eficiência de sequência | 5 | Comparação do comprimento da sequência enviada com o menor percurso que respeita as dependências, usando distância euclidiana entre estações. |
| Execução das operações | 8 | 8/7 por tarefa concluída corretamente: posição validada, dependências respeitadas e fluxo PICK/DELIVER consistente. |
| Replanejamento dinâmico | 6 | Plano atualizado válido, reconhecimento do evento e nenhuma tentativa de navegação para a estação bloqueada. |
| Eficiência temporal | 3 | Decaimento linear: `3 * max(0, 1 - tempo_decorrido/tempo_limite)`. |
| **Total** | **30** | |

A distância ótima é calculada enumerando ordens topologicamente válidas para o conjunto de tarefas pendentes. O percurso começa na pose real do robô no instante da submissão; se ela ainda não estiver disponível, usa `HOME`.

O avaliador registra operações logicamente. Ele não move caixas/paletes físicos nem simula braço manipulador: esta prova mede o planejamento de tarefas de alto nível, seleção/ordenação de objetivos e replanejamento. A navegação física é delegada à pilha da equipe.

## 8. Diagnóstico

```bash
ros2 topic echo /challenge04/events
ros2 topic echo /challenge04/score
ros2 topic echo /challenge04/dynamic_obstacles/state
ros2 topic echo /gazebo/model_states
ros2 service list | grep challenge04
```

Se `/gazebo/model_states` não existir, confirme que `libgazebo_ros_state.so` está instalado no `gazebo_ros_pkgs`. Se os discos do Gazebo não aparecerem, confirme `/spawn_entity` e o carregamento de `libgazebo_ros_factory.so`. O nó do avaliador usa `robot_name` igual ao nome do modelo no Gazebo, não o namespace ROS.
