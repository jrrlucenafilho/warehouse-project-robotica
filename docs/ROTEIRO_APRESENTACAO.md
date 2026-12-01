# Roteiro da apresentação (15 min + 5 min de perguntas)

> A apresentação é presencial e todos os integrantes devem falar. A nota é
> individual. Ensaiem com o Gazebo já rodando para não perder tempo.

## Antes de começar (checklist de 2 min)

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch warehouse_robotica solution.launch.py
```

- [ ] Gazebo abriu com o armazém e o robô laranja.
- [ ] RViz mostra mapa, robô, `/scan` e marcadores das estações.
- [ ] Log do planejador mostrou `Sistema pronto` e `Plano inicial otimo`.
- [ ] `/challenge04/events` está recebendo `NAVIGATION_REQUESTED` / `ARRIVED`.

Plano B: se o Gazebo travar, use o vídeo gravado e o `rviz2` com um bag, ou
mostre os logs salvos. Nunca reinicie o computador durante a apresentação.

## Bloco 1 — Contexto e arquitetura (3 min) — Integrante A

- O desafio: transporte de pacotes, 30 pontos, 600 s.
- O que o avaliador mede: planejamento, sequência, execução, replanejamento e
  tempo.
- Estrutura do repositório: pacote original intacto + pacote da solução.
- Diagrama de nós e TF (`docs/ARQUITETURA.md`).
- Escolha do robô diferencial: URDF próprio, LiDAR 2D, IMU e câmera (visual/opcional),
  IMU, odometria por encoders.

## Bloco 2 — Robô e Nav2 (3 min) — Integrante B

- Mostrar o URDF no RViz (RobotModel) e os tópicos:
  ```bash
  ros2 topic hz /scan
  ros2 run tf2_ros tf2_echo map base_footprint
  ```
- Explicar AMCL + mapa 005, costmaps e DWB.
- Mostrar os três obstáculos móveis e o LiDAR detectando-os.
- Falar sobre o ruído: LiDAR gaussiano, odometria por encoder, AMCL corrigindo.
- Mostrar uma meta manual no RViz (opcional, mas cuidado para não atrapalhar a
  execução automática).

## Bloco 3 — Planejamento e árvore de comportamentos (4 min) — Integrante C

- Abrir `planner.py` e explicar o Held-Karp com precedências.
- Mostrar o log `Plano inicial otimo: ['T1', 'T5', 'T3', 'T4', 'T2']`.
- Abrir `task_planner.py` e mostrar a árvore:
  `Retry → Sequence → Selector(initial, dynamic)`.
- Explicar por que o plano é submetido antes do Nav2 ativar.
- Explicar a subárvore por tarefa: `NavigateToStation → CompleteTask`.

## Bloco 4 — Replanejamento dinâmico (3 min) — Integrante D (ou A)

- Aos 45 s, `PACK_A` é bloqueada, `T2/T4` vão para `PACK_B`, entram `T6/T7`.
- Mostrar ao vivo:
  ```bash
  ros2 topic echo /challenge04/events
  ros2 topic echo /challenge04/score
  ```
- Destacar `DYNAMIC_CHANGE`, o novo plano, `PLAN_ACCEPTED` (DYNAMIC) e
  `REPLAN_ACKNOWLEDGED`.
- Mostrar que `blocked_navigation_attempt=false` no `get_score`.
- Explicar o cancelamento do goal e a checagem de `blocked_stations`.

## Bloco 5 — Resultados, bugs e melhorias (2 min) — Integrante A/B

- Mostrar a pontuação:
  ```bash
  ros2 service call /challenge04/get_score std_srvs/srv/Trigger "{}"
  ```
- Tabela de critérios e quanto foi obtido.
- Principais problemas encontrados no repositório original
  (`docs/PROBLEMAS_ENCONTRADOS.md`) e por que não foram corrigidos aqui.
- O que melhoraria: SLAM/fusão de sensores, custo real de rota, predição de
  obstáculos, manipulação física.

## Perguntas prováveis (5 min)

| Pergunta | Resposta curta |
|---|---|
| Por que Held-Karp e não genético? | 7 tarefas → solução exata em microssegundos; não precisa de heurística. |
| Por que a rota é euclidiana? | É exatamente a métrica do avaliador; otimizar outra coisa perderia pontos. |
| Como o robô sabe que chegou? | Evento `ARRIVED` do avaliador, que usa a pose real do Gazebo. |
| E se o Nav2 falhar? | 3 retentativas, recuperações do Nav2 e retry da árvore. |
| Como evitam navegar para `PACK_A` bloqueada? | `dynamic_pending` cancela o goal e `blocked_stations` é checado antes de enviar. |
| O que é o `replan_ack`? | Confirmação explícita do novo plano; sem ela o avaliador não dá os 6 pontos. |
| Por que não corrigiram os bugs? | A avaliação precisa do código original; os patches estão documentados para PR. |
| Qual a maior limitação? | Localização/mapa e ausência de manipulação física. |

## Divisão sugerida

- **A:** contexto, arquitetura, resultados.
- **B:** robô, sensores, Nav2.
- **C:** planejamento e árvore de comportamentos.
- **D:** replanejamento dinâmico e demonstração ao vivo.

Todos devem saber responder o básico sobre as partes dos outros.
