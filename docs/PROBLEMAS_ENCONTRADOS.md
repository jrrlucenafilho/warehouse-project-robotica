# Principais problemas encontrados no repositório do desafio

Os itens abaixo foram identificados durante a análise da versão anterior do
pacote `warehouse_task_challenge` (v0.2.0, commit `866d0e0`). A versão atual do
professor é a **v0.4.9** (commit `d9b3a7b`), que reescreveu o avaliador, o
`marker_spawner` e o launch; parte destes problemas pode já ter sido corrigida
no upstream. **Nenhuma correção foi aplicada dentro de
`src/warehouse_task_challenge`**, porque a avaliação precisa rodar o código do
professor. Os relatórios completos, com reprodução e sugestão de patch, ficam
em `prs/` (ignorado pelo Git).

## Bugs que afetam diretamente a pontuação

| # | Severidade | Problema | Arquivo |
|---|---|---|---|
| 01 | Crítico | comando JSON malformado derruba o avaliador (DoS) | `evaluator.py` |
| 03 | Crítico | flag `arrived` pegajosa permite concluir tarefa longe da estação | `evaluator.py` |
| 04 | Alto | pontuação final continua caindo depois de `finish` | `evaluator.py` |
| 05 | Alto | pontos de planejamento podem ser obtidos depois da execução, inclusive com plano vazio | `evaluator.py` |
| 09 | Médio | configuração de evento dinâmico/pontuação do `mission.json` é ignorada | `evaluator.py`, `config/mission.json` |

## Bugs de confiabilidade e integração

| # | Severidade | Problema | Arquivo |
|---|---|---|---|
| 02 | Médio | evento malformado derruba o `marker_spawner` | `marker_spawner.py` |
| 06 | Alto | `marker_spawner` usa `/delete_model` em vez de `/delete_entity` | `marker_spawner.py` |
| 07 | Alto | gerenciador de obstáculos pode perder `STARTED` e nunca mover os obstáculos | `arena.launch.py`, `dynamic_obstacle_manager.py` |
| 08 | Alto | exemplos `ros2 topic pub` do README quebram por causa das aspas do shell | `README.md` |
| 10 | Médio | campos de geometria de `dynamic_obstacles.json` são ignorados | `dynamic_obstacle_manager.py` |
| 11 | Médio | marcadores iniciais do Gazebo são criados uma única vez, sem retry | `marker_spawner.py` |
| 12 | Médio | corrida em chamadas de serviço pode derrubar manager/spawner quando o Gazebo sai | `dynamic_obstacle_manager.py`, `marker_spawner.py` |
| 13 | Baixo | README diz que o RViz abre por padrão; o launch diz que não | `README.md`, `arena.launch.py` |

## Impacto prático para a equipe

- O bug 01 permite que qualquer comando malformado encerre o avaliador. Nossa
  solução sempre envia JSON válido e nunca depende de respostas ambíguas.
- O bug 03 não é explorado pela solução: só concluímos uma tarefa após receber
  `ARRIVED` para a estação correta.
- O bug 04 significa que a pontuação pode continuar caindo após o término; por
  isso o planejador registra o `get_score` assim que a árvore termina.
- O bug 05 não é explorado: o plano é submetido antes da execução e o
  replanejamento é feito no evento dinâmico.
- Os bugs 06/07/11/12 afetam a sinalização e os obstáculos, não o avaliador.
  A solução usa o LiDAR para detectar os obstáculos e não depende de
  `/challenge04/dynamic_obstacles/state`.

## Como transformar em PR (pontuação extra)

1. Faça um fork do repositório original.
2. Crie um branch por bug (`fix/01-json-dos`, `fix/03-arrived-sticky`, ...).
3. Inclua um teste de regressão (pode ser um teste Python chamando os métodos
   do avaliador diretamente).
4. Abra o PR com: descrição, passos de reprodução, impacto na pontuação e
   evidência do teste.
5. Não misture correções de pontuação com correções de infraestrutura no mesmo
   PR.

> Observação: como os relatórios em `prs/` estão fora do Git, eles não aparecem
> na entrega pública. O resumo acima é a versão que fica no repositório.
