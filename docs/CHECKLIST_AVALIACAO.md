# Checklist de avaliação

Baseado no PDF `Instrucoes_Projeto_ROB_2026-2.pdf` e no README do desafio.

## A. README — 10%

| Exigência | Onde está |
|---|---|
| Instruções de compilação e execução | `README.md`, seções 2 e 3; `scripts/build.sh`, `scripts/run.sh` |
| Dependências | `README.md`, seção 2; `package.xml` |
| Papel de cada prática na tarefa final | `README.md`, seção 4.5 |
| Vídeo de execução de sucesso e pontuação | `README.md`, seção 8 (preencher com link real) |
| Principais problemas encontrados | `README.md`, seção 9; `docs/PROBLEMAS_ENCONTRADOS.md` |
| O que pode ser melhorado e como | `README.md`, seção 10 |
| O que cada integrante fez | `README.md`, seção 11 (preencher nomes) |

## B. Apresentação — 40%

Roteiro de 15 minutos em `docs/ROTEIRO_APRESENTACAO.md`, com divisão sugerida
entre os integrantes e demonstração ao vivo.

## C. Pontuação na tarefa — 50% (30 pontos)

| Critério | Pontos | Implementação | Evidência |
|---|---:|---|---|
| Planejamento e dependências | 8 | vizinho mais próximo com precedências; plano cobre todas as pendentes | `planner.py::nearest_order`; `SubmitInitialPlan` |
| Eficiência de sequência | 5 | heurística do vizinho mais próximo; Held-Karp disponível em `planning_strategy:=optimal` | `planner.py`; testes `test_nearest_order_starts_at_closest_ready_task` |
| Execução das operações | 8 | 7/7 tarefas; PICK antes de DELIVER; chegada validada | `ExecuteTasks`, `NavigateToStation`, `CompleteTask` |
| Replanejamento dinâmico | 6 | missão fresca, novo plano, `replan_ack`, sem navegar para `PACK_A` | `SubmitDynamicPlan`; checagem `blocked_stations` |
| Eficiência temporal | 3 | rota curta, 1,5 m/s, plano submetido cedo | `nav2_params.yaml`; `WaitForSystem`/`SubmitInitialPlan` |

### Como demonstrar cada critério ao vivo

1. **Planejamento:** `ros2 topic echo /challenge04/events` mostra
   `PLAN_ACCEPTED` com `coverage=1.0` e `dependency_ratio=1.0`.
2. **Eficiência:** o log do planejador mostra `Plano inicial (nearest)` e o
   `route_efficiency_ratio` do evento. Com `planning_strategy:=optimal` o
   planejador mostra `Plano inicial (optimal)` e o ratio é 1,0.
3. **Execução:** `TASK_COMPLETED` para T1..T7; `get_score` mostra
   `operation_execution=8.0`.
4. **Dinâmico:** mostrar `DYNAMIC_CHANGE`, o log do novo plano,
   `PLAN_ACCEPTED` (DYNAMIC) e `REPLAN_ACKNOWLEDGED`; conferir
   `blocked_navigation_attempt=false` no `get_score`.
5. **Tempo:** `get_score` mostra `time_efficiency`; comparar `elapsed_sec` com
   `max_time_sec`.

## D. Pontuação extra — bugs via PR

Os bugs encontrados estão resumidos em `docs/PROBLEMAS_ENCONTRADOS.md`. Os
relatórios completos ficam em `prs/`, que é ignorado pelo Git para não misturar
o material de avaliação com a entrega. Para ganhar o extra, abra PRs separados
no repositório original, um por correção, com reprodução e teste.

## E. Requisitos do PDF

| Requisito | Status |
|---|---|
| Transporte de pacotes no galpão | ✅ T1–T7 |
| Nav2 configurado para navegação autônoma | ✅ `config/nav2_params.yaml` |
| Árvore de comportamentos para planejamento de tarefa | ✅ `task_planner.py` + `py_trees` |
| Executar com incertezas (ruído/ movimento) | ✅ AMCL + odometria por encoder + ruído no LiDAR |
| Funcionalidades adicionais | ✅ robô diferencial próprio, LiDAR 2D, IMU e câmera (visual/opcional) |
| Não alterar o repositório original | ✅ baseline do upstream v0.4.9 (`d9b3a7b`) em `docs/checksums_original.sha256`; `./scripts/verify_challenge_unmodified.sh --upstream` compara ao vivo |
