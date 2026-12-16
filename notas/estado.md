# Estado do projeto

Atualize ao concluir cada tarefa: o que mudou e o que falta. Curto.

## 2026-12-16: economia de contexto
- Criado `CLAUDE.md` com regras de economia de contexto e mapa do repositório.
- Pastas `logs/` (ignorada), `resultados/` e `notas/`.
- `bateria.py` agora grava, a cada rodada, `resultados/bateria_<data>.csv` (métricas por rodada) e `resultados/bateria_<data>_resumo.md` (status + média ± desvio por caso). `estatistica_bateria.py` ganhou `--saida <prefixo>` para o mesmo em pastas antigas.

## 2026-12-16: code-review-graph
- Instalado o code-review-graph 2.4.0.1 (uv tool, fora do Python do ROS 2). `.mcp.json` portátil (uvx, versão fixa, sem caminho absoluto); exclusões em `.code-review-graphignore`; grafo em `.code-review-graph/` (ignorado).
- Hook SessionStart em `.claude/settings.json`: instala o code-review-graph com uv se faltar e faz o build do grafo (log em `logs/crg_build.log`; uma linha só se falhar).
- Regras de uso no CLAUDE.md. Teste pronto em `notas/teste_code_review_graph.md`.

## Falta
- Rodar o teste do grafo numa sessão nova.
