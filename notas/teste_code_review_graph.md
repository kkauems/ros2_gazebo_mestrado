# Teste do code-review-graph (para uma sessão nova)

Pré-requisito: a sessão nova lista as ferramentas MCP `code-review-graph`. Se `.code-review-graph/` não existir, gere o grafo antes (ver CLAUDE.md).

Pergunta para colar na sessão nova:

> Usando só o grafo, quais arquivos seriam afetados se eu mudar o tópico de odometria usado pelo robot_localization?

Critério: a resposta deve vir das ferramentas do grafo (busca de símbolos e impacto), sem ler arquivos inteiros.

Referência (busca `odom0` no grafo, 16/12/2026): o tópico entra no robot_localization pelo parâmetro `odom0` de `agrobot_webots/config/ekf.yaml` (linha 69), `ekf_gps.yaml` (59) e `ekf_map.yaml` (61). A resposta deve citar ao menos esses três, mais os launch files que carregam esses YAML ou remapeiam o tópico, se o grafo os ligar.
