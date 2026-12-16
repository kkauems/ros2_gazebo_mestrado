# CLAUDE.md

## Economia de contexto (obrigatório)

- Saídas de comando nunca vão inteiras para o contexto. Redirecione para logs/ e leia só o necessário:
  `colcon build ... > logs/build.log 2>&1; tail -n 30 logs/build.log`
  `grep -iE "error|warn|fail" logs/<arquivo>.log | head -n 40`
- ROS2: use `ros2 topic echo --once` ou `--field`; nunca deixe echo/stream rodando no terminal da conversa.
- Simulações e baterias: rode por script em segundo plano que grava métricas em resultados/<nome>.csv e um resumo curto em resultados/<nome>_resumo.md. Leia só o resumo. Não fique em loop de espera (sleep/poll) dentro da conversa: inicie, encerre o turno e retome quando terminar.
- Arquivos grandes ou gerados (mundos .sdf/.world/.wbt, URDF expandido, mapas .pgm, .db do RTAB-Map, nuvens de pontos, bags, CSVs longos): nunca leia inteiros. Use grep/head ou leia trechos por linha. Se o arquivo é gerado por script, edite o script, não o arquivo gerado.
- Imagens e capturas de tela: só quando indispensável, reduzidas (no máximo 640 px de largura), e uma de cada vez.
- Não releia arquivos que já estão no contexto. Em arquivos longos, leia só o trecho relevante.
- Depuração: hipótese → um teste → registro em notas/debug_<tema>.md. Depois de 3 tentativas sem resolver, pare, resuma o que foi descoberto em notas/ e sugira abrir uma conversa nova a partir desse resumo.
- Subagentes: use para explorar código ou analisar logs longos; eles devolvem só a conclusão.
- Modelo: Sonnet para interface web, site 3D, documentação, ajustes de parâmetros e execução de baterias. Opus para diagnóstico de localização/navegação (VSLAM, EKF, Nav2) e decisões de arquitetura.
- Ao concluir uma tarefa: atualize notas/estado.md (o que mudou, o que falta) e sugira conversa nova.
- Antes de explorar código, use as ferramentas do code-review-graph (busca de símbolos, dependências, impacto de mudança) em vez de ler arquivos inteiros ou rodar grep amplo. Leia só os trechos que o grafo apontar.
- Após mudanças grandes na estrutura, atualize o grafo (code-review-graph build/update).
- O grafo (`.code-review-graph/`) não vai para o git. Numa sessão nova (contêiner na nuvem ou outra máquina), se a pasta não existir, gere antes de usar: `uvx code-review-graph==2.4.0.1 build > logs/crg.log 2>&1; tail -n 3 logs/crg.log` (leva segundos). O `.mcp.json` sobe o servidor com `uvx`, então precisa do `uv` instalado. Pastas e arquivos fora do grafo ficam em `.code-review-graphignore`.

## Mapa do repositório

- `agrobot_webots/` (ament_python): simulador oficial (Webots). Pacote principal.
  - `launch/`: `simulation.launch.py` (entrada: `ekf:=`, `vslam:=`, `waypoints:=`, `noise_seed:=`), `navigation.launch.py`, `goal_navigation.launch.py`.
  - `agrobot_webots/`: nós ROS 2 (driver, missão por waypoints, navegação por objetivo, gravador de dados, GNSS, ruído de sensores, rumo das fileiras, deslizamento, fusão de LiDARs, operador web, teleop).
  - `config/`: EKF (`ekf*.yaml`), Nav2, RTAB-Map (`rtabmap*.yaml`), slam_toolbox (só comparação), collision monitor, calibração das rodas.
  - `worlds/`: `plantation_field.wbt`, `olive_grove.wbt` (usados); `obstacle_arena.wbt` (legado). Gerados por `scripts/generate_*.py`: não leia nem edite à mão.
  - `protos/`: robô (`agrobot.proto`), câmeras (`VslamCamera`, `DataCamera`), plantas (`CropPlant`, `OliveTree`).
  - `scripts/`: `bateria.py` (baterias de rodadas; grava resumo em `resultados/`), `estatistica_bateria.py`, `summarize_missions.py`, `compare_methods.py`, `avaliar_aquisicao.py`, `mapa_gnss.py`, geradores de mundo.
  - `web/`: interface do operador. `rviz/`: configs do RViz. `test/`: testes pytest.
- `agrobot_control/` (ament_python): `obstacle_avoidance.py`, `stability_monitor.py` (não usado pelos launch do Webots).
- `agrobot_description/` (ament_cmake): URDF e malhas do Gazebo; `launch/spawn_agrobot.launch.py`.
- `agrobot_gazebo/` (ament_cmake): legado, não alterar. Mundos `.sdf`; `launch/simulation.launch.py`, `stability_simulation.launch.py`.
- `site/`: site estático 3D (GitHub Pages, `.github/workflows/pages.yml`); `gerar_dados.py` gera os `.js` de dados e `gerar_codigo.py` gera `codigo.html` a partir de `codigo_modelo.html` (edite o modelo/script, não o gerado).
- `claude/`: `manual.md` (manual do projeto, atualizar quando o uso muda), `instructions.md`, `estudo_vslam.md`.
- `utils/commands.md`: comandos úteis.
- `.claude/agents/prompt-refiner.md`: subagente que refina pedidos vagos.
- `dados/` (ignorado): missões, fotos e bancos `.db` do RTAB-Map gravados pela simulação; baterias em `dados/bateria/<data>/`.
- `logs/` (ignorado): saídas de build, launch e baterias. `resultados/`: CSVs de métricas e resumos curtos. `notas/`: `estado.md` e notas de depuração.
