# Desafio de navegação autônoma — Culling Games

Solução da atividade ponderada de navegação autônoma: algoritmos de grafos
aplicados a um labirinto, usando o simulador **Culling Games** (ROS 2 + pygame).

| Parte | O que a solução faz | Comando |
|---|---|---|
| **1 — navegação com mapa** | lê o mapa completo (`/get_map`), calcula a rota ótima com **A\*** (comparando com BFS e Dijkstra) e conduz o robô até o alvo | `ros2 run cg_navegacao parte1` |
| **2 — mapeamento** | sem acessar o mapa, explora o labirinto só com os **sensores**, constrói o mapa e **comprova** que ele é suficiente para reproduzir a rota da Parte 1 | `ros2 run cg_navegacao parte2` |

A solução está no pacote [`src/cg_navegacao`](src/cg_navegacao). Os pacotes do
simulador (`cg`, `cg_interfaces`, `cg_teleop`) não foram modificados.

**Sumário:** [1. Ambiente](#1-ambiente-container-ubuntu-2404--ros-2-jazzy--pygame-no-wsl-2) ·
[2. Como executar](#2-como-executar) · [3. Parte 1](#3-parte-1--navegação-com-mapa) ·
[4. Parte 2](#4-parte-2--mapeamento-do-labirinto) ·
[5. Resultados em todos os mapas](#5-resultados-em-todos-os-mapas) ·
[6. Estrutura do código](#6-estrutura-do-código) ·
[7. Referência do simulador](#7-referência-do-simulador)

---

## 1. Ambiente: container Ubuntu 24.04 + ROS 2 Jazzy + pygame no WSL 2

Tudo roda em um container Docker criado a partir de `ubuntu:24.04`, com o
ROS 2 Jazzy instalado pelo repositório oficial (`ros-jazzy-ros-base`), `colcon`
e o pygame do Ubuntu ([`docker/Dockerfile`](docker/Dockerfile)). No Windows, o
Docker roda dentro do WSL 2 e a janela do pygame aparece na área de trabalho
graças ao **WSLg** ([`docker-compose.yml`](docker-compose.yml) monta `/mnt/wslg`
e o socket X11 no container).

**Pré-requisitos:** Windows 10/11 com WSL 2 (WSLg ativo) e uma distribuição
Linux com Docker Engine e Docker Compose.

```bash
# Terminal do WSL, na pasta do repositório
cd /mnt/c/caminho/para/PonderadaRafael
docker compose up -d --build     # 1ª vez: ~12 min (baixa o Ubuntu e instala o ROS 2)
docker compose exec ros bash     # abre um terminal dentro do container
```

Dentro do container (a pasta `/ws` é o próprio repositório):

```bash
colcon build                     # compila cg, cg_interfaces, cg_teleop e cg_navegacao
source install/setup.bash        # (só neste primeiro terminal)
```

Cada terminal novo é aberto com `docker compose exec ros bash` e já carrega o
ROS 2 e o workspace automaticamente. Para desligar: `docker compose down`. Se o
WSL desligar a distro por inatividade, o container volta sozinho quando o Docker
iniciar de novo (`restart: unless-stopped`); se não voltar, rode
`docker compose up -d`.

> `build/`, `install/` e `log/` ficam em volumes Docker, fora da pasta do
> Windows. Prefira `colcon build` sem `--symlink-install`: com links, o simulador
> relê as imagens pelo disco do Windows a cada `/reset`, que passa de ~0,5 s para
> ~1,6 s (medido).

## 2. Como executar

```bash
# Terminal 1: simulador (mapa fixo para comparar as duas partes)
ros2 run cg maze --map 1.csv

# Terminal 2: Parte 1 e, em seguida, Parte 2 no mesmo labirinto
ros2 run cg_navegacao parte1
ros2 run cg_navegacao parte2
```

Cada parte reinicia o labirinto sozinha (serviço `/reset`) e salva os
resultados em `resultados/<mapa>/`:

| Arquivo | Conteúdo |
|---|---|
| `parte1_rota.json` / `.png` | rota ótima, comparação BFS × Dijkstra × A\*, execução |
| `parte2_mapa_criado.csv` | mapa construído pelo robô, no mesmo formato CSV do simulador |
| `parte2_mapa_criado.png` | mapa criado, células visitadas e rota |
| `parte2_resultado.json` | exploração, certificado, validação e reprodução da rota |

Opções úteis (`--help` lista todas):

| Comando | Opção | Efeito |
|---|---|---|
| `parte1` | `--algoritmo {astar,bfs,dijkstra}` | algoritmo da rota executada (padrão `astar`) |
| `parte1` | `--atraso 0.1` | pausa entre movimentos, em segundos |
| `parte2` | `--parar-quando-suficiente` | encerra a exploração assim que o mapa já garante a rota ótima |
| `parte2` | `--atraso-exploracao 0` / `--atraso-rota 0.1` | velocidade da exploração e da reprodução |
| `parte2` | `--sem-validacao` | não consulta `/get_map` nem para validar o resultado |
| `parte2` | `--sem-janela` | não abre a janela com o mapa sendo construído |
| ambos | `--saida resultados` / `--sem-reset` | pasta dos resultados / não reiniciar o labirinto |

Testes e avaliação (não precisam do simulador):

```bash
python3 -m pytest src/cg_navegacao/test   # 75 testes: buscas, exploração, 11 mapas + 30 labirintos aleatórios
ros2 run cg_navegacao avaliacao           # tabela Parte 1 × Parte 2 em todos os mapas
```

## 3. Parte 1 — navegação com mapa

### Modelagem como grafo

O labirinto é uma matriz. Cada célula livre é um **vértice** e há uma **aresta de
custo 1** entre células vizinhas na horizontal ou na vertical, que são os
movimentos do robô (`up`, `down`, `left`, `right`). Encontrar a rota ótima é
encontrar o **caminho mínimo** entre o vértice do robô e o do alvo
([`grade.py`](src/cg_navegacao/cg_navegacao/grade.py)).

### Algoritmos ([`planejamento.py`](src/cg_navegacao/cg_navegacao/planejamento.py))

- **BFS (busca em largura):** fila FIFO; visita os vértices em camadas de
  distância. Com arestas de custo unitário, a primeira vez que alcança o alvo é
  pelo menor caminho.
- **Dijkstra:** fila de prioridade pelo custo acumulado `g(n)`; generaliza a BFS
  para custos não negativos.
- **A\*** *(usado na rota)*: fila de prioridade por `f(n) = g(n) + h(n)`, com
  `h` = distância de Manhattan até o alvo. Essa heurística nunca superestima o
  custo real (**admissível**) e respeita `h(a) ≤ 1 + h(b)` entre vizinhos
  (**consistente**). Por isso o A\* devolve o caminho ótimo e expande menos
  vértices que a BFS.

As buscas usam ordem fixa de vizinhos e desempate determinístico. Assim, o mesmo
mapa sempre gera a mesma rota, o que permite comparar as Partes 1 e 2 passo a
passo.

### Execução

1. `/reset` e espera até o simulador aplicar o reset (detectado pela mudança no `/get_map`);
2. `/get_map` → matriz → localiza robô (`r`) e alvo (`t`);
3. roda BFS, Dijkstra e A\*, confere que os três custos coincidem e escolhe a rota do A\*;
4. envia cada movimento por `/move_command` e confere a posição devolvida;
5. o alvo foi alcançado quando a posição final do robô é a do alvo.

### Resultado no mapa `1.csv`

| algoritmo | custo | nós expandidos |
|---|---|---|
| BFS | 102 | 129 |
| Dijkstra | 102 | 129 |
| **A\*** | **102** | **121** |

![Parte 1: rota ótima no mapa 1](resultados/1/parte1_rota.png)

## 4. Parte 2 — mapeamento do labirinto

### O que o robô usa (e o que não usa)

- **Sensores:** tópico `/culling_games/robot_sensors`, com o conteúdo das 8
  células ao redor do robô.
- **Movimento:** `/move_command`. A posição devolvida serve apenas para conferir
  a odometria. O campo `target_pos` **não** é usado.
- **Não usa** `/get_map` durante a exploração. O mapa é guardado em coordenadas
  relativas ao ponto de partida `(0, 0)`.

### Exploração por fronteiras ([`exploracao.py`](src/cg_navegacao/cg_navegacao/exploracao.py))

A cada passo o robô:

1. lê os 8 sensores e anota as células no **mapa parcial**;
2. faz uma **BFS no mapa parcial** até a **fronteira** mais próxima, isto é, uma
   célula livre conhecida que ainda tem algum vizinho desconhecido;
3. dá um passo nessa direção e repete, replanejando a cada passo.

A exploração termina quando não sobra fronteira alcançável. Nesse ponto, toda
célula livre alcançável e as paredes ao redor dela estão mapeadas. O alvo é
anotado quando aparece nos sensores, mas o robô **não entra nele** durante a
exploração, porque entrar no alvo encerra o jogo no simulador.

Cuidados com o ROS: o tópico é publicado a 100 Hz com QoS *best effort*.
Depois de cada passo, o nó descarta as mensagens que chegarem nos primeiros
30 ms (podem ser anteriores ao movimento) e confere a leitura com o mapa já
conhecido, já que paredes não mudam. Se o estado do simulador não for o
esperado, a exploração é reiniciada.

### Comprovação de que o mapa criado é suficiente

Depois do mapeamento, o nó apresenta quatro evidências independentes:

1. **Certificado (prova a partir do próprio mapa).** Com o alvo já avistado,
   comparamos duas distâncias do início até o alvo:
   - `d_conhecido`: menor rota usando só células sabidamente livres. É uma rota
     real, então `d_real ≤ d_conhecido`.
   - `d_otimista`: menor rota supondo que toda célula desconhecida é livre.
     Qualquer rota real usa apenas células livres ou desconhecidas, então
     `d_otimista ≤ d_real`.

   Se `d_conhecido = d_otimista`, então `d_real = d_conhecido`: o mapa criado
   contém uma rota ótima, sem precisar do mapa real. O nó registra em que passo
   isso passou a valer. Com `--parar-quando-suficiente`, a exploração para nesse
   momento.
2. **Mesma rota da Parte 1.** O A\* (o mesmo código da Parte 1) roda sobre o mapa
   criado. As células alcançáveis sem atravessar o alvo, e os vizinhos delas,
   são idênticas nos dois mapas. Como o A\* só expande essas células e é
   determinístico, ele faz exatamente as mesmas operações e devolve **a mesma
   rota**, não apenas uma rota do mesmo tamanho.
3. **Validação com o mapa real.** Só depois de terminado o mapeamento, o
   `/get_map` é consultado para comparar célula a célula e para recalcular a
   rota da Parte 1. Se `resultados/<mapa>/parte1_rota.json` existir, a rota
   salva pela Parte 1 também é comparada.
4. **Reprodução no simulador.** O robô volta ao ponto de partida guiado pelo
   mapa criado e executa a rota até o alvo, o que dispara a tela de vitória. Como
   o alvo nunca é tocado na exploração, o labirinto fica no mesmo estado do
   início da Parte 1, o que equivale a um reset. Essa abordagem evita depender
   do `/reset`, que o simulador aplica de forma assíncrona.

Saída da Parte 2 no mapa `1.csv`:

```
==================================================================
COMPROVAÇÃO - o mapa criado é suficiente para a rota da Parte 1
==================================================================
Exploração: 635 passos; mapa ficou suficiente no passo 126
Rota no mapa criado (A*): 102 movimentos
Certificado: d_conhecido = 102, d_otimista = 102 -> rota ÓTIMA garantida pelo próprio mapa
Validação com o mapa real (/get_map, só após o mapeamento): 0 divergências em 841 células; 0 células livres alcançáveis sem mapear
Rota da Parte 1 (A* no mapa real): 102 movimentos | mesma rota: SIM
Comparação com resultados/1/parte1_rota.json: mesma rota: SIM
Reprodução no simulador: ALVO ALCANÇADO em 102 movimentos
==================================================================
```

![Parte 2: mapa criado pelo robô no mapa 1](resultados/1/parte2_mapa_criado.png)

*Legenda: cinza-escuro = parede; azul-claro = células visitadas; branco = livre,
vista pelos sensores sem precisar visitar; verde = rota; azul = partida;
vermelho = alvo.*

Durante a execução, uma segunda janela mostra o mapa sendo construído ao vivo,
com as fronteiras em laranja. Use `--sem-janela` para desativá-la.

## 5. Resultados em todos os mapas

Resultados de `ros2 run cg_navegacao avaliacao`. A execução real no simulador
dá os mesmos números, e os arquivos de cada mapa estão em
[`resultados/`](resultados).

| mapa | rota ótima (Parte 1) | nós expandidos BFS / Dijkstra / A\* | passos de exploração | mapa suficiente no passo | rota no mapa criado | mesma rota |
|---|---|---|---|---|---|---|
| 1 | 102 | 129 / 129 / 121 | 635 | 126 | 102 | sim |
| 2 | 102 | 128 / 128 / 125 | 705 | 126 | 102 | sim |
| 3 | 192 | 319 / 319 / 304 | 677 | 459 | 192 | sim |
| 4 | 114 | 134 / 134 / 133 | 697 | 138 | 114 | sim |
| 5 | 204 | 379 / 379 / 369 | 619 | 521 | 204 | sim |
| 6 | 110 | 141 / 141 / 137 | 607 | 208 | 110 | sim |
| 7 | 96 | 122 / 122 / 102 | 707 | 130 | 96 | sim |
| 8 | 164 | 283 / 283 / 243 | 653 | 386 | 164 | sim |
| 9 | 190 | 345 / 345 / 306 | 709 | 506 | 190 | sim |
| 10 | 48 | 50 / 50 / 49 | 643 | 46 | 48 | sim |
| test | 25 | 339 / 339 / 26 | 390 | 179 | 25 | sim |

O que a tabela mostra:

- **A\* × BFS:** os três algoritmos sempre encontram o mesmo custo, mas o A\*
  expande menos nós. A diferença é maior no mapa aberto (`test`): 26 nós contra
  339, porque a heurística aponta direto para o alvo.
- **Mapa suficiente:** com `--parar-quando-suficiente`, a exploração termina no
  passo indicado na coluna e ainda assim encontra a rota ótima. No mapa 1, por
  exemplo, são 126 passos em vez de 635.

## 6. Estrutura do código

```
docker/Dockerfile, docker/ros_entrypoint.sh, docker-compose.yml   # ambiente (Ubuntu 24.04 + ROS 2 Jazzy + pygame)
src/cg_navegacao/cg_navegacao/
├── grade.py              # labirinto como grafo: vizinhança, direções, conversões
├── planejamento.py       # BFS, Dijkstra e A* (com estatísticas)
├── exploracao.py         # Parte 2: mapa parcial, exploração por fronteiras, certificado
├── ros_interface.py      # cliente ROS 2: /move_command, /get_map, /reset e sensores
├── parte1_navegacao.py   # nó da Parte 1
├── parte2_mapeamento.py  # nó da Parte 2
├── visualizacao.py       # PNGs e janela ao vivo (pygame)
├── simulacao.py          # réplica das regras do simulador, sem ROS (testes/avaliação)
└── avaliacao_offline.py  # tabela Parte 1 × Parte 2 em todos os mapas
src/cg_navegacao/test/    # testes automatizados (pytest)
resultados/<mapa>/        # saídas das execuções no simulador
```

A lógica de grafos (`grade`, `planejamento`, `exploracao`) não depende do ROS.
Por isso o mesmo código é usado pelos nós, pelos testes e pela avaliação offline.

## 7. Referência do simulador

Resumo do tutorial original do Culling Games (comandos dentro do container).

**Labirinto:** `ros2 run cg maze` escolhe um mapa aleatório de `src/cg/maps`;
`ros2 run cg maze --map test.csv` carrega um mapa específico; e
`ros2 run cg maze --generate` gera um labirinto novo. No labirinto gerado, o
alvo fica no centro e às vezes não é alcançável; nesse caso, a Parte 1 avisa
que não existe caminho.

**Cores:** azul = robô · vermelho = alvo · branco = livre · preto = parede.

**Teleoperação:** `ros2 run cg_teleop teleop_keyboard`. Teclas `w/a/s/d` (ou
`h/j/k/l` e as setas) movem o robô; `r` reinicia o labirinto atual; `n` carrega
um labirinto aleatório.

**Serviços e tópicos:**

| Interface | Tipo | Uso |
|---|---|---|
| `/move_command` | `cg_interfaces/srv/MoveCmd` | `ros2 service call /move_command cg_interfaces/srv/MoveCmd "{direction: 'up'}"` → `success`, `robot_pos`, `target_pos` |
| `/get_map` | `cg_interfaces/srv/GetMap` | grade achatada (`occupancy_grid_flattened`) + dimensões |
| `/reset` | `cg_interfaces/srv/Reset` | `"{is_random: false}"` reinicia o mapa atual; `"{is_random: true}"` sorteia outro |
| `/culling_games/robot_sensors` | `cg_interfaces/msg/RobotSensors` | 8 vizinhos do robô (`up`, `down`, `left`, `right`, `up_left`, ...) a 100 Hz |
