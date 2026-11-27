# Projeto Culling Games (cg)

## Navegação autônoma

As duas partes estão no pacote [`cg_navigation`](src/cg_navigation):

1. **Parte 1:** obtém o mapa por `/get_map`, encontra a menor rota com BFS e
   executa os movimentos por `/move_command`.
2. **Parte 2:** constrói um mapa local usando somente os oito sensores e os
   movimentos confirmados. Usa DFS com retorno, volta ao início, calcula uma
   rota com BFS no mapa construído e a executa até o alvo.
3. **Comprovação:** no modo `both`, compara as duas rotas depois do mapeamento.
   Salva o mapa descoberto, as rotas, os custos e a comparação em CSV/JSON.

**Validação dos algoritmos:** os 11 mapas do repositório reproduziram exatamente
a mesma rota nas duas partes. As evidências em `artifacts/validation` usam a
classe `Robot` original com um adaptador sem interface gráfica.

**Integração ROS 2 validada:** as duas partes também foram executadas no Docker,
com serviços e sensores ROS reais e a janela Pygame no navegador, nos mapas
`1.csv` e `test.csv`. As três verificações passaram em ambos. Evidências:
[`artifacts/ros_validation/summary.json`](artifacts/ros_validation/summary.json).

### Executar pelo Docker no Windows

O Dockerfile usa **Ubuntu 24.04 e ROS 2 Jazzy**, a partir da imagem oficial do
ROS. O simulador roda com uma tela virtual dentro do contêiner e sua janela é
exibida no navegador via noVNC. Não é necessário instalar Ubuntu ou ROS
manualmente no Windows.

1. Abra o **Docker Desktop**, aguarde o mecanismo iniciar e use contêineres Linux.
2. Abra um PowerShell na raiz do projeto e execute:

   ```powershell
   cd C:\Users\Enzo\Documents\GitHub\culling_games
   docker compose up -d --build --wait
   ```

   A primeira execução baixa as dependências, compila os pacotes e roda os testes.
   O comando aguarda a interface web e os serviços ROS ficarem disponíveis.

3. Abra [a janela do labirinto no navegador](http://localhost:6080/vnc.html?autoconnect=1&resize=scale).
   Se aparecer a tela do noVNC, clique em **Connect**.
4. No mesmo PowerShell, inicie a navegação:

   ```powershell
   docker compose exec simulator with-ros ros2 run cg_navigation navigate --ros-args -p mode:=both -p step_delay:=0.05
   ```

   `with-ros` carrega o ambiente ROS e os pacotes compilados antes de executar
   o comando. A navegação executa as duas partes e salva a comprovação.

5. Confira o resultado:

   ```powershell
   Get-Content .\artifacts\ros\report.json
   ```

   As três verificações devem ser `true`: `same_route`, `same_minimum_steps` e
   `reference_route_fully_known`. Os arquivos ficam também na sua pasta Windows,
   pois `artifacts/ros` está compartilhada com o contêiner.

6. Para encerrar:

   ```powershell
   docker compose down
   ```

   Os resultados salvos permanecem no computador. Nas próximas execuções,
   `docker compose up -d --wait` inicia a imagem existente. Depois de mudar o
   código, use novamente `docker compose up -d --build --wait`.

Comandos úteis:

```powershell
# Conferir o contêiner e acompanhar os logs.
docker compose ps
docker compose logs --tail 50 simulator

# Executar novamente apenas uma parte (o navegador reinicia o tabuleiro).
docker compose exec simulator with-ros ros2 run cg_navigation navigate --ros-args -p mode:=part1
docker compose exec simulator with-ros ros2 run cg_navigation navigate --ros-args -p mode:=part2

# Rodar os testes dentro do ambiente Linux/ROS.
docker compose exec simulator with-ros python3 -m unittest discover -s tests -v
```

Para usar outro mapa, antes de iniciar ou recriar o contêiner:

```powershell
$env:CG_MAP = 'test.csv'
docker compose up -d --wait
```

Para voltar ao mapa padrão, remova essa variável com `Remove-Item Env:CG_MAP`
e execute `docker compose up -d --wait` novamente.

Se aparecer um erro de conexão com o Docker Engine, abra o Docker Desktop e
aguarde ele terminar de iniciar. Se a porta 6080 já estiver ocupada, altere
somente o primeiro número da publicação em `compose.yaml`, por exemplo
`127.0.0.1:6081:6080`, e abra o navegador na porta 6081.

Apenas a porta web é publicada, em `127.0.0.1`. O VNC fica interno ao contêiner.
Simulador e navegador ROS executam no mesmo contêiner, com descoberta local.

### Executar as duas partes em ROS 2

Use um ambiente Linux com ROS 2 configurado e interface gráfica disponível.
O pacote usa Python 3 e as interfaces ROS 2 já existentes no projeto.
Depois de carregar o ambiente do ROS da sua instalação:

```bash
# Na raiz deste repositório, instale as dependências declaradas.
# Pressupõe rosdep instalado e inicializado no ambiente ROS.
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash

# Terminal 1: mantenha o simulador aberto.
ros2 run cg maze --map 1.csv
```

Em outro terminal, na mesma raiz e com o ambiente ROS carregado:

```bash
source install/setup.bash
ros2 run cg_navigation navigate --ros-args -p mode:=both
```

O navegador reinicia o tabuleiro, executa a parte 1, reinicia **o mesmo mapa**,
explora pelos sensores, retorna à posição inicial e executa a rota da parte 2.
Não controle o robô pelo teclado ou por outro nó durante a execução.
O alvo é reservado para o fim da exploração, pois entrar nele encerra o jogo.

Os resultados ficam em `artifacts/ros/`:

| Arquivo | Conteúdo |
| --- | --- |
| `part1.json` | Rota ótima no mapa original e número de movimentos |
| `discovered_map.csv` | Mapa construído pelos sensores; `?` significa desconhecido |
| `part2.json` | Rota no mapa construído, custo e estatísticas da exploração |
| `report.json` | Resultados e verificações das duas partes |

Em `report.json`, as verificações `same_route`, `same_minimum_steps` e
`reference_route_fully_known` devem estar todas como `true`.
O custo da rota é `len(path) - 1`; o custo da exploração é contabilizado à parte.

Outros modos e parâmetros:

```bash
ros2 run cg_navigation navigate --ros-args -p mode:=part1
ros2 run cg_navigation navigate --ros-args -p mode:=part2
ros2 run cg_navigation navigate --ros-args -p mode:=both -p step_delay:=0.1 -p output_dir:=artifacts/ros/demo
```

`part2` funciona sem consultar `/get_map`, sem ler CSV e sem usar `target_pos`
da resposta do movimento. Esse modo isolado não faz a comparação com a parte 1;
para obter a comprovação automática, use `both`.
`timeout` controla a espera por serviços e sensores, em segundos (padrão: 10).

### Verificar agora, inclusive no Windows, sem instalar ROS

Na raiz do repositório:

```bash
python -m unittest discover -s tests -v
python tools/validate_navigation.py
```

Não é necessário instalar bibliotecas Python para esses dois comandos.
Os testes comparam BFS com uma implementação independente de Dijkstra em 100
grades aleatórias, verificam os 11 mapas existentes e cobrem sensores, limites,
alvo inacessível, ciclos e ausência de acesso ao mapa completo na parte 2.

As evidências reproduzíveis estão em
[`artifacts/validation/summary.csv`](artifacts/validation/summary.csv) e
[`artifacts/validation/summary.json`](artifacts/validation/summary.json).
Cada subdiretório contém o mapa descoberto e as duas rotas de um mapa de entrada.

### Documentação técnica

- [`docs/SOLUCAO.md`](docs/SOLUCAO.md): arquitetura, decisões, demonstração de
  correção e limites da solução.

---

Este documento fornece um tutorial sobre como construir, executar e interagir
com o projeto Culling Games ROS 2.

## 1. Construindo o Workspace

Antes de executar qualquer parte do projeto, você precisa construir os pacotes.
Navegue até a raiz do workspace e execute:

```bash
colcon build
```

Este comando irá compilar todos os pacotes (`cg`, `cg_interfaces`, `cg_teleop`,
`cg_navigation`).
Lembre-se de "source" o workspace em qualquer novo terminal que você abrir:

```bash
source install/setup.bash
```

## 2. Executando o Jogo

O jogo principal é uma janela Pygame que exibe o labirinto e o movimento do
robô.

Para iniciar o jogo, execute o seguinte comando em um terminal:

```bash
ros2 run cg maze
```

### Opções de Carregamento do Labirinto

Você pode especificar como o labirinto é carregado usando argumentos adicionais:

*   **Carregar um Labirinto Aleatório (Padrão):** Se nenhum argumento for fornecido, o jogo selecionará um labirinto aleatório do diretório `src/cg/maps`.
    ```bash
    ros2 run cg maze
    ```
*   **Carregar um Labirinto Específico:** Para carregar um labirinto pelo nome do arquivo (por exemplo, `test.csv`):
    ```bash
    ros2 run cg maze --map test.csv
    ```
*   **Gerar um Novo Labirinto:** Para gerar um novo labirinto aleatório e usá-lo imediatamente (esta opção tem precedência sobre `--map`):
    ```bash
    ros2 run cg maze --generate
    ```

## 3. Controlando o Robô

Existem duas maneiras de controlar o robô: usando o nó de teleoperação fornecido
ou enviando chamadas de serviço.

### Método A: Usando o Nó de Teleoperação por Teclado

Esta é a maneira mais fácil de jogar.

1.  Em um **terminal separado** (enquanto o comando `ros2 run cg maze` ainda
    estiver em execução), inicie o nó de teleoperação:
    ```bash
    ros2 run cg_teleop teleop_keyboard
    ```
2.  O terminal exibirá as teclas de atalho. Use as seguintes teclas neste
    terminal para mover o robô na janela do jogo:
    *   **Cima:** `w`, `k`, ou a tecla Seta para Cima
    *   **Baixo:** `s`, `j`, ou a tecla Seta para Baixo
    *   **Esquerda:** `a`, `h`, ou a tecla Seta para Esquerda
    *   **Direita:** `d`, `l`, ou a tecla Seta para Direita

### Método B: Enviando Chamadas de Serviço Manuais

Você também pode enviar comandos de movimento individuais usando o serviço
`/move_command`. Isso é útil para scripts ou depuração.

Para mover o robô um passo, use o comando `ros2 service call`. Por exemplo, para
mover para cima:

```bash
ros2 service call /move_command cg_interfaces/srv/MoveCmd "{direction: 'up'}"
```

Substitua `'up'` por `'down'`, `'left'` ou `'right'` para outras direções.

## 4. Sensoriamento do Ambiente

O robô publica continuamente seus arredores imediatos em um tópico. Isso simula
dados de sensores, mostrando o que está nas 8 células adjacentes (incluindo
diagonais).

*   **Tópico:** `/culling_games/robot_sensors`
*   **Tipo de Mensagem:** `cg_interfaces/msg/RobotSensors`

Para ver esses dados em tempo real, abra um novo terminal e execute:

```bash
ros2 topic echo /culling_games/robot_sensors
```

Você verá um fluxo de mensagens mostrando o que está nas células `up`, `down`,
`left`, `right`, `up_left`, etc., em relação ao robô.

## 5. Reiniciando o Jogo

O serviço `/reset` permite reiniciar o tabuleiro do jogo. Ele suporta dois
modos.

### Reiniciando o Labirinto Atual

Se você quiser tentar o *mesmo* labirinto novamente desde o início.

*   **Com Teleoperação:** Pressione a tecla `r` no terminal `cg_teleop`.
*   **Comando Manual:**
    ```bash
    ros2 service call /reset cg_interfaces/srv/Reset "{is_random: false}"
    ```

### Carregando um Novo Labirinto Aleatório

Se você quiser um novo desafio com um labirinto novo e selecionado
aleatoriamente.

*   **Com Teleoperação:** Pressione a tecla `n` no terminal `cg_teleop`.
*   **Comando Manual:**
    ```bash
    ros2 service call /reset cg_interfaces/srv/Reset "{is_random: true}"
    ```
A resposta do serviço informará o nome do arquivo do novo labirinto que foi
carregado.

## 6. Obtendo os Dados Completos do Labirinto

Se você quiser obter o layout de todo o labirinto atual (por exemplo, para
construir um mapa externo), você pode usar o serviço `/get_map`.

```bash
ros2 service call /get_map cg_interfaces/srv/GetMap
```

Isso retornará uma representação "achatada" da grade do labirinto e suas
dimensões.
