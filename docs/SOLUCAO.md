# Solução: navegação autônoma e construção do mapa

## Escopo e estado da validação

O projeto implementa navegação com mapa completo e construção de um mapa por
sensores durante a exploração. Os dois modos permitem calcular e executar a
menor rota até o alvo, com comparação automática dos resultados.
Os resultados salvos em `artifacts/validation` foram
obtidos offline com a classe `cg.Robot` do simulador. A comunicação por ROS 2 e
a janela Pygame também foram executadas no Docker com Ubuntu 24.04 e ROS 2 Jazzy,
nos mapas `1.csv` e `test.csv`. Ambos reproduziram a rota ótima nas duas partes;
as evidências dessa integração estão em `artifacts/ros_validation`.

## Modelo do problema

Cada célula livre é um vértice de um grafo. Há uma aresta entre duas células
livres adjacentes na horizontal ou vertical. Cada aresta custa um movimento.
Paredes não são vértices transitáveis. A posição é `(linha, coluna)`; descer
incrementa a linha e ir à direita incrementa a coluna.

| Símbolo | Significado |
| --- | --- |
| `r` | Robô; a célula é transitável |
| `t` | Alvo; é transitável, mas entrar nele encerra o jogo |
| `f` | Livre |
| `b` | Parede ou limite externo |
| `?` | Desconhecido no mapa descoberto; não pode ser usado no planejamento |

Os sensores observam oito vizinhos, mas o robô só possui quatro ações de
movimento. Observar uma diagonal não cria uma aresta diagonal no grafo.

## Organização do código

| Arquivo | Responsabilidade |
| --- | --- |
| `src/cg_navigation/cg_navigation/core.py` | BFS, reconstrução de rota e exploração DFS |
| `src/cg_navigation/cg_navigation/solution.py` | Execução das partes e gravação das evidências |
| `src/cg_navigation/cg_navigation/ros_node.py` | Tópico de sensores e clientes dos serviços ROS |
| `tools/validate_navigation.py` | Adaptador offline que usa a classe `cg.Robot` original |
| `tests/test_navigation.py` | Testes do planejamento, mapeamento e movimentos |
| `tests/test_ros_contracts.py` | Testes unitários dos contratos de reset e movimento, com dependências ROS simuladas |

A separação permite testar a lógica sem depender de instalação ROS, descoberta
DDS ou interface gráfica. O adaptador offline não testa esses componentes.
Os testes também recarregam o CSV e o JSON exportados, recalculam a rota a
partir desses arquivos e a executam novamente no adaptador offline.

## Parte 1: BFS sobre o mapa completo

O nó obtém o mapa por `/get_map` e remonta a matriz usando as dimensões da
resposta. Valida o conteúdo, identifica início e alvo e executa BFS.

BFS mantém uma fila FIFO. Ao descobrir uma célula, registra seu predecessor e a
coloca na fila. Uma célula já descoberta não volta à fila. Quando remove o alvo,
reconstrói a rota seguindo os predecessores até o início e inverte essa lista.

A busca visita primeiro a distância 0, depois 1, depois 2 e assim por diante.
Logo, o primeiro caminho descoberto até o alvo tem o menor número de arestas.
Essa garantia depende do custo uniforme: todos os movimentos custam 1.

Tempo: `O(V + E)`. Memória auxiliar: `O(V)`. Neste grid, o grau de cada vértice
é no máximo 4, portanto `E = O(V)` e a busca é linear no tamanho do grafo.
Ler a matriz completa também custa `O(linhas * colunas)`.

## Parte 2: explorar sem conhecer o mapa

O explorador recebe somente duas operações: `observe()` e `move(direction)`.
Não recebe a matriz original, dimensões, rota de referência ou posição global
do alvo. A origem local é `(0, 0)`. Os eixos mantêm a orientação do simulador.

1. Lê os oito sensores e registra cada célula em um dicionário de coordenadas.
2. Escolhe um vizinho cardinal livre ainda não visitado.
3. Move até ele, coloca sua posição na pilha e repete a leitura.
4. Quando não há vizinho novo, remove o topo da pilha e volta fisicamente ao pai.
5. Termina quando esgota os vizinhos da origem e retorna ao início.
6. Executa BFS sobre o mapa descoberto e percorre a rota até o alvo.

O conjunto `visited` registra células fisicamente visitadas. O dicionário de
células conhecidas contém também paredes e células observadas à distância.
Esses conjuntos não são equivalentes: observar uma célula não é visitá-la.

A implementação é iterativa para evitar o limite de recursão do Python.
O retorno percorre uma aresta real no simulador: retirar um item da pilha, por
si só, não muda a posição física do robô.

### Por que o alvo não é visitado durante a exploração?

O simulador recusa movimentos depois da vitória. Entrar no alvo antes de
concluir o mapeamento impediria continuar ou retornar ao início.

Por isso, o explorador trata o alvo como um ponto terminal: registra sua posição
quando o observa, mas só entra nele na reprodução da rota. Mapeia toda a região
livre alcançável a partir do início **sem atravessar o alvo**. Regiões cujo único
acesso atravessa o alvo podem permanecer parcialmente desconhecidas.

Essa estratégia preserva a menor rota: um caminho mínimo com custos positivos é
simples, sem repetir vértices. Antes do último passo, ele nunca atravessa o alvo.
Portanto, todos os vértices anteriores ao alvo pertencem à região explorada.
O vizinho imediatamente anterior ao alvo também observa e registra o alvo.

### A garantia de optimalidade do mapa descoberto

Considere `G`, o grafo verdadeiro, e `H`, o grafo de células conhecidas livres:

- `H` só contém células e adjacências observadas, então não inventa atalhos.
  A menor distância em `H` não pode ser menor que a menor distância em `G`.
- A exploração cobre todas as células de qualquer rota mínima até o alvo.
  Logo, `H` contém uma rota mínima de `G`, e sua menor distância não pode ser maior.

As duas desigualdades implicam que as menores distâncias são iguais.
Ambas as execuções de BFS usam a mesma ordem `up`, `down`, `left`, `right`.
Isso também torna reproduzível o desempate quando há várias rotas ótimas.

DFS não otimiza o percurso de exploração. Se visitar `N` células livres sem
entrar no alvo, realiza `2 * (N - 1)` movimentos: ida e volta em cada aresta da
árvore de exploração. A rota final tem custo separado.

## Comprovação automática

No modo `both`, a parte 1 é executada primeiro. Depois, o mesmo mapa é reiniciado.
O explorador cria seu próprio mapa sem receber os dados da parte 1.
Somente após o fim da exploração e do novo BFS o programa compara as rotas.

A parte 1 usa coordenadas globais. A parte 2 usa coordenadas relativas à sua
origem. A comparação soma a posição inicial da parte 1 às coordenadas locais;
essa translação não revela nada ao explorador nem altera o planejamento.

O relatório verifica:

- `same_minimum_steps`: a mesma quantidade de movimentos nas duas rotas;
- `reference_route_fully_known`: todas as células da rota original são conhecidas;
- `same_route`: a sequência de células é exatamente igual, depois da translação.

Após a verificação, o robô executa a rota descoberta. O relatório só marca
`executed: true` quando todos os movimentos foram confirmados pelo serviço.
Cada rota contém o início e o fim: a quantidade de movimentos é o tamanho da
lista menos 1.

O CSV do mapa pode começar em uma coordenada local negativa. O campo
`csv_top_left_local` informa a coordenada da célula da primeira linha e coluna
do arquivo. Células não observadas continuam `?`, sem serem declaradas paredes.

## Integração com ROS e ajustes no simulador

O adaptador assina `/culling_games/robot_sensors` com
`qos_profile_sensor_data`, compatível com o publicador original. Usa os serviços
`/move_command` e `/reset`; só cria um cliente para `/get_map` na parte 1.
O campo `target_pos` de `MoveCmd` é ignorado para não revelar o alvo na parte 2.
`robot_pos` serve para conferir o deslocamento confirmado, sem fornecer o mapa.

Os pedidos são enviados fora dos callbacks do executor. O adaptador espera a
resposta de cada movimento e novas leituras antes de continuar. Um timeout
interrompe a execução: reenviar um movimento incerto poderia executar dois passos.

Foram feitos ajustes pontuais no simulador:

- O reset espera a aplicação no loop gráfico antes de responder com sucesso.
- A leitura de sensores e os serviços de mapa e movimento usam o mesmo lock
  do reset, impedindo leituras no meio de uma atualização de posição.
- Sensores fora da matriz retornam parede; movimentos para fora são recusados.
- Direções inválidas são recusadas.
- A renderização tem limite de 60 quadros por segundo para evitar consumo
  contínuo de CPU pelo laço gráfico, inclusive na tela virtual do Docker.

## Limites e escolhas conscientes

- O ambiente é estático e determinístico, com orientação fixa e movimentos
  discretos confirmados. Não há ruído de sensor nem estimativa probabilística.
- Isto é mapeamento em grid com localização relativa conhecida pelos movimentos,
  não uma implementação de SLAM probabilístico.
- Não há garantia de que a exploração tenha o menor custo. A garantia é da
  rota final, depois do mapeamento.
- Paredes cercadas e regiões inacessíveis não precisam ser totalmente observadas
  para reproduzir a rota. O objetivo é suficiência do mapa para a rota pedida.
- O alvo inacessível gera erro explícito; o algoritmo não supõe passagem por
  células desconhecidas.
- Se outro controlador mover o robô ou reiniciar o mundo, a execução deve ser
  interrompida e refeita.
- A interface original usa posições `int8` e dimensões `uint8`; a implementação
  conserva essas interfaces e os mapas de 29 por 29 do repositório.

## Referências técnicas

- [Boost.Graph: BFS e complexidade](https://www.boost.org/latest/libs/graph/doc/html/graph/algorithms/traversal/breadth_first_search.html).
- [ROS 2: projeto das políticas de QoS](https://design.ros2.org/articles/qos.html).
- Interfaces `RobotSensors.msg`, `MoveCmd.srv`, `GetMap.srv` e `Reset.srv`
  deste repositório.
