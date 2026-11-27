"""Grid search and online mapping. Coordinates always mean (row, column)."""

from collections import deque
from dataclasses import dataclass


# The fixed order makes both shortest-path results reproducible, even with ties.
DIRECTIONS = {
    'up': (-1, 0),
    'down': (1, 0),
    'left': (0, -1),
    'right': (0, 1),
}
SENSOR_OFFSETS = dict(DIRECTIONS, **{
    'up_left': (-1, -1),
    'up_right': (-1, 1),
    'down_left': (1, -1),
    'down_right': (1, 1),
})
WALKABLE = frozenset(('f', 'r', 't'))


class NavigationError(RuntimeError):
    """The robot cannot safely complete the requested navigation."""


class NoPathError(NavigationError):
    """There is no known traversable path from start to target."""


def add(position, offset):
    return position[0] + offset[0], position[1] + offset[1]


def read_grid(grid):
    """Validate a complete map and return its cells, robot, and target."""
    if not grid or not grid[0] or any(len(row) != len(grid[0]) for row in grid):
        raise NavigationError('O mapa deve ser uma matriz retangular nao vazia.')
    cells = {}
    starts, targets = [], []
    for row, values in enumerate(grid):
        for col, value in enumerate(values):
            if value not in WALKABLE | {'b'}:
                raise NavigationError('Simbolo desconhecido no mapa: {!r}'.format(value))
            cells[row, col] = value
            if value == 'r':
                starts.append((row, col))
            elif value == 't':
                targets.append((row, col))
    if len(starts) != 1 or len(targets) != 1:
        raise NavigationError('O mapa deve conter exatamente um robo e um alvo.')
    return cells, starts[0], targets[0]


def shortest_path(cells, start, target):
    """BFS: a minimum-step path, including both endpoints, in O(V + E)."""
    if cells.get(start) not in WALKABLE or cells.get(target) not in WALKABLE:
        raise NoPathError('Inicio ou alvo fora do espaco livre conhecido.')
    frontier = deque([start])
    parents = {start: None}
    while frontier:
        current = frontier.popleft()
        if current == target:
            path = []
            while current is not None:
                path.append(current)
                current = parents[current]
            return path[::-1]
        for offset in DIRECTIONS.values():
            neighbor = add(current, offset)
            # Missing cells are UNKNOWN, never assumed to be free.
            if neighbor not in parents and cells.get(neighbor) in WALKABLE:
                parents[neighbor] = current
                frontier.append(neighbor)
    raise NoPathError('Nao existe caminho conhecido ate o alvo.')


def direction_between(start, end):
    delta = end[0] - start[0], end[1] - start[1]
    for direction, offset in DIRECTIONS.items():
        if delta == offset:
            return direction
    raise NavigationError('A rota contem um salto ou movimento diagonal.')


def execute_path(transport, path):
    """Execute only cardinal edges; a refused move aborts the static-map run."""
    for start, end in zip(path, path[1:]):
        direction = direction_between(start, end)
        if not transport.move(direction):
            raise NavigationError('Movimento recusado: {} -> {}'.format(start, end))


@dataclass
class MappingResult:
    cells: dict
    start: tuple
    target: tuple
    visited_cells: int
    exploration_steps: int


def explore(transport):
    """Iterative DFS using ONLY observe() and move(), in local coordinates.

    The target is observed but never entered during exploration: the simulator
    stops accepting moves after a win. Every free cell reachable without crossing
    the target is visited, then the robot returns to its initial position.
    """
    start = (0, 0)
    current = start
    cells = {start: 'f'}
    visited = {start}
    stack = [start]
    target = None
    steps = 0
    while stack:
        readings = transport.observe()
        cells[current] = 'f'
        for name, offset in SENSOR_OFFSETS.items():
            value = readings[name]
            if value not in WALKABLE | {'b'}:
                raise NavigationError('Leitura de sensor invalida: {!r}'.format(value))
            position = add(current, offset)
            if value == 't':
                if target is not None and target != position:
                    raise NavigationError('Sensores inconsistentes: mais de um alvo.')
                target = position
            cells[position] = 'f' if value == 'r' else value

        next_cell = next((add(current, offset) for offset in DIRECTIONS.values()
                          if cells.get(add(current, offset)) == 'f'
                          and add(current, offset) not in visited), None)
        if next_cell is None:
            stack.pop()
            if not stack:
                break
            next_cell = stack[-1]
        else:
            visited.add(next_cell)
            stack.append(next_cell)

        if not transport.move(direction_between(current, next_cell)):
            raise NavigationError('O movimento contradiz os sensores; reinicie a execucao.')
        current = next_cell
        steps += 1

    if target is None:
        raise NoPathError('Alvo nao encontrado na regiao alcancavel pelos sensores.')
    return MappingResult(cells, start, target, len(visited), steps)
