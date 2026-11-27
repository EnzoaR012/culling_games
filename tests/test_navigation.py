"""Behavioral tests: shortest routes, honest sensing, exploration, and replay."""

import csv
import heapq
import json
import random
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/cg_navigation'), str(ROOT / 'tools')]

from cg_navigation.core import (  # noqa: E402
    NavigationError, NoPathError, direction_between, execute_path, explore,
    read_grid, shortest_path,
)
from cg_navigation.solution import run_solution  # noqa: E402
from validate_navigation import OfflineTransport  # noqa: E402


def grid(*rows):
    return [list(row) for row in rows]


def dijkstra_distance(values, start, target):
    """Independent reference implementation, not BFS under test."""
    frontier = [(0, start)]
    distances = {start: 0}
    while frontier:
        cost, current = heapq.heappop(frontier)
        if current == target:
            return cost
        if cost != distances[current]:
            continue
        row, col = current
        for nr, nc in ((row, col + 1), (row + 1, col), (row, col - 1), (row - 1, col)):
            if not (0 <= nr < len(values) and 0 <= nc < len(values[0])):
                continue
            if values[nr][nc] == 'b':
                continue
            if cost + 1 < distances.get((nr, nc), float('inf')):
                distances[nr, nc] = cost + 1
                heapq.heappush(frontier, (cost + 1, (nr, nc)))
    return None


class SensorOnly:
    """The explorer gets no grid, target coordinates, or get_map method."""
    def __init__(self, transport):
        self._observe = transport.observe
        self._move = transport.move

    def observe(self):
        return self._observe()

    def move(self, direction):
        return self._move(direction)


class PlannerTests(unittest.TestCase):
    def test_bfs_matches_independent_dijkstra_on_random_grids(self):
        rng = random.Random(27)
        for _ in range(100):
            values = [['b' if rng.random() < 0.3 else 'f' for _ in range(9)]
                      for _ in range(7)]
            values[0][0], values[-1][-1] = 'r', 't'
            cells, start, target = read_grid(values)
            distance = dijkstra_distance(values, start, target)
            if distance is None:
                with self.assertRaises(NoPathError):
                    shortest_path(cells, start, target)
            else:
                path = shortest_path(cells, start, target)
                self.assertEqual(len(path) - 1, distance)
                self.assertEqual(path[0], start)
                self.assertEqual(path[-1], target)
                for previous, current in zip(path, path[1:]):
                    direction_between(previous, current)
                    self.assertNotEqual(cells[current], 'b')

    def test_unknown_cells_are_not_traversable(self):
        with self.assertRaises(NoPathError):
            shortest_path({(0, 0): 'f', (0, 2): 't'}, (0, 0), (0, 2))

    def test_invalid_grids_and_diagonal_moves_are_rejected(self):
        for values in ([], grid('rf', 't'), grid('rrt'), grid('r?ft'), grid('rfff')):
            with self.assertRaises(NavigationError):
                read_grid(values)
        with self.assertRaises(NavigationError):
            direction_between((0, 0), (1, 1))

    def test_start_equals_target(self):
        self.assertEqual(shortest_path({(0, 0): 'f'}, (0, 0), (0, 0)), [(0, 0)])


class MappingTests(unittest.TestCase):
    def test_sensor_only_mapping_returns_to_start_without_winning(self):
        world = OfflineTransport(grid('bbbbbbb', 'brffffb', 'bfbfbfb', 'bffftfb', 'bbbbbbb'))
        result = explore(SensorOnly(world))
        self.assertEqual(world.robot.pos, (1, 1))
        self.assertFalse(world.won)
        self.assertEqual(world.map_requests, 0)
        self.assertEqual(result.exploration_steps, 2 * (result.visited_cells - 1))
        self.assertTrue(shortest_path(result.cells, result.start, result.target))

    def test_target_can_block_a_whole_unneeded_region(self):
        world = OfflineTransport(grid('bbbbbbbb', 'brftfffb', 'bbbbbbbb'))
        with tempfile.TemporaryDirectory() as directory:
            report = run_solution(world, directory)
        self.assertEqual(report['part2']['visited_cells'], 2)
        self.assertEqual(report['part2']['steps'], 2)
        self.assertTrue(all(report['verification'].values()))
        self.assertTrue(world.won)

    def test_part2_never_requests_full_map(self):
        world = OfflineTransport(grid('rff', 'fbf', 'fft'))

        def forbidden():
            self.fail('A parte 2 tentou consultar o mapa completo')

        world.get_map = forbidden
        with tempfile.TemporaryDirectory() as directory:
            report = run_solution(world, directory, mode='part2')
        self.assertEqual(report['part2']['steps'], 4)
        self.assertTrue(world.won)

    def test_unreachable_target_fails_after_exhausting_free_component(self):
        world = OfflineTransport(grid('bbbbbbb', 'brfbftb', 'bbbbbbb'))
        with self.assertRaises(NoPathError):
            explore(SensorOnly(world))
        self.assertFalse(world.won)
        self.assertEqual(world.robot.pos, (1, 1))

    def test_all_repository_maps_reproduce_exact_reference_route(self):
        for path in sorted((ROOT / 'src/cg/maps').glob('*.csv')):
            with self.subTest(map=path.name):
                with path.open(newline='') as stream:
                    world = OfflineTransport(list(csv.reader(stream)))
                with tempfile.TemporaryDirectory() as directory:
                    report = run_solution(world, directory)
                    saved = json.loads((Path(directory) / 'part2.json').read_text(encoding='utf-8'))
                    with (Path(directory) / 'discovered_map.csv').open(newline='') as stream:
                        mapped_grid = list(csv.reader(stream))
                    row_min, col_min = saved['csv_top_left_local']
                    loaded_cells = {
                        (row + row_min, col + col_min): value
                        for row, values in enumerate(mapped_grid)
                        for col, value in enumerate(values) if value != '?'
                    }
                    replay = shortest_path(
                        loaded_cells, tuple(saved['start']), tuple(saved['target']))
                    self.assertEqual(replay, [tuple(position) for position in saved['path']])
                    world.reset()
                    execute_path(world, replay)
                self.assertTrue(all(report['verification'].values()))
                self.assertEqual(world.map_requests, 1)
                self.assertTrue(world.won)


class SimulatorSafetyTests(unittest.TestCase):
    def test_boundaries_and_invalid_commands_do_not_move_or_wrap(self):
        world = OfflineTransport(grid('rf', 'ft'))
        for direction in ('up', 'left', 'diagonal', ''):
            self.assertFalse(world.move(direction))
            self.assertEqual(world.robot.pos, (0, 0))
        self.assertEqual(world.observe()['up'], 'b')
        self.assertEqual(world.observe()['up_left'], 'b')


if __name__ == '__main__':
    unittest.main()
