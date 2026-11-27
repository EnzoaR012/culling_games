"""Reproduce both parts offline, using the simulator's real Robot implementation.

The offline world is a test adapter, not a replacement for the ROS/Pygame demo.
Only this adapter reads CSV; the mapper receives exclusively observe()/move().
"""

import argparse
import csv
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/cg_navigation'), str(ROOT / 'src/cg')]

from cg.Robot import Robot  # noqa: E402
from cg_navigation.solution import run_solution, write_json  # noqa: E402


class HeadlessMaze:
    def __init__(self, grid):
        self.grid = [row[:] for row in grid]

    def get_occupancy_grid(self):
        return [row[:] for row in self.grid]

    def get_cell(self, position):
        row, col = position
        if 0 <= row < len(self.grid) and 0 <= col < len(self.grid[row]):
            return self.grid[row][col]
        return 'b'

    def set_cell(self, position, value):
        row, col = position
        self.grid[row][col] = value


class OfflineTransport:
    def __init__(self, grid):
        self.initial = [row[:] for row in grid]
        self.map_requests = 0
        self.sensor_reads = 0
        self.moves = 0
        self.reset()

    def reset(self):
        self.maze = HeadlessMaze(self.initial)
        self.robot = Robot(self.maze)
        self.target = next((
            (r, c) for r, values in enumerate(self.initial)
            for c, value in enumerate(values) if value == 't'), None)
        self.won = False

    def get_map(self):
        self.map_requests += 1
        return self.maze.get_occupancy_grid()

    def observe(self):
        self.sensor_reads += 1
        return self.robot.check_surroundings()

    def move(self, direction):
        if self.won:
            return False
        success = self.robot.move(direction)
        if success:
            self.moves += 1
        if self.robot.pos == self.target:
            self.won = True
        return success


def validate_maps(maps_dir, output_dir):
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    summary = []
    paths = sorted(Path(maps_dir).glob('*.csv'))
    if not paths:
        raise ValueError('Nenhum mapa CSV encontrado.')
    for path in paths:
        with path.open(newline='', encoding='utf-8') as stream:
            transport = OfflineTransport(list(csv.reader(stream)))
        report = run_solution(transport, output / path.stem)
        if transport.map_requests != 1 or not transport.won:
            raise AssertionError('A parte 2 acessou o mapa ou nao chegou ao alvo.')
        row = {
            'map': path.name, 'part1_steps': report['part1']['steps'],
            'part2_steps': report['part2']['steps'],
            'exploration_steps': report['part2']['exploration_steps'],
            'visited_cells': report['part2']['visited_cells'],
            **report['verification'],
        }
        summary.append(row)
        print('{map}: BFS={part1_steps}, mapa construido={part2_steps}, '
              'exploracao={exploration_steps}, mesma rota={same_route}'.format(**row))
    with (output / 'summary.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    write_json(output / 'summary.json', {
        'environment': 'offline adapter using cg.Robot; NOT a ROS integration test',
        'maps_validated': len(summary), 'results': summary,
    })
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps', type=Path, default=ROOT / 'src/cg/maps')
    parser.add_argument('--output', type=Path, default=ROOT / 'artifacts/validation')
    arguments = parser.parse_args()
    validate_maps(arguments.maps, arguments.output)
