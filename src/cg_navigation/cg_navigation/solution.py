"""Run both assignment parts and save auditable paths, maps, and comparisons."""

import csv
import json
from pathlib import Path

from .core import (
    NavigationError, execute_path, explore, read_grid, shortest_path,
)


def write_json(path, payload):
    Path(path).write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def save_mapping(directory, result):
    """Unknown cells remain '?'; CSV offset is recorded in the JSON metadata."""
    row_min = min(row for row, _ in result.cells)
    row_max = max(row for row, _ in result.cells)
    col_min = min(col for _, col in result.cells)
    col_max = max(col for _, col in result.cells)
    with (directory / 'discovered_map.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        for row in range(row_min, row_max + 1):
            writer.writerow([
                'r' if (row, col) == result.start else result.cells.get((row, col), '?')
                for col in range(col_min, col_max + 1)
            ])
    return [row_min, col_min]


def run_solution(transport, output_dir, mode='both'):
    """Transport supplies get_map/reset/observe/move; part2 never calls get_map.

    In 'both' mode the reference is used only AFTER mapping and BFS are complete.
    No reference cells or target coordinates are passed to the explorer.
    """
    if mode not in ('part1', 'part2', 'both'):
        raise NavigationError('mode deve ser part1, part2 ou both.')
    directory = Path(output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    report = {'mode': mode}
    reference = None
    if mode in ('part1', 'both'):
        cells, start, target = read_grid(transport.get_map())
        reference = shortest_path(cells, start, target)
        execute_path(transport, reference)
        report['part1'] = {
            'algorithm': 'BFS', 'coordinate_frame': 'simulator (row, column)',
            'start': start, 'target': target, 'steps': len(reference) - 1,
            'path': reference, 'executed': True,
        }
        write_json(directory / 'part1.json', report['part1'])
    if mode == 'both':
        transport.reset()
    if mode in ('part2', 'both'):
        result = explore(transport)
        path = shortest_path(result.cells, result.start, result.target)
        offset = save_mapping(directory, result)
        report['part2'] = {
            'mapping_algorithm': 'DFS with backtracking', 'planning_algorithm': 'BFS',
            'coordinate_frame': 'local; start = (0, 0); axes = (row, column)',
            'csv_top_left_local': offset, 'unknown_cell': '?',
            'start': result.start, 'target': result.target,
            'visited_cells': result.visited_cells,
            'known_cells': len(result.cells),
            'exploration_steps': result.exploration_steps,
            'steps': len(path) - 1, 'path': path,
            'full_map_requested': False,
        }
        if reference is not None:
            # This translation/comparison does not affect the already-built map.
            origin = reference[0]
            absolute = [(r + origin[0], c + origin[1]) for r, c in path]
            reference_known = all(
                result.cells.get((r - origin[0], c - origin[1])) in ('f', 't')
                for r, c in reference
            )
            report['verification'] = {
                'same_route': absolute == reference,
                'same_minimum_steps': len(path) == len(reference),
                'reference_route_fully_known': reference_known,
            }
            if not all(report['verification'].values()):
                write_json(directory / 'report.json', report)
                raise NavigationError('O mapa construido nao reproduziu a rota de referencia.')
        # DFS has physically returned to the start. Replay needs no reset or map.
        execute_path(transport, path)
        report['part2']['executed'] = True
        write_json(directory / 'part2.json', report['part2'])
    write_json(directory / 'report.json', report)
    return report
