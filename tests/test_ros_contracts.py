"""Unit tests of service contracts with ROS/graphics dependencies mocked.

These exercise the actual adapters, but do not test DDS or ROS installation.
"""

from concurrent.futures import Future
import csv
import importlib
from pathlib import Path
import sys
import tempfile
import threading
import types
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'src/cg_navigation'), str(ROOT / 'tools')]

from cg_navigation.core import NavigationError  # noqa: E402
from validate_navigation import HeadlessMaze, OfflineTransport  # noqa: E402


def module(name, **attributes):
    result = types.ModuleType(name)
    result.__dict__.update(attributes)
    return result


class DrawingMaze(HeadlessMaze):
    def __init__(self, values, resolution=None):
        super().__init__(values)

    def draw(self):
        pass


fake_ros = module('rclpy', spin_until_future_complete=Mock())
service_type = types.SimpleNamespace(Request=types.SimpleNamespace)
dependencies = {
    'pygame': module('pygame'),
    'rclpy': fake_ros,
    'rclpy.node': module('rclpy.node', Node=object),
    'rclpy.qos': module('rclpy.qos', qos_profile_sensor_data=object()),
    'cg_interfaces': module('cg_interfaces'),
    'cg_interfaces.msg': module('cg_interfaces.msg', RobotSensors=types.SimpleNamespace),
    'cg_interfaces.srv': module('cg_interfaces.srv', MoveCmd=service_type,
                                Reset=service_type, GetMap=service_type),
    'ament_index_python': module('ament_index_python'),
    'ament_index_python.packages': module(
        'ament_index_python.packages', get_package_share_directory=lambda name: ''),
    'cg.Maze': module('cg.Maze', Maze=DrawingMaze),
}
with patch.dict(sys.modules, dependencies):
    Game = importlib.import_module('cg.Game').Game
    Navigator = importlib.import_module('cg_navigation.ros_node').Navigator


class ResetContractTests(unittest.TestCase):
    def test_successful_reset_waits_for_the_game_loop(self):
        values = [list(row) for row in ('bbbbb', 'brftb', 'bbbbb')]
        world = OfflineTransport(values)
        world.move('right')
        game = Game.__new__(Game)
        game.maze, game.robot = world.maze, world.robot
        game.resolution = 720
        game.state_lock = threading.Lock()
        game.reset_complete = threading.Event()
        game.reset_requested = False
        game.win = game.win_handled = True
        game.handle_input = lambda: None
        game.get_logger = lambda: Mock()
        queued = threading.Event()
        original_clear = game.reset_complete.clear

        def clear_and_signal():
            original_clear()
            queued.set()

        game.reset_complete.clear = clear_and_signal
        response = types.SimpleNamespace()
        request = types.SimpleNamespace(is_random=False, map_name='')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'maze.csv'
            with path.open('w', newline='') as stream:
                csv.writer(stream).writerows(values)
            game.map_path = str(path)
            worker = threading.Thread(target=game.handle_reset_request, args=(request, response))
            worker.start()
            try:
                self.assertTrue(queued.wait(timeout=1.0))
                self.assertTrue(worker.is_alive(), 'Reset confirmou antes de ser aplicado')
                game.update()
                worker.join(timeout=1.0)
                self.assertFalse(worker.is_alive())
                self.assertTrue(response.success)
                self.assertFalse(game.win)
                self.assertFalse(game.reset_requested)
                self.assertEqual(game.robot.pos, (1, 1))
            finally:
                game.reset_complete.set()
                worker.join(timeout=1.0)


class RosMovementContractTests(unittest.TestCase):
    def navigator(self):
        node = Navigator.__new__(Navigator)
        node.timeout = 0.01
        node.step_delay = 0
        node.absolute_position = (3, 4)
        return node

    def test_move_ignores_target_position_and_checks_robot_position(self):
        class Response:
            success = True
            robot_pos = (3, 5)

            @property
            def target_pos(self):
                raise AssertionError('A parte 2 tentou ler a posicao secreta do alvo')

        node = self.navigator()
        node.move_client = object()
        node.request = lambda client, request: Response()
        self.assertTrue(node.move('right'))
        self.assertEqual(node.absolute_position, (3, 5))

    def test_unexpected_displacement_aborts(self):
        node = self.navigator()
        node.move_client = object()
        node.request = lambda client, request: types.SimpleNamespace(
            success=True, robot_pos=(7, 7))
        with self.assertRaises(NavigationError):
            node.move('right')

    def test_service_timeout_does_not_resend_an_uncertain_move(self):
        node = self.navigator()
        pending = Future()
        client = types.SimpleNamespace(
            srv_name='/move_command', wait_for_service=lambda timeout_sec: True,
            call_async=Mock(return_value=pending))
        with self.assertRaises(NavigationError):
            node.request(client, object())
        client.call_async.assert_called_once()
        self.assertTrue(pending.cancelled())


if __name__ == '__main__':
    unittest.main()
