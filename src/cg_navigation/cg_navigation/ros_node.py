"""ROS 2 adapter: synchronous orchestration outside executor callbacks."""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from cg_interfaces.msg import RobotSensors
from cg_interfaces.srv import GetMap, MoveCmd, Reset

from .core import DIRECTIONS, SENSOR_OFFSETS, NavigationError, add
from .solution import run_solution


class Navigator(Node):
    def __init__(self):
        super().__init__('cg_navigation')
        self.declare_parameter('mode', 'both')
        self.declare_parameter('output_dir', 'artifacts/ros')
        self.declare_parameter('step_delay', 0.02)
        self.declare_parameter('timeout', 10.0)
        self.timeout = float(self.get_parameter('timeout').value)
        self.step_delay = float(self.get_parameter('step_delay').value)
        if self.timeout <= 0 or self.step_delay < 0:
            raise NavigationError('timeout deve ser positivo e step_delay nao negativo.')
        self.latest_sensors = None
        self.sensor_sequence = 0
        self.absolute_position = None
        self.sensor_sub = self.create_subscription(
            RobotSensors, '/culling_games/robot_sensors', self.on_sensors,
            qos_profile_sensor_data)
        self.move_client = self.create_client(MoveCmd, '/move_command')
        self.reset_client = self.create_client(Reset, '/reset')
        # Created lazily: part2 does not even require the /get_map service.
        self.map_client = None

    def on_sensors(self, message):
        self.latest_sensors = {name: getattr(message, name) for name in SENSOR_OFFSETS}
        self.sensor_sequence += 1

    def request(self, client, request):
        if not client.wait_for_service(timeout_sec=self.timeout):
            raise NavigationError('Servico indisponivel: ' + client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.timeout)
        if not future.done():
            # Retrying a timed-out movement could move twice: always abort.
            future.cancel()
            raise NavigationError('Tempo esgotado no servico ' + client.srv_name)
        error = future.exception()
        if error is not None:
            raise NavigationError('Falha no servico: ' + str(error))
        response = future.result()
        if response is None:
            raise NavigationError('Servico retornou resposta vazia.')
        return response

    def get_map(self):
        self.map_client = self.create_client(GetMap, '/get_map')
        response = self.request(self.map_client, GetMap.Request())
        shape = list(response.occupancy_grid_shape)
        if len(shape) != 2 or min(shape) <= 0:
            raise NavigationError('Dimensoes do mapa invalidas.')
        rows, cols = shape
        flat = list(response.occupancy_grid_flattened)
        if len(flat) != rows * cols:
            raise NavigationError('Dimensoes e conteudo do mapa divergem.')
        grid = [flat[row * cols:(row + 1) * cols] for row in range(rows)]
        self.absolute_position = next(
            ((r, c) for r, values in enumerate(grid)
             for c, value in enumerate(values) if value == 'r'), None)
        return grid

    def reset(self):
        request = Reset.Request()
        request.is_random = False
        response = self.request(self.reset_client, request)
        if not response.success:
            raise NavigationError('O simulador nao confirmou o reset.')
        # The patched simulator acknowledges only after applying the reset.
        self.absolute_position = None
        self.latest_sensors = None

    def observe(self):
        # Drain queued messages, then require a NEW sample after movement/reset.
        # Spinning in this method is safe: it is not an executor callback.
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.0)
        previous = self.sensor_sequence
        deadline = time.monotonic() + self.timeout
        while rclpy.ok() and self.sensor_sequence == previous:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise NavigationError('Sem dados novos dos sensores; confira o QoS.')
            rclpy.spin_once(self, timeout_sec=min(remaining, 0.1))
        if not rclpy.ok():
            raise NavigationError('ROS foi encerrado durante o sensoriamento.')
        return dict(self.latest_sensors)

    def move(self, direction):
        request = MoveCmd.Request()
        request.direction = direction
        response = self.request(self.move_client, request)
        actual = tuple(response.robot_pos)
        if response.success and self.absolute_position is not None:
            expected = add(self.absolute_position, DIRECTIONS[direction])
            if actual != expected:
                raise NavigationError('Posicao inesperada; houve controle externo ou reset.')
        self.absolute_position = actual
        # target_pos is deliberately NEVER read: it leaks the target in part2.
        if self.step_delay:
            time.sleep(self.step_delay)
        return response.success


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = Navigator()
        mode = node.get_parameter('mode').value
        output = node.get_parameter('output_dir').value
        node.get_logger().info('Iniciando {}. Evidencias em {}'.format(mode, output))
        # Always begin from a clean board, including when invoked after a win.
        node.reset()
        report = run_solution(node, output, mode)
        node.get_logger().info('Concluido: ' + str(report.get('verification', 'rota executada')))
    except (NavigationError, OSError) as error:
        if node is not None:
            node.get_logger().error(str(error))
        exit_code = 1
    except KeyboardInterrupt:
        exit_code = 130
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if exit_code:
        raise SystemExit(exit_code)
