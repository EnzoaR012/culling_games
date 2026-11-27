"""Check browser access and ROS service discovery without moving the robot."""

from urllib.request import urlopen

import rclpy
from rclpy.node import Node
from cg_interfaces.srv import MoveCmd, Reset


def main():
    with urlopen('http://127.0.0.1:6080/vnc.html', timeout=2) as response:
        if response.status != 200:
            return 1
    rclpy.init()
    node = Node('docker_readiness_check')
    try:
        move = node.create_client(MoveCmd, '/move_command')
        reset = node.create_client(Reset, '/reset')
        return 0 if (move.wait_for_service(timeout_sec=3)
                     and reset.wait_for_service(timeout_sec=3)) else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
