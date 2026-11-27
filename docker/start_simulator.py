"""Supervise a virtual desktop and the ROS/Pygame simulator in one container."""

import os
import signal
import socket
import subprocess
import sys
import time


def main():
    processes = []
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    def start(command):
        print('Starting: ' + ' '.join(command), flush=True)
        process = subprocess.Popen(command)
        processes.append(process)
        return process

    def ensure_alive():
        if stopping:
            raise InterruptedError('Container is stopping.')
        for process in processes:
            if process.poll() is not None:
                raise RuntimeError('A simulator process exited: ' + str(process.args))

    def wait_until(check, description):
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            ensure_alive()
            if check():
                return
            time.sleep(0.1)
        raise RuntimeError('Timed out waiting for ' + description)

    def display_ready():
        return subprocess.run(
            ['xdpyinfo', '-display', os.environ.get('DISPLAY', ':99')],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            timeout=2, check=False).returncode == 0

    def vnc_ready():
        try:
            with socket.create_connection(('127.0.0.1', 5900), timeout=0.5):
                return True
        except OSError:
            return False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    exit_code = 0
    try:
        start(['Xvfb', os.environ.get('DISPLAY', ':99'), '-screen', '0',
               '1024x900x24', '-nolisten', 'tcp'])
        wait_until(display_ready, 'the virtual display')
        start(['openbox'])
        start(['x11vnc', '-display', os.environ.get('DISPLAY', ':99'),
               '-forever', '-shared', '-rfbport', '5900',
               '-listen', '127.0.0.1', '-nopw', '-noxdamage', '-quiet'])
        wait_until(vnc_ready, 'the VNC server')
        start(['websockify', '--web', '/usr/share/novnc',
               '6080', '127.0.0.1:5900'])
        start(['ros2', 'run', 'cg', 'maze', '--map', os.environ.get('CG_MAP', '1.csv')])
        print('Labirinto: http://localhost:6080/vnc.html?autoconnect=1&resize=scale', flush=True)
        while not stopping:
            ensure_alive()
            time.sleep(0.2)
    except InterruptedError:
        pass
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        print(str(error), file=sys.stderr, flush=True)
        exit_code = 1
    finally:
        # Ask every child to stop before waiting, then kill only unresponsive ones.
        for process in reversed(processes):
            if process.poll() is None:
                process.terminate()
        deadline = time.monotonic() + 8
        for process in reversed(processes):
            try:
                process.wait(timeout=max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())
