#!/usr/bin/env python3
"""One LiDAR's driver, with its serial port held for it (bringup.launch.py starts one per LiDAR).

    ros2 run six_leg_bringup lidar_port.py --ros-args -r __ns:=/lidar_up -p port:=/dev/six_leg/lidar_up \\
        -p frame_id:=lidar_up -p params_files:="['.../tmini_plus.yaml', '.../lidar_up.yaml']"

YDLidar-SDK opens the port without any lock, so another program could open it too and each would
get part of the bytes. This node takes an exclusive flock on the port first (the same lock as
hw_transport::SerialPort and pyserial's exclusive=True: tmini.py, tmini_ui.py), then starts
ydlidar_ros2_driver_node as node ydlidar in this namespace (params_files in order, later ones win,
then port and frame_id), and keeps the lock while it runs. The driver restarts 2 s after it exits.
When the port goes away (unplugged) the driver is stopped, and started again once the port is back:
the LiDAR lost power, so it is back at its default 6 Hz until the driver's start sets the frequency.

Services (std_srvs/Trigger), for `devices` (device_tui):
  ~/release  stop the driver and let go of the port, for tmini_ui.py; nothing retries until take
  ~/take     lock the port again and start the driver; fails while another program has the port
~/state (std_msgs/String, transient local): running, released, busy (another program has the port;
retried every 2 s), missing (the port isn't there, e.g. unplugged; retried every 2 s).
"""
import fcntl
import os
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

RESTART_DELAY = 2.0     # s after the driver exits
RETRY = 2.0             # s between tries to lock a busy or missing port
STATE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class LidarPort(Node):
    def __init__(self):
        super().__init__('lidar_port')
        self.port = self.declare_parameter('port', '').value
        self.frame_id = self.declare_parameter('frame_id', '').value
        self.params_files = [p for p in self.declare_parameter('params_files', ['']).value if p]
        if not self.port:
            raise RuntimeError('lidar_port: the port parameter is required')
        self.exe = os.path.join(get_package_prefix('ydlidar_ros2_driver'), 'lib', 'ydlidar_ros2_driver',
                                'ydlidar_ros2_driver_node')
        self.fd = None              # the locked port
        self.locked = None          # (st_rdev, st_ino) of what fd locks
        self.proc = None
        self.wanted = True          # false after release, until take
        self.next_try = 0.0
        self.next_start = 0.0
        self.state = None
        self.pub = self.create_publisher(String, '~/state', STATE_QOS)
        self.create_service(Trigger, '~/release', self.on_release)
        self.create_service(Trigger, '~/take', self.on_take)
        self.create_timer(0.5, self.tick)
        self.tick()

    def set_state(self, state, message=None, warn=False):
        if state == self.state:
            return
        self.state = state
        self.pub.publish(String(data=state))
        if not message:
            return
        if warn:        # one severity per call site: rclpy refuses to change it between calls
            self.get_logger().warning(f'{self.port}: {message}')
        else:
            self.get_logger().info(f'{self.port}: {message}')

    # ---------------- the lock
    def lock(self):
        """-> 'ok', 'busy' (another program holds the lock) or 'missing' (no port to open: unplugged,
        or going away: ENODEV, ENXIO, EIO)."""
        try:
            fd = os.open(self.port, os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
        except OSError:
            return 'missing'
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(fd)
            return 'busy'
        st = os.fstat(fd)
        self.fd, self.locked = fd, (st.st_rdev, st.st_ino)
        return 'ok'

    def unlock(self):
        if self.fd is not None:
            os.close(self.fd)
        self.fd = self.locked = None

    def lock_current(self):
        """Whether the lock is still on what the port names (not after an unplug, or a replug that
        made a new device node)."""
        try:
            st = os.stat(self.port)
        except OSError:
            return False
        return (st.st_rdev, st.st_ino) == self.locked

    # ---------------- the driver
    def start_driver(self):
        cmd = [self.exe, '--ros-args', '-r', '__node:=ydlidar', '-r', f'__ns:={self.get_namespace()}']
        for f in self.params_files:
            cmd += ['--params-file', f]
        cmd += ['-p', f'port:={self.port}', '-p', f'frame_id:={self.frame_id}']
        self.proc = subprocess.Popen(cmd, start_new_session=True)

    def stop_driver(self):
        proc, self.proc = self.proc, None
        if proc is None or proc.poll() is not None:
            return
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()

    def tick(self):
        if not self.wanted:
            return
        now = time.monotonic()
        if self.fd is not None and not self.lock_current():
            # unplugged, or plugged back in as a new device: start the driver over once it's there
            self.get_logger().warning(f'{self.port}: gone; the driver stops until it is back')
            self.stop_driver()
            self.unlock()
            self.next_try = 0.0
        if self.fd is None:
            if now < self.next_try:
                return
            got = self.lock()
            if got != 'ok':
                self.next_try = now + RETRY
                if got == 'busy' and self.proc is not None:
                    self.stop_driver()          # replugged and taken by someone else: don't share it
                self.set_state(got, 'another program has the port (tmini_ui.py?); retrying' if got == 'busy'
                               else 'not there (unplugged?); retrying', warn=True)
                return
        if self.proc is not None and self.proc.poll() is not None:
            self.get_logger().warning(f'{self.port}: the driver exited ({self.proc.returncode}); '
                                      f'restarting it in {RESTART_DELAY:g} s')
            self.proc = None
            self.next_start = now + RESTART_DELAY
        if self.proc is None and now >= self.next_start:
            self.start_driver()
        self.set_state('running', 'locked; driver running' if self.state in ('busy', 'missing') else None)

    # ---------------- services
    def on_release(self, _request, response):
        self.wanted = False
        self.stop_driver()
        self.unlock()
        self.set_state('released', 'released: driver stopped, port free (take starts it again)')
        response.success, response.message = True, f'{self.port} released'
        return response

    def on_take(self, _request, response):
        if self.wanted and self.proc is not None:
            response.success, response.message = True, f'{self.port}: already running'
            return response
        if self.fd is None:
            got = self.lock()
            if got != 'ok':
                response.success = False
                response.message = (f'{self.port}: another program has it (close tmini_ui.py first)'
                                    if got == 'busy' else f'{self.port}: not there')
                return response
        self.wanted = True
        self.next_start = 0.0
        self.start_driver()
        self.set_state('running', 'taken back; driver running')
        response.success, response.message = True, f'{self.port}: driver started'
        return response


def main():
    rclpy.init()
    node = LidarPort()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_driver()
        node.unlock()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
