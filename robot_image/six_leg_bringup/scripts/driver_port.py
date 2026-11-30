#!/usr/bin/env python3
"""One driver process for one device, kept running, and stoppable for a tool: bringup.launch.py starts
one per LiDAR (node lidar_port, ydlidar_ros2_driver), one per camera (node camera_port,
realsense2_camera) and one per ToF (node tof_port, a010_node.py), in the device's namespace.

    ros2 run six_leg_bringup driver_port.py --ros-args -r __node:=lidar_port -r __ns:=/lidar_up \
        -p command:="['<driver>', '--ros-args', ...]" -p lock:=/dev/six_leg/lidar_up

command: the driver and its arguments, run as a child process; it restarts 2 s after it exits.
start_delay: s to wait before starting it the first time. The two D455 share a USB controller (an
ASMedia one on PN54) that has hung when both drivers started at once; the launch staggers them.
watch: a topic (relative to the namespace) the driver publishes once it is up, of watch_type: if
none comes in watch_timeout s after the driver starts, it is stuck starting and is restarted. Only
while it starts: after the first one the subscription goes, and a driver that stops publishing
later is left alone (realsense2_camera reconnects to its camera by itself). realsense2_camera stays
up, publishing nothing, when its camera doesn't answer while it starts (the ASMedia controller
again: "set_xu ... Connection timed out"), so the launch watches color/camera_info for the cameras.
Empty: not watched.
lock: a serial port to hold an exclusive flock on while the driver runs, taken before it starts.
YDLidar-SDK opens its port without any lock, so another program could open it too and each would get
part of the bytes; this is the same lock as hw_transport::SerialPort and pyserial's exclusive=True
(tmini.py, tmini_ui.py). When that port goes away (unplugged) the driver is stopped, and started
again once the port is back: the LiDAR lost power, so it is back at its default 6 Hz until the
driver's start sets the frequency. Empty (the cameras): no lock; librealsense keeps a camera to the
one program that has it, and realsense2_camera waits for its camera and reconnects by itself.

Services (std_srvs/Trigger), for `devices` (device_tui):
  ~/release  stop the driver (and let go of the port), for a tool: tmini_ui.py, realsense-viewer;
             nothing restarts it until take
  ~/take     (lock the port again and) start the driver; fails while another program has the port
~/state (std_msgs/String, transient local): running, released, busy (another program has the port;
retried every 2 s), missing (the port isn't there, e.g. unplugged; retried every 2 s).
"""
import fcntl
import os
import signal
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String
from std_srvs.srv import Trigger

RESTART_DELAY = 2.0     # s after the driver exits
RETRY = 2.0             # s between tries to lock a busy or missing port
STATE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class DriverPort(Node):
    def __init__(self):
        super().__init__('driver_port')
        self.command = [c for c in self.declare_parameter('command', ['']).value if c]
        self.port = self.declare_parameter('lock', '').value
        start_delay = float(self.declare_parameter('start_delay', 0.0).value)
        self.watch = self.declare_parameter('watch', '').value
        self.watch_type = get_message(self.declare_parameter('watch_type', 'sensor_msgs/msg/CameraInfo').value)
        self.watch_timeout = float(self.declare_parameter('watch_timeout', 30.0).value)
        if not self.command:
            raise RuntimeError('driver_port: the command parameter is required')
        self.label = self.port or f'{self.get_namespace()} ({os.path.basename(self.command[0])})'
        self.fd = None              # the locked port
        self.locked = None          # (st_rdev, st_ino) of what fd locks
        self.proc = None
        self.wanted = True          # false after release, until take
        self.next_try = 0.0
        self.next_start = time.monotonic() + start_delay
        self.state = None
        self.started = 0.0          # when the driver last started
        self.starting = False       # started, and nothing on watch yet
        self.sub = None             # on watch, while it starts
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
            self.get_logger().warning(f'{self.label}: {message}')
        else:
            self.get_logger().info(f'{self.label}: {message}')

    # ---------------- the lock
    def lock(self):
        """-> 'ok', 'busy' (another program holds the lock) or 'missing' (no port to open: unplugged,
        or going away: ENODEV, ENXIO, EIO). Without a port to lock: 'ok'."""
        if not self.port:
            return 'ok'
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
        if not self.port:
            return True
        try:
            st = os.stat(self.port)
        except OSError:
            return False
        return (st.st_rdev, st.st_ino) == self.locked

    # ---------------- the driver
    def start_driver(self):
        self.proc = subprocess.Popen(self.command, start_new_session=True)
        self.started = time.monotonic()
        if self.watch:
            self.starting = True
            if self.sub is None:
                self.sub = self.create_subscription(self.watch_type, self.watch, self.on_watch,
                                                    qos_profile_sensor_data)

    def on_watch(self, _msg):
        self.starting = False       # it's up: tick drops the subscription

    def stuck(self, now):
        """Whether the running driver is stuck starting: nothing on watch watch_timeout s after it started."""
        return (self.starting and self.proc is not None and self.proc.poll() is None and
                now - self.started > self.watch_timeout)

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
        if self.port and self.fd is not None and not self.lock_current():
            # unplugged, or plugged back in as a new device: start the driver over once it's there
            self.get_logger().warning(f'{self.label}: gone; the driver stops until it is back')
            self.stop_driver()
            self.unlock()
            self.next_try = 0.0
        if self.port and self.fd is None:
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
            self.get_logger().warning(f'{self.label}: the driver exited ({self.proc.returncode}); '
                                      f'restarting it in {RESTART_DELAY:g} s')
            self.proc = None
            self.next_start = now + RESTART_DELAY
        if self.sub is not None and not self.starting:
            self.destroy_subscription(self.sub)
            self.sub = None
        if self.stuck(now):
            self.get_logger().warning(f'{self.label}: nothing on {self.watch} {self.watch_timeout:g} s after the '
                                      f'driver started; restarting it in {RESTART_DELAY:g} s')
            self.stop_driver()
            self.next_start = time.monotonic() + RESTART_DELAY
        if self.proc is None and now >= self.next_start:
            self.start_driver()
        self.set_state('running', 'locked; driver running' if self.state in ('busy', 'missing') else None)

    # ---------------- services
    def on_release(self, _request, response):
        self.wanted = False
        self.stop_driver()
        self.unlock()
        self.set_state('released', 'released: driver stopped, device free (take starts it again)')
        response.success, response.message = True, f'{self.label} released'
        return response

    def on_take(self, _request, response):
        if self.wanted and self.proc is not None:
            response.success, response.message = True, f'{self.label}: already running'
            return response
        if self.fd is None:
            got = self.lock()
            if got != 'ok':
                response.success = False
                response.message = (f'{self.label}: another program has it (close tmini_ui.py first)'
                                    if got == 'busy' else f'{self.label}: not there')
                return response
        self.wanted = True
        self.next_start = 0.0
        self.start_driver()
        self.set_state('running', 'taken back; driver running')
        response.success, response.message = True, f'{self.label}: driver started'
        return response


def main():
    rclpy.init()
    node = DriverPort()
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
