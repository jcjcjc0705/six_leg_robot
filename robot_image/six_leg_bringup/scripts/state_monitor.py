#!/usr/bin/env python3
"""The stack's motors and sensors as diagnostics, for Foxglove (or rqt_robot_monitor).

    ros2 run six_leg_bringup state_monitor.py        (bringup.launch.py starts it with foxglove:=true)

Every `period` seconds it publishes diagnostic_msgs/DiagnosticArray on `diagnostics` (the stack's
namespace): one status per joint from dynamic_joint_states (every state interface the driver has:
position, velocity, effort or current, temperatures, error code, ...), one for the IMU from `imu`,
one per LiDAR (`scans`: its scan rate and how many beams returned), one per camera (`cameras`: its
depth and color rates and sizes, from their camera_info, not the images), one per ToF (`tofs`: its depth
rate and size, likewise), one per GPS (`gps`: its NavSatFix rate and whether it has a fix; no fix is
not a fault: indoors, or the one facing the floor), one for the six IR (`irs`: their Range rate and
distances), and one per ros2_control hardware component (controller_manager's list, every 2 s). Foxglove's
Diagnostics panels list them by name, coloured by level:
  ERROR  the driver reports a fault, a temperature is at or above temperature_error, the IMU
         sends NaN (its driver has no data), or a LiDAR's or the Arduino Mega's port is missing or held by
         another program
  WARN   a temperature is at or above temperature_warn, the IMU comes slower than imu_min_rate, a
         LiDAR scans slower than lidar_min_rate, a camera stream comes slower than camera_min_rate or a
         ToF slower than tof_min_rate, a GPS slower than gps_min_rate, the IR slower than ir_min_rate, or
         a LiDAR's, camera's, ToF's or the Mega's driver is released for a tool (driver_port.py)
  STALE  nothing new for stale_after seconds
A hardware component that isn't active for 3 s (it didn't start: a motor not answering, ...; or it
was set unconfigured on purpose) is an ERROR, and logged once with the commands to retry it.
Only reads; it never commands anything.
"""
import collections
import math
import time

import rclpy
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListHardwareComponents
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Imu, LaserScan, NavSatFix, NavSatStatus, Range
from std_msgs.msg import String

OK, WARN, ERROR, STALE = (DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR,
                          DiagnosticStatus.STALE)

# damiao_hardware's error interface: 0 when the motor is fine (disabled or enabled), else its ERR code.
DM_ERRORS = {0x2: 'motor-side encoder not recognized', 0x3: 'output-shaft encoder not recognized',
             0x5: 'encoder read error', 0x7: 'encoder read error', 0x8: 'overvoltage', 0x9: 'undervoltage',
             0xA: 'overcurrent', 0xB: 'MOS over-temperature', 0xC: 'coil over-temperature',
             0xD: 'communication loss', 0xE: 'overload'}
# oid_wheel_hardware's error interface: the drive's fault code, 0 = none.
OID_ERRORS = ['no fault', 'overvoltage', 'undervoltage', 'current above absolute maximum',
              'MOSFET over-temperature', 'MCU undervoltage', 'restarted by watchdog', 'SPI gate-driver error',
              'flash corrupted', 'phase U current-sensor offset too large',
              'phase V current-sensor offset too large', 'phase W current-sensor offset too large',
              'unbalanced phase currents', 'motor config in flash corrupted',
              'application config in flash corrupted', 'CANopen heartbeat error', 'stall',
              'lost speed control', 'following error too large', 'encoder Z signal not found']
KEY_ORDER = ['position', 'velocity', 'effort', 'current', 'voltage', 'temperature', 'temperature_driver',
             'error']
UNITS = {'position': 'rad', 'velocity': 'rad/s', 'effort': 'N·m', 'current': 'A', 'voltage': 'V',
         'temperature': '°C', 'temperature_driver': '°C'}


def error_text(code: int, interfaces) -> str:
    if 'voltage' in interfaces:      # the OID wheel drive reports its bus voltage; the DM motors don't
        return OID_ERRORS[code] if 0 <= code < len(OID_ERRORS) else f'fault {code}'
    return DM_ERRORS.get(code, f'error 0x{code:X}')


def rpy(q):
    """Roll, pitch, yaw (rad) of a quaternion message."""
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class StateMonitor(Node):
    def __init__(self):
        super().__init__('state_monitor')
        self.period = self.declare_parameter('period', 0.5).value
        self.stale_after = self.declare_parameter('stale_after', 0.5).value
        self.temp_warn = self.declare_parameter('temperature_warn', 50.0).value
        self.temp_error = self.declare_parameter('temperature_error', 60.0).value
        self.imu_min_rate = self.declare_parameter('imu_min_rate', 50.0).value
        # the order to list the joints in (bringup: limb by limb, J1-J4, then wheels and grippers)
        order = self.declare_parameter('joints', ['']).value
        self.rank = {name: i for i, name in enumerate(n for n in order if n)}
        self.joints = {}                 # name -> (receive time, {interface: value}), in first-seen order
        self.imu = None                  # (receive time, Imu)
        self.imu_times = collections.deque(maxlen=400)
        self.create_subscription(DynamicJointState, 'dynamic_joint_states', self.on_joints,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, 'imu', self.on_imu, qos_profile_sensor_data)
        self.lidar_min_rate = self.declare_parameter('lidar_min_rate', 5.0).value
        self.scans = {}               # topic -> [receive times, last scan]
        self.ports = {}               # scan topic -> its lidar_port's state (scripts/driver_port.py)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in [t for t in self.declare_parameter('scans', ['']).value if t]:
            self.scans[topic] = [collections.deque(maxlen=60), None]
            self.create_subscription(LaserScan, topic, lambda m, t=topic: self.on_scan(t, m),
                                     qos_profile_sensor_data)
            self.create_subscription(String, topic.rsplit('/', 1)[0] + '/lidar_port/state',
                                     lambda m, t=topic: self.ports.__setitem__(t, m.data), latched)
        self.setup_cameras(latched)
        self.setup_mega(latched)
        self.pub = self.create_publisher(DiagnosticArray, 'diagnostics', 10)
        self.create_timer(self.period, self.publish)
        # name -> [state label, since (monotonic), reported]
        self.hardware = {}
        self.hw_client = self.create_client(ListHardwareComponents, 'controller_manager/list_hardware_components')
        self.hw_pending = False
        self.create_timer(2.0, self.poll_hardware)

    def setup_cameras(self, latched):
        """The cameras' and ToFs' entries: namespace -> {'streams', 'min_rate', <stream>: [times, (w, h)],
        'port': driver_port's state}."""
        camera_min = self.declare_parameter('camera_min_rate', 20.0).value
        tof_min = self.declare_parameter('tof_min_rate', 8.0).value
        self.cameras = {}
        for param, streams, port_node, min_rate in (('cameras', ('depth', 'color'), 'camera_port', camera_min),
                                                    ('tofs', ('depth',), 'tof_port', tof_min)):
            for ns in [c for c in self.declare_parameter(param, ['']).value if c]:
                cam = self.cameras[ns] = {'port': 'running', 'streams': streams, 'min_rate': min_rate}
                for stream in streams:
                    cam[stream] = [collections.deque(maxlen=120), None]
                    self.create_subscription(CameraInfo, f'{ns}/{stream}/camera_info',
                                             lambda m, e=cam[stream]: self.on_camera_info(e, m),
                                             qos_profile_sensor_data)
                self.create_subscription(String, f'{ns}/{port_node}/state',
                                         lambda m, c=cam: c.__setitem__('port', m.data), latched)

    def setup_mega(self, latched):
        """The Arduino Mega's entries: topic -> [receive times, last message] for each GPS (`gps`, NavSatFix)
        and IR (`irs`, Range), and its driver_port's state (`mega`: that node's namespace)."""
        self.gps_min_rate = self.declare_parameter('gps_min_rate', 3.0).value
        self.ir_min_rate = self.declare_parameter('ir_min_rate', 50.0).value
        self.mega_port = 'running'
        self.gps, self.irs = {}, {}
        for param, entries, msg_type, keep in (('gps', self.gps, NavSatFix, 30), ('irs', self.irs, Range, 400)):
            for topic in [t for t in self.declare_parameter(param, ['']).value if t]:
                entries[topic] = [collections.deque(maxlen=keep), None]
                self.create_subscription(msg_type, topic, lambda m, e=entries[topic]: self.on_message(e, m),
                                         qos_profile_sensor_data)
        mega = self.declare_parameter('mega', '').value
        if mega:
            self.create_subscription(String, f'{mega}/mega_port/state',
                                     lambda m: setattr(self, 'mega_port', m.data), latched)

    @staticmethod
    def on_message(entry, msg):
        entry[0].append(time.monotonic())
        entry[1] = msg

    def mega_problem(self):
        """The Mega's driver as (level, message) while it isn't running, else None."""
        return {'released': (WARN, 'driver released for a tool (devices: a takes it back)'),
                'busy': (ERROR, 'another program has the port'),
                'missing': (ERROR, 'port not there (unplugged?)')}.get(self.mega_port)

    def gps_status(self, topic, times, msg, now):
        name = topic.strip('/').split('/')[-2]            # /gps_up/fix -> gps_up
        s = DiagnosticStatus(name=name, hardware_id=name)
        rate = sum(1 for t in times if t > now - 2.0) / 2.0
        age = now - times[-1] if times else float('inf')
        fix = msg is not None and msg.status.status >= NavSatStatus.STATUS_FIX
        problem = self.mega_problem()
        if problem:
            s.level, s.message = problem
        elif age > 2.0:
            s.level, s.message = STALE, 'nothing yet' if msg is None else f'nothing for {age:.1f} s'
        elif rate < self.gps_min_rate:
            s.level, s.message = WARN, f'{rate:.1f} Hz, below {self.gps_min_rate:.0f}'
        else:
            s.level = OK
            s.message = f'{rate:.1f} Hz  ' + (f'fix ±{math.sqrt(msg.position_covariance[0]):.1f} m' if fix else 'no fix')
        s.values = [KeyValue(key='driver', value=self.mega_port), KeyValue(key='rate (Hz)', value=f'{rate:.1f}'),
                    KeyValue(key='age (s)', value=f'{age:.3f}' if times else '-')]
        if fix:
            s.values += [KeyValue(key='latitude longitude (deg)', value=f'{msg.latitude:.7f} {msg.longitude:.7f}'),
                         KeyValue(key='altitude (m)', value=f'{msg.altitude:.1f}'),
                         KeyValue(key='horizontal accuracy (m)', value=f'{math.sqrt(msg.position_covariance[0]):.1f}')]
        return s

    def ir_status(self, now):
        s = DiagnosticStatus(name='ir', hardware_id='arduino_mega')
        rates, ages, parts = [], [], []
        for topic, (times, msg) in self.irs.items():
            name = topic.strip('/').split('/')[-2]        # /ir_lf/range -> ir_lf
            rates.append(sum(1 for t in times if t > now - 1.0))
            ages.append(now - times[-1] if times else float('inf'))
            text = ('-' if msg is None else 'far' if msg.range == float('inf') else
                    'near' if msg.range == float('-inf') else f'{msg.range:.2f} m')
            parts.append(f'{name[3:]} {text}')
            s.values.append(KeyValue(key=name, value=text))
        problem = self.mega_problem()
        if problem:
            s.level, s.message = problem
        elif max(ages) > 1.0:
            s.level, s.message = STALE, 'nothing yet' if min(ages) == float('inf') else f'nothing for {max(ages):.1f} s'
        elif min(rates) < self.ir_min_rate:
            s.level, s.message = WARN, f'{min(rates)} Hz, below {self.ir_min_rate:.0f}'
        else:
            s.level, s.message = OK, f'{min(rates)} Hz  ' + '  '.join(parts)
        s.values = [KeyValue(key='driver', value=self.mega_port), KeyValue(key='rate (Hz)', value=str(min(rates)))] + s.values
        return s

    @staticmethod
    def on_camera_info(entry, msg):
        entry[0].append(time.monotonic())
        entry[1] = (msg.width, msg.height)

    def camera_status(self, ns, cam, now):
        name = ns.strip('/').rsplit('/', 1)[-1]
        s = DiagnosticStatus(name=name, hardware_id=name)
        rates, ages, parts = {}, {}, []
        for stream in cam['streams']:
            times, size = cam[stream]
            rates[stream] = sum(1 for t in times if t > now - 2.0) / 2.0
            ages[stream] = now - times[-1] if times else float('inf')
            if size:
                parts.append(f'{stream} {rates[stream]:.1f} Hz {size[0]}x{size[1]}')
        if cam['port'] == 'released':
            s.level, s.message = WARN, 'driver released for a tool (devices: a takes it back)'
        elif min(ages.values()) > 1.0:
            s.level = STALE
            s.message = ('no images yet (camera not found yet?)' if not parts else
                         f'no images for {min(ages.values()):.1f} s')
        elif min(rates.values()) < cam['min_rate']:
            slow = min(rates, key=rates.get)
            s.level, s.message = WARN, f'{slow} {rates[slow]:.1f} Hz, below {cam["min_rate"]:.0f}  ' + '  '.join(parts)
        else:
            s.level, s.message = OK, '  '.join(parts)
        s.values = [KeyValue(key='driver', value=cam['port'])] + [
            KeyValue(key=f'{stream} (Hz)', value=f'{rates[stream]:.1f}') for stream in rates]
        return s

    def on_joints(self, msg: DynamicJointState):
        now = time.monotonic()
        for name, iv in zip(msg.joint_names, msg.interface_values):
            if self.rank and name not in self.rank:
                continue        # a sensor (the IMU's interfaces come here too), not a joint
            self.joints[name] = (now, dict(zip(iv.interface_names, iv.values)))

    def on_imu(self, msg: Imu):
        now = time.monotonic()
        self.imu = (now, msg)
        self.imu_times.append(now)

    def poll_hardware(self):
        if self.hw_pending or not self.hw_client.service_is_ready():
            return
        self.hw_pending = True
        self.hw_client.call_async(ListHardwareComponents.Request()).add_done_callback(self.on_hardware)

    def on_hardware(self, future):
        self.hw_pending = False
        try:
            components = future.result().component
        except Exception:      # noqa: BLE001: controller_manager going away
            return
        now = time.monotonic()
        for c in components:
            entry = self.hardware.get(c.name)
            if entry is None or entry[0] != c.state.label:
                if entry is not None and c.state.label == 'active':
                    self.get_logger().info(f'hardware {c.name}: active again')
                self.hardware[c.name] = entry = [c.state.label, now, False]
            if entry[0] != 'active' and not entry[2] and now - entry[1] >= 3.0:
                entry[2] = True
                self.get_logger().error(
                    f'hardware {c.name}: {entry[0]}, its controllers inactive (see the errors above). Once '
                    f'fixed: ros2 control set_hardware_component_state {c.name} active, then '
                    'ros2 control switch_controllers --activate <its controllers> (ros2 control list_controllers)')

    def hardware_status(self, name, label, since, now):
        s = DiagnosticStatus(name=f'hardware {name}', hardware_id=name)
        if label == 'active':
            s.level, s.message = OK, 'active'
        elif now - since < 3.0:
            s.level, s.message = WARN, f'{label} (starting)'
        else:
            s.level = ERROR
            s.message = f'{label}: retry with ros2 control set_hardware_component_state {name} active'
        s.values = [KeyValue(key='state', value=label), KeyValue(key='for (s)', value=f'{now - since:.0f}')]
        return s

    def on_scan(self, topic, msg):
        entry = self.scans[topic]
        entry[0].append(time.monotonic())
        entry[1] = msg

    def scan_status(self, topic, times, msg, now):
        name = topic.strip('/').rsplit('/', 1)[0]          # /lidar_up/scan -> lidar_up
        s = DiagnosticStatus(name=name, hardware_id=name)
        rate = sum(1 for t in times if t > now - 2.0) / 2.0
        age = now - times[-1] if times else float('inf')
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max] if msg else []
        port = self.ports.get(topic, 'running')
        if port == 'released':
            s.level, s.message = WARN, 'port released for a tool (devices: a takes it back)'
        elif port == 'busy':
            s.level, s.message = ERROR, 'another program has the port'
        elif port == 'missing':
            s.level, s.message = ERROR, 'port not there (unplugged?)'
        elif age > 1.0:
            s.level, s.message = STALE, 'no scan yet' if msg is None else f'no scan for {age:.1f} s'
        elif rate < self.lidar_min_rate:
            s.level, s.message = WARN, f'{rate:.1f} Hz, below {self.lidar_min_rate:.0f}'
        else:
            s.level = OK
            s.message = f'{rate:.1f} Hz  {len(valid)}/{len(msg.ranges)} beams' + (
                f'  {min(valid):.2f}-{max(valid):.2f} m' if valid else '')
        s.values = [KeyValue(key='port', value=port),
                    KeyValue(key='rate (Hz)', value=f'{rate:.1f}'),
                    KeyValue(key='age (s)', value=f'{age:.3f}' if times else '-')]
        if msg is not None:
            s.values += [KeyValue(key='beams', value=str(len(msg.ranges))),
                         KeyValue(key='returned', value=str(len(valid))),
                         KeyValue(key='nearest (m)', value=f'{min(valid):.3f}' if valid else '-'),
                         KeyValue(key='frame', value=msg.header.frame_id)]
        return s

    def joint_status(self, name, stamp, values, now):
        s = DiagnosticStatus(name=f'motor {name}', hardware_id=name)
        problems, level = [], OK
        code = values.get('error')
        if code is not None and not math.isnan(code) and code != 0:
            level = ERROR
            problems.append(error_text(int(code), values))
        for key in ('temperature', 'temperature_driver'):
            t = values.get(key)
            if t is None or math.isnan(t):
                continue
            if t >= self.temp_error:
                level = ERROR
                problems.append(f'{key} {t:.0f} °C')
            elif t >= self.temp_warn:
                level = max(level, WARN)
                problems.append(f'{key} {t:.0f} °C')
        age = now - stamp
        if age > self.stale_after:
            level = STALE
            problems.insert(0, f'no state for {age:.1f} s')
        s.level = level
        parts = []
        for key in ('position', 'effort', 'current', 'temperature'):
            if key in values:
                v = values[key]
                parts.append(f'{math.degrees(v):+.1f}°' if key == 'position' else
                             f'{v:.0f} °C' if key == 'temperature' else f'{v:+.2f} {UNITS[key]}')
        s.message = '; '.join(problems) if problems else '  '.join(parts) or 'OK'
        keys = sorted(values, key=lambda k: (KEY_ORDER.index(k) if k in KEY_ORDER else len(KEY_ORDER), k))
        for key in keys:
            v = values[key]
            text = 'nan' if math.isnan(v) else (
                f'{int(v)}' + (f' ({error_text(int(v), values)})' if v else '') if key == 'error' else f'{v:.4f}')
            s.values.append(KeyValue(key=f'{key} ({UNITS[key]})' if key in UNITS else key, value=text))
            if key == 'position' and not math.isnan(v):
                s.values.append(KeyValue(key='position (deg)', value=f'{math.degrees(v):.2f}'))
        s.values.append(KeyValue(key='age (s)', value=f'{age:.3f}'))
        return s

    def imu_status(self, now):
        s = DiagnosticStatus(name='imu', hardware_id='imu')
        stamp, msg = self.imu
        rate = sum(1 for t in self.imu_times if t > now - 1.0) / 1.0
        a, g = msg.linear_acceleration, msg.angular_velocity
        values = [a.x, a.y, a.z, g.x, g.y, g.z, msg.orientation.w]
        age = now - stamp
        if age > self.stale_after:
            s.level, s.message = STALE, f'no IMU message for {age:.1f} s'
        elif any(math.isnan(v) for v in values):
            s.level, s.message = ERROR, 'NaN: the driver has no data from the IMU'
        elif rate < self.imu_min_rate:
            s.level, s.message = WARN, f'{rate:.0f} Hz, below {self.imu_min_rate:.0f}'
        else:
            roll, pitch, yaw = (math.degrees(x) for x in rpy(msg.orientation))
            s.level, s.message = OK, f'{rate:.0f} Hz  roll {roll:+.1f}°  pitch {pitch:+.1f}°'
        kv = [('rate (Hz)', f'{rate:.1f}'), ('age (s)', f'{age:.3f}'),
              ('angular velocity (rad/s)', f'{g.x:+.4f} {g.y:+.4f} {g.z:+.4f}'),
              ('linear acceleration (m/s^2)', f'{a.x:+.3f} {a.y:+.3f} {a.z:+.3f}'),
              ('|a| (m/s^2)', f'{math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z):.3f}')]
        if not any(math.isnan(v) for v in values):
            kv.append(('roll pitch yaw (deg)', ' '.join(f'{math.degrees(x):+.2f}' for x in rpy(msg.orientation))))
        s.values = [KeyValue(key=k, value=v) for k, v in kv]
        return s

    def publish(self):
        now = time.monotonic()
        out = DiagnosticArray()
        out.header.stamp = self.get_clock().now().to_msg()
        names = sorted(self.joints, key=lambda n: (self.rank.get(n, len(self.rank)), n))
        out.status = [self.joint_status(n, *self.joints[n], now) for n in names]
        if self.imu is not None:
            out.status.append(self.imu_status(now))
        out.status += [self.scan_status(t, times, msg, now) for t, (times, msg) in self.scans.items()]
        out.status += [self.camera_status(ns, cam, now) for ns, cam in self.cameras.items()]
        out.status += [self.gps_status(t, times, msg, now) for t, (times, msg) in self.gps.items()]
        if self.irs:
            out.status.append(self.ir_status(now))
        out.status += [self.hardware_status(n, label, since, now)
                       for n, (label, since, _) in sorted(self.hardware.items())]
        if out.status:
            self.pub.publish(out)


def main():
    rclpy.init()
    node = StateMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
