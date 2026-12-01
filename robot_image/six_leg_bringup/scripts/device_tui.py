#!/usr/bin/env python3
"""Every device of a robot stack, and its state, through controller_manager.

    devices                                     in the stack's shell (docker/scripts/robot.sh, sim.sh)
    ros2 run six_leg_bringup device_tui [--ns /sim] [--once]
    docker/scripts/robot.sh devices             from the host: the same, in the running stack's container

The stack is the container's own (SIX_LEG_NAMESPACE, set by its compose file: / or /sim) unless --ns.

One row per ros2_control hardware component (a limb's DM motors, its wheel or gripper, the IMU, or the
simulator's): its port and whether it is plugged in (from robot_description), its lifecycle state,
and the controllers that use it with theirs. Then the LiDARs, cameras, ToFs and the Arduino Mega, whose
drivers are nodes, not ros2_control (each lidar_port, camera_port, tof_port or mega_port in this stack's
namespace, driver_port.py: its state, and the rate of its scan, color image or depth image). The Mega is a
row for the board (its port, and all its sensors' messages) and one for each sensor wired to it, as many as
config/mega_hub.yaml has (its own rate, a GPS's fix), like a limb's DM motors and its gripper on one adapter:
one driver, one port, so r and a act on them all. Below, the named ports (/dev/six_leg/*) this stack doesn't
use. A stack of LiDARs and cameras alone has no controller_manager (its robot_description has no ros2_control
block): only their rows.

Keys:
  up/down  select a device
  a        start it, and the other devices on its port that aren't running: each component to
           active, then its controllers (joint_state_broadcaster is restarted so it publishes their
           joints). Retries a device that didn't start.
  d        stop it alone: its controllers first, then the component to inactive (the port stays held).
  r        release its port, for dm_tui.py, oid_tui.py, gripper_tui.py or cmp10a_ui.py: every device
           on that adapter (a limb's DM motors and its wheel or gripper share one, and it closes only
           when the last lets go): their controllers, then each component to unconfigured. a takes
           them back.
  On a LiDAR: a starts its scan (the driver's start_scan), or after r takes the port back and starts
  the driver; d stops the scan (stop_scan: the motor stops too, the port stays held); r stops the
  driver and lets go of the port, for tmini_ui.py.
  On a camera, ToF or the Mega: r stops its driver, so realsense-viewer, rs-* tools, a010.py,
  a010_ui.py, mega_ui.py, gps_ui.py, ir_ui.py or hub.py can open it; a starts it again. On the Mega
  or one of its sensors, r and a take the board and all its sensors (r asks first).
  q        quit
Starting a DM limb enables its motors (zero gains until a controller commands); stopping or
releasing it disables them, so a loaded joint drops: both ask first. Starting any device while a DM
limb is active asks too: controller_manager's loop waits while a device starts (the IMU about 20 ms,
a gripper that doesn't answer about 110 ms, a DM limb longer), and an active DM limb that gets no
feedback for 1 s stops with an error and disables its motors.
"""
import argparse
import curses
import glob
import os
import threading
import time
import xml.etree.ElementTree as ET

import collections

import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SetHardwareComponentState, \
    SwitchController
from lifecycle_msgs.msg import State
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CameraInfo, LaserScan, NavSatFix
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Empty, Trigger

# driver_port.py's node names -> the kind of device, the topic to count, its type
DRIVERS = {'lidar_port': ('LiDAR', 'scan', LaserScan), 'camera_port': ('camera', 'color/camera_info', CameraInfo),
           'tof_port': ('ToF', 'depth/camera_info', CameraInfo),
           'mega_port': ('board', None, None)}     # its rate: its sensors' together
MEGA_CONFIG = 'mega_hub.yaml'       # in this package's config/: what is wired to the Mega


def mega_sensors(path=None):
    """The Mega's sensor rows, as many as config/mega_hub.yaml's devices: (name, kind, topic ({own}: the stack's
    namespace, {ns}: the driver's), its type, what it counts); a plugin this doesn't know: a row without a rate."""
    import yaml
    if path is None:
        try:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('six_leg_bringup'), 'config', MEGA_CONFIG)
        except Exception:       # noqa: BLE001: not installed: beside this file in the repo
            path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', MEGA_CONFIG)
    try:
        with open(path) as f:
            params = yaml.safe_load(f)['/**']['ros__parameters']
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        return []
    rows = []
    for name in params.get('devices') or []:
        device = params.get(name) or {}
        plugin = os.path.basename(str(device.get('plugin', '')))
        if plugin == 'hub_gps.py':
            topic = device.get('topic', f'{name}/fix')
            rows.append((name, 'GPS', topic if topic.startswith('/') else '{own}/' + topic, NavSatFix, 'fix'))
        elif plugin == 'hub_ir.py':
            rows.append((name, f'IR x{len(device.get("analog") or [])}', '{ns}/' + name + '/voltages',
                         Float32MultiArray, 'readings'))
        else:
            rows.append((name, plugin.removesuffix('.py') or 'sensor', None, None, ''))
    return rows
STATE_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
KINDS = [('damiao', 'DM motors'), ('oid_wheel', 'wheel'), ('wheeltec_gripper', 'gripper'),
         ('cmp10a', 'IMU'), ('IsaacSimImu', 'Isaac IMU'), ('isaac_sim', 'Isaac'), ('mock', 'mock')]
BROADCASTER = 'joint_state_broadcaster'     # every joint: restarted, never "one device's"
STATES = {'active': State.PRIMARY_STATE_ACTIVE, 'inactive': State.PRIMARY_STATE_INACTIVE,
          'unconfigured': State.PRIMARY_STATE_UNCONFIGURED}


def kind_of(plugin):
    return next((k for key, k in KINDS if key in plugin), plugin.split('/')[0])


def ports_of(urdf):
    """robot_description -> {component name: its port param}."""
    out = {}
    try:
        root = ET.fromstring(urdf)
    except ET.ParseError:
        return out
    for rc in root.iter('ros2_control'):
        for p in rc.iter('param'):
            if p.get('name') == 'port':
                out[rc.get('name')] = (p.text or '').strip()
    return out


def controllers_of(component, controllers):
    """The controllers (but the joint_state_broadcaster) that use any of the component's interfaces."""
    mine = {i.name for i in component.command_interfaces} | {i.name for i in component.state_interfaces}
    return [c for c in controllers if c.name != BROADCASTER and
            mine & set(list(c.required_command_interfaces) + list(c.required_state_interfaces) +
                       list(c.claimed_interfaces))]


class DeviceTui(Node):
    def __init__(self, namespace='/'):
        super().__init__('device_tui', namespace=namespace)
        cm = 'controller_manager'
        self.list_hw = self.create_client(ListHardwareComponents, f'{cm}/list_hardware_components')
        self.list_ctrl = self.create_client(ListControllers, f'{cm}/list_controllers')
        self.set_hw = self.create_client(SetHardwareComponentState, f'{cm}/set_hardware_component_state')
        self.switch = self.create_client(SwitchController, f'{cm}/switch_controller')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self.on_description, qos)
        self.ports = {}
        self.has_cm = None           # from robot_description: whether it has a ros2_control block
        self.drivers = {}            # LiDAR or camera name -> {'ns', 'kind', 'node', 'times', 'subs', 'state', 'alive'}
        self.mega_sensors = mega_sensors()      # the Mega's sensor rows, from config/mega_hub.yaml
        self.components, self.controllers = [], []
        self.updated = 0.0
        self.selected = 0
        self.message = 'watching'
        self.pending = None          # (question, action) waiting for y
        self.busy = False
        self.lock = threading.Lock()

    def on_description(self, msg):
        self.ports = ports_of(msg.data)
        try:
            self.has_cm = ET.fromstring(msg.data).find('ros2_control') is not None
        except ET.ParseError:
            self.has_cm = True

    # ---------------- controller_manager
    def call(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{client.srv_name} not found: is the robot stack running in '
                               f'namespace {self.get_namespace()}?')
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                raise RuntimeError(f'{client.srv_name}: no answer')
            time.sleep(0.01)
        return future.result()

    def controller_manager(self, timeout=10.0):
        """Whether this stack has one; waits for it unless robot_description says there is none."""
        end = time.monotonic() + timeout
        while not self.list_hw.service_is_ready():
            if self.has_cm is False:
                return False
            if time.monotonic() > end:
                raise RuntimeError(f'{self.list_hw.srv_name} not found: is the robot stack running in '
                                   f'namespace {self.get_namespace()}?')
            time.sleep(0.05)
        return True

    def refresh(self):
        cm = self.controller_manager()
        hw = self.call(self.list_hw, ListHardwareComponents.Request()).component if cm else []
        ctrl = self.call(self.list_ctrl, ListControllers.Request()).controller if cm else []
        own = self.get_namespace().rstrip('/')
        found = {ns.rsplit('/', 1)[-1]: (ns, node) for node, ns in self.get_node_names_and_namespaces()
                 if node in DRIVERS and ns.rsplit('/', 1)[0] == own}
        with self.lock:
            for name, (ns, node) in found.items():
                kind, topic, msg_type = DRIVERS[node]
                rows = [(name, kind, f'{ns}/{topic}' if topic else None, msg_type, kind)]
                if node == 'mega_port':                 # and a row for each of its sensors
                    rows += [(row, k, t.format(own=own, ns=ns) if t else None, mt, what)
                             for row, k, t, mt, what in self.mega_sensors]
                for row, k, path, mt, what in rows:
                    if row in self.drivers:
                        continue
                    times = collections.deque(maxlen=200)
                    entry = {'ns': ns, 'kind': k, 'node': node, 'times': times, 'state': '?', 'board': name,
                             'what': what, 'last': None}

                    def on_msg(m, d=entry):
                        d['times'].append(time.monotonic())
                        d['last'] = m
                    entry['subs'] = ([self.create_subscription(mt, path, on_msg, qos_profile_sensor_data)]
                                     if path else []) + [
                        self.create_subscription(String, f'{ns}/{node}/state',
                                                 lambda m, d=entry: d.update(state=m.data), STATE_QOS)]
                    self.drivers[row] = entry
            for name, entry in self.drivers.items():
                entry['alive'] = entry['board'] in found
            self.components = sorted(hw, key=lambda c: (kind_of(c.plugin_name) == 'IMU', c.name))
            self.controllers = list(ctrl)
            self.updated = time.monotonic()
            self.selected = min(self.selected, max(0, len(self.components) + len(self.drivers) - 1))

    def driver_names(self):
        """The driver rows in the order shown: LiDARs, cameras, ToFs, each board and its sensors (self.lock held)."""
        order = {'LiDAR': 0, 'camera': 1, 'ToF': 2}
        rows = [n for n, _, _, _, _ in self.mega_sensors]
        return sorted(self.drivers, key=lambda n: (order.get(self.drivers[n]['kind'], 3), self.drivers[n]['board'],
                                                   rows.index(n) + 1 if n in rows else 0, n))

    def board_row(self, name):
        """A board or one of its sensors (one driver, one port), not a device of its own."""
        d = self.drivers[name]
        return d['kind'] == 'board' or d['board'] != name

    def rate(self, name):
        if self.drivers[name]['kind'] == 'board':           # all its sensors' messages
            return sum(self.rate(n) for n in self.on_board(name) if n != name)
        now = time.monotonic()
        return sum(1 for t in self.drivers[name]['times'] if t > now - 2.0) / 2.0

    def scan(self, name, start):
        client = self.create_client(Empty, f'{self.drivers[name]["ns"]}/{"start_scan" if start else "stop_scan"}')
        try:
            self.call(client, Empty.Request(), timeout=10.0)
        finally:
            self.destroy_client(client)
        return f'{name}: scan {"started" if start else "stopped"}'

    def driver_port(self, name, take):
        """driver_port's take ((lock the port and) start the driver) or release."""
        d = self.drivers[name]
        client = self.create_client(Trigger, f'{d["ns"]}/{d["node"]}/{"take" if take else "release"}')
        try:
            result = self.call(client, Trigger.Request(), timeout=12.0)
        finally:
            self.destroy_client(client)
        if not result.success:
            raise RuntimeError(result.message)
        if d['kind'] == 'camera':
            return f'{name}: ' + ('driver started, images in a few s' if take else
                                  'driver stopped: realsense-viewer can open it now (a starts it again)')
        if self.board_row(name):
            rows = ', '.join(self.on_board(name))
            return f'{d["board"]} ({rows}): ' + (
                'driver started; the board restarts, data in about 2 s' if take else
                'driver stopped, port free: mega_ui.py, gps_ui.py, ir_ui.py or hub.py can open it now '
                '(a starts it again)')
        if d['kind'] == 'ToF':
            return f'{name}: ' + ('driver started, frames in 1-2 s' if take else
                                  'driver stopped, port free: a010_ui.py can open it now (a starts it again)')
        return f'{name}: ' + ('driver started, scanning in about 2 s' if take else
                              'port released: tmini_ui.py can open it now (a takes it back)')

    def on_board(self, name):
        """The rows that share name's board driver, in the order shown (takes self.lock)."""
        with self.lock:
            board = self.drivers[name]['board']
            return [n for n in self.driver_names() if self.drivers[n]['board'] == board]

    def set_state(self, name, label):
        req = SetHardwareComponentState.Request(name=name)
        req.target_state = State(id=STATES[label], label=label)
        reply = self.call(self.set_hw, req, timeout=20.0)
        if not reply.ok:
            raise RuntimeError(f'{name} did not go {label} (now {reply.state.label}): see the stack\'s log')

    def switch_controllers(self, activate=(), deactivate=()):
        if not activate and not deactivate:
            return
        req = SwitchController.Request(activate_controllers=list(activate), deactivate_controllers=list(deactivate),
                                       strictness=SwitchController.Request.BEST_EFFORT, activate_asap=True)
        req.timeout.sec = 5
        reply = self.call(self.switch, req)
        if not reply.ok:
            raise RuntimeError(f'switching controllers failed (activate {list(activate)}, deactivate {list(deactivate)})')

    # ---------------- actions
    def on_port(self, comp, comps):
        """comp and the other devices on its port: one adapter, held open while any of them is configured."""
        port = self.ports.get(comp.name)
        if not port:
            return [comp]
        real = os.path.realpath(port)
        return [comp] + [c for c in comps if c.name != comp.name and self.ports.get(c.name)
                         and os.path.realpath(self.ports[c.name]) == real]

    def start(self, targets):
        done, failed = [], []
        for comp in targets:
            try:
                ctrls = controllers_of(comp, self.controllers)
                self.set_state(comp.name, 'active')
                self.switch_controllers(activate=[c.name for c in ctrls if c.state != 'active'])
                done.append(comp.name)
            except RuntimeError as e:
                failed.append(f'{comp.name} ({e})')
        if done and any(c.name == BROADCASTER and c.state == 'active' for c in self.controllers):
            self.switch_controllers(deactivate=[BROADCASTER])    # picks up their joints again
            self.switch_controllers(activate=[BROADCASTER])
        message = (', '.join(done) + ' active') if done else 'nothing started'
        return message + ('; failed: ' + '; '.join(failed) if failed else '')

    def release(self, targets, port):
        for comp in targets:
            if comp.state.label != 'unconfigured':
                self.stop(comp, controllers_of(comp, self.controllers), 'unconfigured')
        names = ', '.join(c.name for c in targets)
        return (f'{port} released ({names}): free for its tool; a takes them back' if port
                else f'{names} released; a takes it back')

    def stop(self, comp, ctrls, label):
        self.switch_controllers(deactivate=[c.name for c in ctrls if c.state == 'active'])
        self.set_state(comp.name, label)
        return f'{comp.name}: {label}'

    def run_action(self, describe, fn):
        def work():
            try:
                self.message = fn()
            except Exception as e:      # noqa: BLE001: shown on the screen
                self.message = f'failed: {e}'
            finally:
                self.busy = False
                try:
                    self.refresh()
                except Exception:      # noqa: BLE001
                    pass
        self.busy = True
        self.message = describe + ' ...'
        threading.Thread(target=work, daemon=True).start()

    def key(self, ch):
        if self.pending:
            question, describe, fn = self.pending
            self.pending = None
            if ch in (ord('y'), ord('Y')):
                self.run_action(describe, fn)
            else:
                self.message = 'cancelled'
            return
        with self.lock:
            comps = list(self.components)
            lidars = self.driver_names()
        if ch in (curses.KEY_UP, ord('w')):
            self.selected = max(0, self.selected - 1)
            return
        if ch in (curses.KEY_DOWN, ord('s')):
            self.selected = min(len(comps) + len(lidars) - 1, self.selected + 1)
            return
        if ch not in (ord('a'), ord('d'), ord('r')) or not (comps or lidars):
            return
        if self.busy:
            self.message = 'busy, one moment'
            return
        if self.selected >= len(comps):
            name = lidars[self.selected - len(comps)]
            held = self.drivers[name]['state'] == 'running'
            kind = self.drivers[name]['kind']
            on_board = self.board_row(name)
            camera = kind in ('camera', 'ToF') or on_board        # no scan to start or stop
            if ch == ord('r') and on_board:
                rows = self.on_board(name)
                board = self.drivers[name]['board']
                question = f'Release {board}\'s port? It stops {", ".join(rows)} (one board, one driver). y/N'
                self.pending = (question, f'releasing {board}', lambda: self.driver_port(name, False))
                self.message = question
            elif ch == ord('r'):
                self.run_action(f"releasing {name}", lambda: self.driver_port(name, False))
            elif ch == ord('a') and not held:
                self.run_action(f"starting {self.drivers[name]['board']}'s driver",
                                lambda: self.driver_port(name, True))
            elif ch == ord('d') and not held:
                self.message = f'{name}: its driver is {self.drivers[name]["state"]}, nothing to stop'
            elif on_board and ch == ord('d'):
                self.message = (f'{name}: on {self.drivers[name]["board"]}, whose sensors stop only together: r stops '
                                f'{", ".join(self.on_board(name))}')
            elif camera:
                self.message = (f'{name}: running; r stops its driver' if ch == ord('d') else
                                f'{name}: its driver is running already')
            else:
                self.run_action(f'{"starting" if ch == ord("a") else "stopping"} {name}\'s scan',
                                lambda: self.scan(name, ch == ord('a')))
            return
        comp = comps[self.selected]
        is_dm = lambda c: kind_of(c.plugin_name) == 'DM motors'
        group = self.on_port(comp, comps)
        port = self.ports.get(comp.name, '')
        if ch == ord('a'):
            targets = [comp] + [c for c in group[1:] if c.state.label != 'active']
            names = ', '.join(c.name for c in targets)
            describe, fn = f'starting {names}', lambda: self.start(targets)
            busy_dm = [c.name for c in comps if c not in targets and c.state.label == 'active' and is_dm(c)]
            parts = ([f'DM motors get enabled ({", ".join(c.name for c in targets if is_dm(c))})']
                     if any(is_dm(c) for c in targets) else []) + (
                [f'the control loop pauses while it starts: {", ".join(busy_dm)} may time out and disable']
                if busy_dm else [])
            question = f'Start {names}? {"; ".join(parts)}. y/N' if parts else None
        elif ch == ord('d'):
            describe, fn = f'stopping {comp.name}', lambda: self.stop(comp, controllers_of(comp, self.controllers),
                                                                      'inactive')
            question = f'Stop {comp.name}? Its DM motors get disabled: a loaded joint drops. y/N' if is_dm(comp) else None
        else:
            targets = [c for c in group if c.state.label != 'unconfigured'] or [comp]
            names = ', '.join(c.name for c in targets)
            describe, fn = f'releasing {port or comp.name}', lambda: self.release(targets, port)
            parts = ([f'it stops {names} (one adapter)'] if len(targets) > 1 else []) + (
                ['DM motors get disabled: a loaded joint drops'] if any(is_dm(c) for c in targets) else [])
            question = f'Release {port or comp.name}? {"; ".join(parts)}. y/N' if parts else None
        if question:
            self.pending = (question, describe, fn)
            self.message = question
        else:
            self.run_action(describe, fn)

    # ---------------- screen
    def table(self):
        with self.lock:
            comps, ctrls, age = list(self.components), list(self.controllers), time.monotonic() - self.updated
            lidars = self.driver_names()
        lines = [f'device_tui  namespace {self.get_namespace()}  '
                 + (f'updated {age:.0f} s ago' if self.updated else 'asking controller_manager ...')
                 + ('  (no controller_manager: LiDARs and cameras only)' if self.has_cm is False else ''),
                 f'  {"device":16}{"kind":12}{"port":32}{"state":14}controllers']
        used = set()
        for i, c in enumerate(comps):
            port = self.ports.get(c.name, '')
            used.add(os.path.realpath(port) if port else '')
            where = '' if not port else f'{port} {"ok" if os.path.exists(port) else "MISSING"}'
            mine = ', '.join(f'{k.name} {k.state}' for k in controllers_of(c, ctrls)) or '-'
            mark = '>' if i == self.selected else ' '
            lines.append(f'{mark} {c.name:16}{kind_of(c.plugin_name):12}{where:32}{c.state.label:14}{mine}')
        for j, name in enumerate(lidars, len(comps)):
            d = self.drivers[name]
            rate = self.rate(name)
            if d['kind'] == 'camera':
                where, running, what = 'D455 (USB)', ('streaming' if rate > 1.0 else 'waiting'), 'color'
            elif d['kind'] in ('ToF', 'board'):
                port = f'/dev/six_leg/{name}'
                used.add(os.path.realpath(port))
                where = f'{port} {"ok" if os.path.exists(port) else "MISSING"}'
                running = 'streaming' if rate > 1.0 else 'waiting'
                what = 'depth' if d['kind'] == 'ToF' else 'messages'
            elif self.board_row(name):                  # a sensor on a board: its rate, the board's driver
                where, running, what = f'on {d["board"]}', ('streaming' if rate > 1.0 else 'waiting'), d['what']
                if d['subs'] and len(d['subs']) == 1:   # no topic to count: what its driver does
                    running, what = 'on the board', ''
                if d['kind'] == 'GPS' and d['last'] is not None:
                    what = 'fix' if d['last'].status.status >= 0 else 'no fix'
            else:
                port = f'/dev/six_leg/{name}'
                used.add(os.path.realpath(port))
                where = f'{port} {"ok" if os.path.exists(port) else "MISSING"}'
                running, what = ('scanning' if rate > 1.0 else 'stopped'), 'scan'
            state = running if d['state'] == 'running' else {
                'released': 'released', 'busy': 'port busy', 'missing': 'MISSING'}.get(d['state'], d['state'])
            if not d.get('alive'):
                state = "gone"
            mark = '>' if j == self.selected else ' '
            lines.append(f'{mark} {name:16}{d["kind"]:12}{where:32}{state:14}{what} {rate:4.1f} Hz')
        spare = [p for p in sorted(glob.glob('/dev/six_leg/*')) if os.path.realpath(p) not in used]
        if spare:
            lines += ['', 'Plugged in, not in this stack (restart the stack to use them; a limb also needs its '
                          'joints in robot.env JOINTS):']
            lines += [f'  {p} -> {os.path.basename(os.path.realpath(p))}' for p in spare]
        return lines

    def run(self, screen):
        curses.curs_set(0)
        screen.nodelay(True)
        screen.keypad(True)
        last = 0.0
        while True:
            ch = screen.getch()
            while ch != -1:
                if ch in (ord('q'), ord('Q')) and not self.pending:
                    return
                self.key(ch)
                ch = screen.getch()
            if not self.busy and time.monotonic() - last > 1.0:
                last = time.monotonic()
                try:
                    self.refresh()
                except RuntimeError as e:
                    self.message = str(e)
            screen.erase()
            h, w = screen.getmaxyx()
            lines = self.table() + ['', self.message, '',
                                    'up/down select  a start (retry; LiDAR: scan, take back)  d stop  r release the port  q quit']
            for y, line in enumerate(lines[:h - 1]):
                try:
                    screen.addnstr(y, 0, line, w - 1, curses.A_REVERSE if line.startswith('>') else 0)
                except curses.error:
                    pass
            screen.refresh()
            time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--once', action='store_true', help='print the table once and exit')
    ap.add_argument('--ns', default=os.environ.get('SIX_LEG_NAMESPACE', '/'),
                    help="the stack: / (robot, mock, isaac) or /sim (default: this container's, SIX_LEG_NAMESPACE)")
    args = ap.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DeviceTui(args.ns)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    code = 0
    try:
        if args.once:
            # Discovery takes a few s on a busy graph: refresh until two in a row find the same drivers
            # (LiDARs, cameras, ToFs), at most 8 s; then 2 s more, their rates being over the last 2 s.
            node.refresh()
            seen, end = None, time.monotonic() + 8.0
            while time.monotonic() < end:
                time.sleep(1.0)
                node.refresh()
                now = set(node.drivers)
                if now == seen and now:
                    break
                seen = now
            time.sleep(2.0)
            print('\n'.join(node.table()))
        else:
            curses.wrapper(node.run)
    except RuntimeError as e:
        print(f'device_tui: {e}')
        code = 1
    except KeyboardInterrupt:
        pass
    finally:
        ex.shutdown(timeout_sec=1.0)
        spin.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
