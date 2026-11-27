#!/usr/bin/env python3
"""Watch and drive every motor of a robot stack through ros2_control (docs/ARCHITECTURE.md 5.7).

    docker/scripts/robot.sh, then:   ros2 run six_leg_bringup joint_tui
    docker/scripts/sim.sh exec, then:   ros2 run six_leg_bringup joint_tui   (its stack, /sim, by itself)

Lists every joint in the stack's joint_states, whatever its motor (DM-J10010, DM-J4310, wheel,
gripper; the DM type comes from robot/config/actuators.yaml), with position, speed, effort,
temperatures, error and voltage from joint_states and dynamic_joint_states. It talks only to the controllers, so the
robot stack keeps the USB2CAN ports and all its protections (damping 0.5 s after the last command,
feedback timeouts, position limits), and the same tool drives the Isaac copy (/sim). Registers,
IDs, faults and zero points need the motor itself: dm_tui.py in the debug container
(docker/scripts/robot.sh debug). A joint no controller drives is listed, not driven.

It starts by watching only. The first command key takes control: it refuses while another program
sends to the controllers (an experiment's command source, mirror_commands), then sends every
controller a full command at 50 Hz, as mit_controller takes only commands over all its joints: a
joint you hold or free gets that, every other DM joint damping (kp 0, kd 1), the wheels their
speed, the grippers their target (none until you give one: NaN, which the gripper ignores).
Space gives control back (damping and wheels 0 once, then nothing, so the controllers keep
damping; a gripper stays where it is); q does too, and quits.

The gripper (WHEELTEC MS42DC, gripper_controller) takes positions in rad of its motor, 0.349 fully
open to 30.788 fully closed. Its first command after the stack starts is a full stroke, or, for a
position in between, a full open that tells the plugin where the firmware's target is and then
the move (wheeltec_gripper_hardware's README). It stops by itself on what it grips.

Keys:
  up/down     select a joint
  h           DM: hold here (target = the position now, with the joint's kp and kd)
  left/right  DM: move the target by the step (at most 0.5 rad ahead of the position)
              wheel: speed -/+ 0.5 rad/s;  gripper: open / close by its step
  o c         gripper: open / close fully
  [ ]         DM, gripper: halve / double the step
  k K         kp -/+ (x1.25)            j J   kd -/+ (x1.25)
  f           DM: free (kp 0, kd 0: zero torque)
  d           DM: damping (kp 0, kd 1); wheel: speed 0
  space       give control back
  q           quit

--once prints the table once and exits (watching only). --ns picks the stack (/, /sim); it runs on
the ROS domain of the container it is started in.

It is a tool of the robot layer, like dm_tui.py, so it lives in the robot image (six_leg_bringup):
it only talks to the stack's controllers. (The controller lookup is the same as six_leg_control's
stack.py, which the command sources use; joint_tui also finds the gripper_controller.)
"""
import argparse
import curses
import fnmatch
import os
import threading
import time

import numpy as np
import rclpy
import yaml
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers
from mit_msgs.msg import MitCommand
from rcl_interfaces.srv import GetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


RATE = 50.0              # Hz, while in control
DAMPING_KD = 1.0         # N*m*s/rad, mit_controller's damping
MAX_LEAD = 0.5           # rad the target may lead the measured position
WHEEL_STEP = 0.5         # rad/s per key
GRIPPER_OPEN, GRIPPER_CLOSED = 0.3490659, 30.7876080   # rad of the gripper motor: 20 and 1764 deg
STALE = 0.5              # s without joint_states before a joint counts as stale
MOTORS = {'dm10010': 'DM-J10010', 'dm4310': 'DM-J4310'}
GAINS = {'DM-J10010': (20.0, 1.0), 'DM-J4310': (5.0, 0.3), 'DM': (10.0, 0.5)}       # default kp, kd
MAX_GAINS = {'DM-J10010': (100.0, 5.0), 'DM-J4310': (30.0, 2.0), 'DM': (50.0, 5.0)}
DM_ERRORS = {2: 'motor encoder', 3: 'output encoder', 5: 'encoder read', 7: 'encoder read', 8: 'overvoltage',
             9: 'undervoltage', 10: 'overcurrent', 11: 'MOS overtemp', 12: 'coil overtemp',
             13: 'comm loss', 14: 'overload'}
WHEEL_ERRORS = {1: 'overvoltage', 2: 'undervoltage', 3: 'overcurrent', 4: 'MOS overtemp', 5: 'MCU undervolt',
                6: 'watchdog'}


MIT_TYPE = 'mit_controller/MitController'
WHEEL_TYPE = 'forward_command_controller/ForwardCommandController'   # wheel_controller, gripper_controller


class Stack:
    """The active mit_controllers, wheel_controller and gripper_controller of the stack in the
    node's namespace.

    dm_joints, wheel_joints and gripper_joints list every commanded joint; publish() takes arrays
    in that order.
    With publishers=False it only finds the controllers: open() creates the command publishers
    when the node takes over, close() removes them again (joint_tui watches without them, so it
    doesn't count as a command source while it only watches).
    """

    def __init__(self, node, timeout=10.0, publishers=True):
        self.node = node
        self.timeout = timeout
        self.mit = []          # (controller name, its joints, publisher or None, index into dm_joints)
        self.wheel = None      # (name, joints, publisher or None, index into wheel_joints) or None
        self.gripper = None    # the same for the gripper_controller
        self.dm_joints = []
        self.wheel_joints = []
        self.gripper_joints = []
        self._discover()
        if publishers:
            self.open()

    def _call(self, srv_type, name, request):
        client = self.node.create_client(srv_type, name)
        try:
            if not client.wait_for_service(timeout_sec=self.timeout):
                raise RuntimeError(f'{client.srv_name} not found: is the robot stack running in '
                                   f'namespace {self.node.get_namespace()}?')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.timeout)
            if future.result() is None:
                raise RuntimeError(f'{client.srv_name}: no answer')
            return future.result()
        finally:
            self.node.destroy_client(client)

    def _joints_of(self, controller):
        reply = self._call(GetParameters, f'{controller}/get_parameters', GetParameters.Request(names=['joints']))
        joints = list(reply.values[0].string_array_value) if reply.values else []
        if not joints:
            raise RuntimeError(f'{controller} has no joints parameter')
        return joints

    def _discover(self):
        reply = self._call(ListControllers, 'controller_manager/list_controllers', ListControllers.Request())
        active = [c for c in reply.controller if c.state == 'active']
        for c in sorted(active, key=lambda c: c.name):
            if c.type == MIT_TYPE:
                joints = self._joints_of(c.name)
                index = np.arange(len(self.dm_joints), len(self.dm_joints) + len(joints))
                self.dm_joints += joints
                self.mit.append((c.name, joints, None, index))
            elif c.type == WHEEL_TYPE and c.name == 'wheel_controller':
                joints = self._joints_of(c.name)
                self.wheel_joints = joints
                self.wheel = (c.name, joints, None, np.arange(len(joints)))
            elif c.type == WHEEL_TYPE and c.name == 'gripper_controller':
                joints = self._joints_of(c.name)
                self.gripper_joints = joints
                self.gripper = (c.name, joints, None, np.arange(len(joints)))
        if not self.mit and self.wheel is None and self.gripper is None:
            raise RuntimeError(f'no active mit_controller, wheel_controller or gripper_controller in '
                               f'{self.node.get_namespace()}')

    def describe(self):
        parts = [f'{name} ({len(joints)})' for name, joints, _, _ in self.mit]
        if self.wheel:
            parts.append(f'wheel_controller ({len(self.wheel_joints)})')
        if self.gripper:
            parts.append(f'gripper_controller ({len(self.gripper_joints)})')
        return ', '.join(parts)

    def open(self):
        """Create the command publishers (one per controller)."""
        self.mit = [(name, joints, pub or self.node.create_publisher(MitCommand, f'{name}/commands', 10), i)
                    for name, joints, pub, i in self.mit]
        if self.wheel and self.wheel[2] is None:
            name, joints, _, i = self.wheel
            self.wheel = (name, joints, self.node.create_publisher(Float64MultiArray, f'{name}/commands', 10), i)
        if self.gripper and self.gripper[2] is None:
            name, joints, _, i = self.gripper
            self.gripper = (name, joints, self.node.create_publisher(Float64MultiArray, f'{name}/commands', 10), i)

    def close(self):
        """Remove the command publishers: the controllers go to damping after their timeout."""
        for _, _, pub, _ in self.mit:
            if pub is not None:
                self.node.destroy_publisher(pub)
        self.mit = [(name, joints, None, i) for name, joints, _, i in self.mit]
        if self.wheel and self.wheel[2] is not None:
            self.node.destroy_publisher(self.wheel[2])
            self.wheel = self.wheel[:2] + (None,) + self.wheel[3:]
        if self.gripper and self.gripper[2] is not None:
            self.node.destroy_publisher(self.gripper[2])
            self.gripper = self.gripper[:2] + (None,) + self.gripper[3:]

    @property
    def is_open(self):
        return (any(pub is not None for _, _, pub, _ in self.mit) or bool(self.wheel and self.wheel[2])
                or bool(self.gripper and self.gripper[2]))

    def topics(self):
        ns = self.node.get_namespace().rstrip('/')
        names = ([name for name, _, _, _ in self.mit] + ([self.wheel[0]] if self.wheel else [])
                 + ([self.gripper[0]] if self.gripper else []))
        return [f'{ns}/{name}/commands' for name in names]

    def other_publishers(self):
        """Command topics that something else also publishes to (mirror_commands, another source)."""
        own = 1 if self.is_open else 0
        return [t for t in self.topics() if self.node.count_publishers(t) > own]

    def publish(self, q, dq, kp, kd, tau, v, g=()):
        """q, dq, kp, kd, tau: arrays over dm_joints; v: wheel speeds (rad/s) over wheel_joints;
        g: gripper positions (rad, NaN = no command) over gripper_joints."""
        stamp = self.node.get_clock().now().to_msg()
        for _, joints, pub, i in self.mit:
            msg = MitCommand()
            msg.header.stamp = stamp
            msg.joint_names = joints
            msg.position = q[i].tolist()
            msg.velocity = dq[i].tolist()
            msg.kp = kp[i].tolist()
            msg.kd = kd[i].tolist()
            msg.effort = tau[i].tolist()
            pub.publish(msg)
        if self.wheel:
            self.wheel[2].publish(Float64MultiArray(data=np.asarray(v, float).tolist()))
        if self.gripper and len(g) == len(self.gripper_joints):
            self.gripper[2].publish(Float64MultiArray(data=np.asarray(g, float).tolist()))


def motor_types():
    """joint pattern rules from actuators.yaml: [(pattern, type)], wheels last."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('six_leg_description'), 'config', 'actuators.yaml')
        with open(path) as f:
            config = yaml.safe_load(f)
    except Exception:
        return []
    rules = [(r['match'], MOTORS.get(r['motor'], r['motor'])) for r in config.get('joints', [])]
    if 'wheels' in config:
        rules.append((config['wheels']['match'], 'wheel'))
    return rules


class Joint:
    def __init__(self, name, kind, controller):
        self.name, self.kind, self.controller = name, kind, controller
        self.q = self.dq = self.effort = float('nan')
        self.received = 0.0
        self.extra = {}                       # dynamic_joint_states: temperature, error, voltage...
        self.mode = 'damp' if controller and kind not in ('wheel', 'gripper') else ''
        kp, kd = GAINS.get(kind, GAINS['DM'])
        self.kp, self.kd = kp, kd
        self.target = float('nan')
        self.speed = 0.0                      # wheels

    @property
    def dm(self):
        return self.controller is not None and self.kind not in ('wheel', 'gripper')


class Tui(Node):
    def __init__(self, namespace='/'):
        super().__init__('joint_tui', namespace=namespace)
        self.lock = threading.Lock()
        self.pub_lock = threading.Lock()      # publishing vs closing the publishers
        self.stack = Stack(self, publishers=False)
        rules = motor_types()
        self.joints = {}
        for name, joints, _, _ in self.stack.mit:
            for j in joints:
                kind = next((t for pat, t in rules if fnmatch.fnmatch(j, pat)), 'DM')
                self.joints[j] = Joint(j, kind if kind != 'wheel' else 'DM', name)
        if self.stack.wheel:
            for j in self.stack.wheel_joints:
                self.joints[j] = Joint(j, 'wheel', self.stack.wheel[0])
        if self.stack.gripper:
            for j in self.stack.gripper_joints:
                self.joints[j] = Joint(j, 'gripper', self.stack.gripper[0])
        self.rules = rules
        self.order = list(self.joints)
        self.selected = 0
        self.step = 0.05
        self.gripper_step = 2.0
        self.control = False
        self.message = 'watching: the first command key takes control'
        self.js_times = []
        self.create_subscription(JointState, 'joint_states', self.on_joint_states, 10)
        self.create_subscription(DynamicJointState, 'dynamic_joint_states', self.on_dynamic, 10)
        self.create_timer(1.0 / RATE, self.send)

    # ---- ROS side ----
    def on_joint_states(self, m):
        now = time.time()
        with self.lock:
            self.js_times = [t for t in self.js_times if now - t < 2.0] + [now]
            for i, name in enumerate(m.name):
                j = self.joints.get(name)
                if j is None:                 # a joint no controller drives: listed, not driven
                    kind = next((t for pat, t in self.rules if fnmatch.fnmatch(name, pat)), '-')
                    j = self.joints[name] = Joint(name, kind, None)
                    self.order.append(name)
                j.q = m.position[i] if i < len(m.position) else float('nan')
                j.dq = m.velocity[i] if i < len(m.velocity) else float('nan')
                j.effort = m.effort[i] if i < len(m.effort) else float('nan')
                j.received = now

    def on_dynamic(self, m):
        with self.lock:
            for name, iv in zip(m.joint_names, m.interface_values):
                j = self.joints.get(name)
                if j is not None:
                    j.extra = {k: v for k, v in zip(iv.interface_names, iv.values)
                               if k not in ('position', 'velocity', 'effort')}

    def command_arrays(self):
        st = self.stack
        n = len(st.dm_joints)
        q, dq, kp, kd, tau = (np.zeros(n) for _ in range(5))
        for k, name in enumerate(st.dm_joints):
            j = self.joints[name]
            q[k] = j.target if j.mode == 'hold' and np.isfinite(j.target) else (j.q if np.isfinite(j.q) else 0.0)
            if j.mode == 'hold':
                kp[k], kd[k] = j.kp, j.kd
            elif j.mode == 'free':
                kp[k], kd[k] = 0.0, 0.0
            else:
                kp[k], kd[k] = 0.0, DAMPING_KD
        v = np.array([self.joints[w].speed for w in st.wheel_joints])
        g = np.array([self.joints[n].target for n in st.gripper_joints])   # NaN until commanded
        return q, dq, kp, kd, tau, v, g

    def send(self):
        with self.pub_lock:
            with self.lock:
                if not self.control:
                    return
                arrays = self.command_arrays()
            self.stack.publish(*arrays)

    # ---- control ----
    def take_control(self):
        if self.control:
            return True
        others = self.stack.other_publishers()
        if others:
            self.message = f'not taking control: something else sends to {", ".join(others)}'
            return False
        with self.pub_lock:
            self.stack.open()
            self.control = True
        self.message = 'in control: sending to ' + ', '.join(t.rsplit('/', 2)[-2] for t in self.stack.topics())
        return True

    def release(self, why='control given back: the controllers keep damping'):
        with self.pub_lock:
            if not self.control:
                return
            with self.lock:
                for j in self.joints.values():
                    if j.dm:
                        j.mode = 'damp'
                    j.speed = 0.0
                self.control = False
                arrays = self.command_arrays()
            self.stack.publish(*arrays)      # damping and wheels 0 once, then nothing
            time.sleep(0.05)
            self.stack.close()
        self.message = why

    def key(self, ch):
        with self.lock:
            name = self.order[self.selected] if self.order else None
            j = self.joints.get(name)
        if ch in (curses.KEY_UP, ord('w')):
            self.selected = max(0, self.selected - 1)
            return
        if ch in (curses.KEY_DOWN, ord('s')):
            self.selected = min(len(self.order) - 1, self.selected + 1)
            return
        if ch == ord(' '):
            self.release()
            return
        if ch in (ord('['), ord(']')):
            if j is not None and j.kind == 'gripper':
                self.gripper_step = (max(0.25, self.gripper_step / 2) if ch == ord('[')
                                     else min(16.0, self.gripper_step * 2))
            else:
                self.step = max(0.005, self.step / 2) if ch == ord('[') else min(MAX_LEAD, self.step * 2)
            return
        if j is None or j.controller is None:
            self.message = f'{name}: no controller drives it'
            return
        if j.kind == 'gripper':
            self.gripper_key(j, ch)
            return
        commands = {ord('h'), ord('f'), ord('d'), curses.KEY_LEFT, curses.KEY_RIGHT,
                    ord('k'), ord('K'), ord('j'), ord('J')}
        if ch not in commands:
            return
        fresh = time.time() - j.received < STALE and np.isfinite(j.q)
        if ch in (ord('k'), ord('K'), ord('j'), ord('J')):
            kp_max, kd_max = MAX_GAINS.get(j.kind, MAX_GAINS['DM'])
            with self.lock:
                if ch == ord('k'):
                    j.kp = max(0.5, j.kp / 1.25)
                elif ch == ord('K'):
                    j.kp = min(kp_max, j.kp * 1.25)
                elif ch == ord('j'):
                    j.kd = max(0.05, j.kd / 1.25)
                else:
                    j.kd = min(kd_max, j.kd * 1.25)
            return
        if not fresh and ch != ord('d'):
            self.message = f'{name}: no fresh joint_states, not commanding it'
            return
        if not self.take_control():
            return
        with self.lock:
            if j.kind == 'wheel':
                if ch == curses.KEY_LEFT:
                    j.speed -= WHEEL_STEP
                elif ch == curses.KEY_RIGHT:
                    j.speed += WHEEL_STEP
                elif ch == ord('d'):
                    j.speed = 0.0
                return
            if ch == ord('h'):
                j.target, j.mode = j.q, 'hold'
            elif ch == ord('f'):
                j.mode = 'free'
            elif ch == ord('d'):
                j.mode = 'damp'
            elif ch in (curses.KEY_LEFT, curses.KEY_RIGHT):
                if j.mode != 'hold':
                    j.target, j.mode = j.q, 'hold'
                t = j.target + (self.step if ch == curses.KEY_RIGHT else -self.step)
                j.target = float(np.clip(t, j.q - MAX_LEAD, j.q + MAX_LEAD))

    def gripper_key(self, j, ch):
        """o / c: full stroke; left / right: open / close by the gripper step from the target (or the
        position, before any target)."""
        if ch not in (ord('o'), ord('c'), curses.KEY_LEFT, curses.KEY_RIGHT):
            if ch in (ord('h'), ord('f'), ord('d'), ord('k'), ord('K'), ord('j'), ord('J')):
                self.message = f'{j.name}: o / c open / close, left / right by the step'
            return
        if not (time.time() - j.received < STALE and np.isfinite(j.q)):
            self.message = f'{j.name}: no fresh joint_states, not commanding it'
            return
        if not self.take_control():
            return
        with self.lock:
            if ch == ord('o'):
                j.target = GRIPPER_OPEN
            elif ch == ord('c'):
                j.target = GRIPPER_CLOSED
            else:
                base = j.target if np.isfinite(j.target) else j.q
                step = self.gripper_step if ch == curses.KEY_RIGHT else -self.gripper_step
                j.target = float(np.clip(base + step, GRIPPER_OPEN, GRIPPER_CLOSED))

    # ---- display ----
    def rows(self):
        now = time.time()
        with self.lock:
            rate = (len(self.js_times) - 1) / (self.js_times[-1] - self.js_times[0]) if len(self.js_times) > 2 else 0.0
            out = []
            for name in self.order:
                j = self.joints[name]
                e = j.extra
                err = e.get('error')
                if j.kind == 'gripper':
                    reached, synced = e.get('reached'), e.get('synced')
                    err_text = ('' if reached is None else 'reached' if reached > 0.5 else 'moving/stopped') + \
                        ('' if synced is None or synced > 0.5 else ', target unknown')
                elif err is None or not np.isfinite(err):
                    err_text = ''
                else:
                    code = int(err)
                    table = WHEEL_ERRORS if j.kind == 'wheel' else DM_ERRORS
                    err_text = 'ok' if code in (0, 1) and j.kind != 'wheel' or code == 0 else \
                        f'{code} {table.get(code, "fault")}'
                if j.kind == 'wheel':
                    mode, target = f'{j.speed:+.1f}rad/s', ''
                    gains = ''
                elif j.kind == 'gripper':
                    mode = 'position' if np.isfinite(j.target) else 'watch'
                    target = f'{j.target:+8.3f}' if np.isfinite(j.target) else ''
                    gains = ''
                elif j.dm:
                    mode = j.mode
                    target = f'{j.target:+8.3f}' if j.mode == 'hold' else ''
                    gains = f'{j.kp:6.1f} {j.kd:5.2f}'
                else:
                    mode, target, gains = 'watch', '', ''
                stale = now - j.received > STALE
                out.append((name, j.kind, mode, j.q, j.dq, j.effort, target, gains,
                            e.get('temperature'), e.get('temperature_driver'), err_text, e.get('voltage'), stale))
        return rate, out

    def table(self):
        rate, rows = self.rows()
        ns = self.get_namespace()
        lines = [f'joint_tui  namespace {ns}  joint_states {rate:5.1f} Hz  '
                 + ('IN CONTROL (50 Hz)' if self.control else 'watching (sending nothing)'),
                 f'{"":2}{"joint":18}{"motor":11}{"mode":11}{"q rad":>9}{"dq rad/s":>10}{"effort":>8}'
                 f'{"target":>9}{"kp":>7}{"kd":>6}{"T":>5}{"Tdrv":>5}{"V":>5}  error']
        fmt = lambda v, f: '' if v is None or not np.isfinite(v) else format(v, f)
        for i, (name, kind, mode, q, dq, eff, target, gains, t, tdrv, err, volt, stale) in enumerate(rows):
            mark = '>' if i == self.selected else ' '
            lines.append(f'{mark} {name:18}{kind:11}{mode:11}{fmt(q, "+9.3f"):>9}{fmt(dq, "+10.3f"):>10}'
                         f'{fmt(eff, "+8.2f"):>8}{target:>9}{gains:>13}{fmt(t, "5.0f"):>5}{fmt(tdrv, "5.0f"):>5}'
                         f'{fmt(volt, "5.0f"):>5}  {err}{"  STALE" if stale else ""}')
        return lines

    def run(self, screen):
        curses.curs_set(0)
        screen.nodelay(True)
        screen.keypad(True)
        while True:
            ch = screen.getch()
            while ch != -1:
                if ch in (ord('q'), ord('Q')):
                    self.release('quit')
                    return
                self.key(ch)
                ch = screen.getch()
            screen.erase()
            h, w = screen.getmaxyx()
            lines = self.table() + ['', f'step {self.step:.3f} rad   gripper step {self.gripper_step:g} rad   '
                                    f'{self.message}', '',
                                    'up/down select  h hold  left/right move (wheel: speed)  [ ] step  '
                                    'k K kp  j J kd  f free  d damping (wheel: 0)  o c gripper open/close  '
                                    'space give back  q quit']
            for y, line in enumerate(lines[:h - 1]):
                try:
                    screen.addnstr(y, 0, line, w - 1, curses.A_REVERSE if line.startswith('>') else 0)
                except curses.error:
                    pass
            screen.refresh()
            time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--once', action='store_true', help='print the table once and exit (watching only)')
    ap.add_argument('--ns', default=os.environ.get('SIX_LEG_NAMESPACE', '/'),
                    help="the stack: / (robot, mock, isaac) or /sim (default: this container's, SIX_LEG_NAMESPACE)")
    args = ap.parse_args(remove_ros_args()[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = Tui(args.ns)
    except RuntimeError as e:
        print(f'joint_tui: {e}')
        rclpy.try_shutdown()
        raise SystemExit(1)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    try:
        if args.once:
            time.sleep(1.5)
            print('\n'.join(node.table()))
        else:
            curses.wrapper(node.run)
    except KeyboardInterrupt:
        pass
    finally:
        node.release('quit')
        # Stop the spinning thread before ROS goes: a thread still inside the executor at exit
        # aborts the program (terminate called without an active exception).
        ex.shutdown(timeout_sec=1.0)
        spin.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
