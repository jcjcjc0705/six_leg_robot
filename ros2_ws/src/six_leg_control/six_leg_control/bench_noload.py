"""No-load identification of one DM motor on the bench, through the robot stack.

    ros2 run six_leg_control bench_noload <experiment> <joint> [--motor 10010|4310] [--out DIR]
    ros2 run six_leg_control bench_analysis <file.csv> [...]

The measurements a motor with nothing on its output gives (docs/ARCHITECTURE.md 7.3). The data
goes the robot's way, MitCommand -> mit_controller -> damiao_hardware -> CAN at the stack's rate,
as 7.4 asks, and each command is made from the joint state just received and published at once,
the way a policy does. Run it in the dev container next to the robot stack (robot.sh).

Experiments, joint-side SI units, relative to where the joint is at the start:
  latency    target steps small enough that the friction holds a 10010 (a 4310 barely moves): how
             many state samples after the one a command was made from its effect shows.
  breakaway  the target creeps away and back at a constant rate on a spring (kp), no feedforward:
             the torque the gearbox holds before it slips, and the torque while it creeps.
  speed      trapezoid moves at a list of speeds, out and back: the friction torque at each
             constant speed and the speed reached. Up to one full turn, on the positive side.
  sine       sine targets at a list of frequencies: rotor inertia and friction by least squares,
             effort = J*qdd + Tc*sign(qd) + b*qd.
  ringdown   free oscillation: target steps on a spring with almost no damping. The ringing
             frequency gives the stiffness the drive actually gives (not kp: on the DMs it is
             about half while ringing), with the inertia from the same rows by least squares.
  all        all of them, in this order, one file each.

The joint's output must be free (no load) and able to turn a full turn on the positive side. The
stack's other joints get damping (kp 0). Safety (7.2): kp fades in from 0; a run aborts into
damping when the joint leaves the run's travel, goes faster than the run's limit, reports a fault,
or a temperature reaches 60 C. When joint states stop coming the commands stop with them, and
mit_controller goes to damping after its timeout.

Each run writes <out>/<time>_<experiment>_<joint>.csv, a row per joint state sample with the
command made from it; the first line is a # comment with the run's settings as JSON.
"""
import argparse
import csv
import json
import math
import os
import re
import socket
import sys
import time

import numpy as np
import rclpy
from control_msgs.msg import DynamicJointState
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

from .stack import Stack

EXPERIMENTS = ('latency', 'breakaway', 'speed', 'sine', 'ringdown')
PLAN_DT = 0.001          # s, resolution of the planned commands
MAX_TEMPERATURE = 60.0   # C, coil or driver
MAX_POSITION = 12.0      # rad: the drivers' PMAX is 12.5; past it the MIT target wraps
FULL_TURN = 2.0 * math.pi
COLUMNS = ('t', 'stamp', 'pub', 'label', 'cmd_q', 'cmd_dq', 'cmd_kp', 'cmd_kd',
           'q', 'dq', 'tau', 'temp', 'temp_drv')

# Per motor and experiment. kp, kd in N*m/rad and N*m*s/rad, speeds rad/s, accelerations rad/s^2.
# speed_limit and travel_margin are the watchdog's; the travel limit is the farthest target plus
# the margin. The 10010 numbers are for the bench's 24 V: its no-load top speed is
# Vbus / sqrt(3) / (flux * pole pairs * gear ratio) = 7.8 rad/s there, 15.6 at 48 V. At 48 V the
# speed list can go up to about 15.
PROFILES = {
    '10010': {
        'damping_kd': 0.5,
        # 1 N*m steps: under the gearbox's 2-3 N*m static friction (ARCHITECTURE 12, 2026-11-19).
        'latency': dict(kp=10.0, kd=0.5, step=0.1, period=0.5, count=30,
                        speed_limit=3.0, travel_margin=0.3),
        'breakaway': dict(kp=20.0, kd=0.3, reach=0.5, rate=0.05,
                          speed_limit=4.0, travel_margin=0.3),
        'speed': dict(kp=30.0, kd=1.5, accel=40.0, cruise=2.5,
                      speeds=(0.2, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0),
                      speed_limit=10.0, travel_margin=0.5),
        # Peak inertial torque about amax * 0.05 kg*m^2 = 5 N*m. kp 80 with J 0.05 rings at 6.4 Hz:
        # with kd 1.5, 4 Hz overshot to 7 rad/s (the 24 V top speed is 7.8), so kd 3 and up to 4 Hz.
        'sine': dict(kp=80.0, kd=3.0, freqs=(0.5, 1.0, 2.0, 3.0, 4.0), amp=0.3, vmax=3.5,
                     amax=100.0, hold=3.0, speed_limit=7.0, travel_margin=0.3),
        'ringdown': dict(kps=(100.0, 150.0), kd=0.05, inertia_guess=0.0512, vmax=3.0, amp=0.1,
                         settle=1.2, repeats=3, speed_limit=6.0, travel_margin=0.3),
    },
    '4310': {
        'damping_kd': 0.05,
        'latency': dict(kp=3.0, kd=0.2, step=0.05, period=0.5, count=30,
                        speed_limit=6.0, travel_margin=0.3),
        'breakaway': dict(kp=2.0, kd=0.02, reach=0.5, rate=0.05,
                          speed_limit=6.0, travel_margin=0.3),
        'speed': dict(kp=3.0, kd=0.1, accel=200.0, cruise=2.5,
                      speeds=(0.5, 1.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0),
                      speed_limit=22.0, travel_margin=0.5),
        'sine': dict(kp=3.0, kd=0.1, freqs=(1.0, 2.0, 3.0, 4.0, 6.0), amp=0.5, vmax=8.0,
                     amax=800.0, hold=3.0, speed_limit=14.0, travel_margin=0.3),
        # Rotor inertia unknown (0 in test04); the guess only sizes the steps.
        'ringdown': dict(kps=(1.0, 2.0, 4.0), kd=0.005, inertia_guess=0.001, vmax=12.0, amp=0.5,
                         settle=1.2, repeats=3, speed_limit=20.0, travel_margin=0.3),
    },
}


def motor_of(joint):
    """J4 of every limb is a DM-J4310, J1-J3 are DM-J10010 (ARCHITECTURE 5.6)."""
    if re.fullmatch(r'leg_[a-z]+3_[a-z]+4', joint) or re.fullmatch(r'arm_[a-z]+3_gripper_[a-z]+', joint):
        return '4310'
    return '10010'


class Plan:
    """The commands of a run over time, relative to the start position, every PLAN_DT."""

    def __init__(self):
        self.parts = []
        self.labels = []     # (start time, label)
        self.duration = 0.0
        self.travel = 0.0    # farthest target from the start
        self.speed = 0.0     # largest |dq*|

    def add(self, label, duration, q, dq, kp, kd):
        """q, dq, kp, kd: numbers or functions of the time since the segment's start."""
        n = max(1, int(round(duration / PLAN_DT)))
        t = np.arange(n) * PLAN_DT
        cols = [np.broadcast_to(np.asarray(x(t) if callable(x) else x, float), (n,)) for x in (q, dq, kp, kd)]
        seg = np.stack(cols, axis=1)
        self.parts.append(seg)
        self.labels.append((self.duration, label))
        self.duration += n * PLAN_DT
        self.travel = max(self.travel, float(np.max(np.abs(seg[:, 0]))))
        self.speed = max(self.speed, float(np.max(np.abs(seg[:, 1]))))

    def last(self):
        """q, dq, kp, kd at the end so far (all 0 before the first segment)."""
        return self.parts[-1][-1] if self.parts else np.zeros(4)

    def freeze(self):
        self.table = np.concatenate(self.parts)
        self.label_t = np.array([t for t, _ in self.labels])
        self.label_names = [name for _, name in self.labels]

    def at(self, t):
        i = min(len(self.table) - 1, max(0, int(t / PLAN_DT)))
        j = max(0, int(np.searchsorted(self.label_t, t, side='right')) - 1)
        return self.table[i], self.label_names[j]

    # Segment builders.
    def fade(self, kp, kd, duration=1.0):
        """kp from where it is to kp, the target held."""
        q0, _, kp0, _ = self.last()
        self.add('fade', duration, q0, 0.0, lambda t: kp0 + (kp - kp0) * t / duration, kd)

    def hold(self, label, duration, q, kp, kd):
        self.add(label, duration, q, 0.0, kp, kd)

    def ramp(self, label, q_from, q_to, rate, kp, kd):
        """Target at a constant rate, no velocity feedforward: the spring alone pushes."""
        duration = abs(q_to - q_from) / rate
        s = math.copysign(1.0, q_to - q_from)
        self.add(label, duration, lambda t: q_from + s * rate * t, 0.0, kp, kd)

    def move(self, q_from, q_to, v, a, kp, kd):
        """Trapezoid (triangle when too short) with velocity feedforward; accel/cruise/decel labels."""
        dist = abs(q_to - q_from)
        s = math.copysign(1.0, q_to - q_from)
        if dist < v * v / a:
            v = math.sqrt(dist * a)
        ta = v / a
        tc = (dist - v * ta) / v
        tag = f'{s * v:+g}'
        da = 0.5 * a * ta * ta
        self.add(f'accel {tag}', ta, lambda t: q_from + s * 0.5 * a * t * t, lambda t: s * a * t, kp, kd)
        if tc > PLAN_DT:
            self.add(f'cruise {tag}', tc, lambda t: q_from + s * (da + v * t), s * v, kp, kd)
        dc = da + v * max(tc, 0.0)
        self.add(f'decel {tag}', ta, lambda t: q_from + s * (dc + v * t - 0.5 * a * t * t),
                 lambda t: s * (v - a * t), kp, kd)
        self.hold('pause', 0.4, q_to, kp, kd)


def build(experiment, p):
    plan = Plan()
    if experiment == 'latency':
        plan.fade(p['kp'], p['kd'])
        for i in range(p['count']):
            plan.hold(f'step {i}', p['period'], p['step'] if i % 2 == 0 else -p['step'], p['kp'], p['kd'])
        plan.hold('back', 1.0, 0.0, p['kp'], p['kd'])
    elif experiment == 'breakaway':
        kp, kd, r, rate = p['kp'], p['kd'], p['reach'], p['rate']
        plan.fade(kp, kd)
        plan.ramp('creep +', 0.0, r, rate, kp, kd)
        plan.hold('hold +', 1.5, r, kp, kd)
        plan.ramp('creep -', r, -r, rate, kp, kd)
        plan.hold('hold -', 1.5, -r, kp, kd)
        plan.ramp('creep +', -r, 0.0, rate, kp, kd)
        plan.hold('end', 1.0, 0.0, kp, kd)
    elif experiment == 'speed':
        kp, kd, a = p['kp'], p['kd'], p['accel']
        plan.fade(kp, kd)
        for v in p['speeds']:
            reach = min(FULL_TURN, v * p['cruise'] + v * v / a)
            plan.move(0.0, reach, v, a, kp, kd)
            plan.move(reach, 0.0, v, a, kp, kd)
    elif experiment == 'sine':
        kp, kd = p['kp'], p['kd']
        plan.fade(kp, kd)
        t_in, t_out = 1.0, 0.5
        for f in p['freqs']:
            w = 2.0 * math.pi * f
            amp = min(p['amp'], p['vmax'] / w, p['amax'] / (w * w))
            total = t_in + p['hold'] + t_out

            def env(t, total=total):
                e = np.ones_like(t)
                e = np.where(t < t_in, 0.5 * (1 - np.cos(np.pi * t / t_in)), e)
                return np.where(t > total - t_out, 0.5 * (1 + np.cos(np.pi * (t - total + t_out) / t_out)), e)

            def denv(t, total=total):
                d = np.zeros_like(t)
                d = np.where(t < t_in, 0.5 * np.pi / t_in * np.sin(np.pi * t / t_in), d)
                return np.where(t > total - t_out, -0.5 * np.pi / t_out * np.sin(np.pi * (t - total + t_out) / t_out), d)

            plan.add(f'sine {f:g}', total,
                     lambda t, amp=amp, w=w, env=env: env(t) * amp * np.sin(w * t),
                     lambda t, amp=amp, w=w, env=env, denv=denv:
                         amp * (env(t) * w * np.cos(w * t) + denv(t) * np.sin(w * t)),
                     kp, kd)
            plan.hold('gap', 0.5, 0.0, kp, kd)
    elif experiment == 'ringdown':
        kd = p['kd']
        for kp in p['kps']:
            plan.fade(kp, kd)
            amp = min(p['amp'], p['vmax'] / math.sqrt(kp / p['inertia_guess']))
            for _ in range(p['repeats']):
                plan.hold(f'ring {kp:g} up', p['settle'], amp, kp, kd)
                plan.hold(f'ring {kp:g} down', p['settle'], 0.0, kp, kd)
    else:
        raise ValueError(f'unknown experiment {experiment!r}')
    plan.freeze()
    return plan


class Bench(Node):
    def __init__(self, experiment, joint, motor, out_dir):
        super().__init__('bench_noload')
        self.experiment, self.joint, self.motor, self.out_dir = experiment, joint, motor, out_dir
        self.stack = Stack(self, publishers=False)
        if joint not in self.stack.dm_joints:
            raise RuntimeError(f'{joint} is not a DM joint of this stack ({", ".join(self.stack.dm_joints)})')
        self.params = PROFILES[motor][experiment]
        self.plan = build(experiment, self.params)
        self.travel_limit = self.plan.travel + self.params['travel_margin']
        self.speed_limit = self.params['speed_limit']
        self.damping = np.array([PROFILES[motor_of(j)]['damping_kd'] for j in self.stack.dm_joints])
        self.j = self.stack.dm_joints.index(joint)
        self.index = None
        self.extra = {}          # joint -> {temperature, temperature_driver, error}
        self.rows = []
        self.state = 'wait'
        self.reason = ''
        self.end_t = 0.0
        self.label = ''
        self.create_subscription(JointState, 'joint_states', self.on_state, 10)
        self.create_subscription(DynamicJointState, 'dynamic_joint_states', self.on_dynamic, 10)

    def on_dynamic(self, msg):
        for name, iv in zip(msg.joint_names, msg.interface_values):
            self.extra[name] = dict(zip(iv.interface_names, iv.values))

    def check(self, q, dq):
        """Why the run must stop now, or ''."""
        extra = self.extra.get(self.joint, {})
        if abs(q - self.q0) > self.travel_limit:
            return f'{q - self.q0:+.3f} rad from the start, past the run\'s travel limit {self.travel_limit:.2f}'
        if abs(dq) > self.speed_limit:
            return f'{dq:+.2f} rad/s, past the run\'s speed limit {self.speed_limit:g}'
        if extra.get('error', 0.0):
            return f'motor fault {int(extra["error"])}'
        hot = max(extra.get('temperature', 0.0), extra.get('temperature_driver', 0.0))
        if hot >= MAX_TEMPERATURE:
            return f'{hot:.0f} C'
        return ''

    def on_state(self, msg):
        now = time.time()
        if self.state == 'done':
            return
        if self.index is None or len(self.index) != len(msg.name):
            self.index = {n: i for i, n in enumerate(msg.name)}
        idx = [self.index[n] for n in self.stack.dm_joints]
        pos = np.asarray(msg.position, float)[idx]
        vel = np.asarray(msg.velocity, float)[idx]
        eff = np.asarray(msg.effort, float)[idx]
        q, dq, tau = pos[self.j], vel[self.j], eff[self.j]
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec

        if self.state == 'wait':
            why = self.start_check(q)
            if why:
                self.reason = why
                self.state = 'done'
                return
            self.q0, self.t0, self.stamp0 = q, now, stamp
            self.stack.open()
            self.state = 'run'
            self.get_logger().info(
                f'{self.experiment} on {self.joint} (DM-J{self.motor}) from {q:+.3f} rad: '
                f'{self.plan.duration:.0f} s, travel {self.plan.travel:.2f} rad, speed limit {self.speed_limit:g} rad/s')
        t = now - self.t0

        # Every joint damped at its position; the joint under test follows the plan.
        cq, cdq, ckp, ckd = pos.copy(), np.zeros_like(pos), np.zeros_like(pos), self.damping.copy()
        if self.state == 'run':
            why = self.check(q, dq)
            if why:
                self.reason = why
                self.get_logger().error(f'aborted at {t:.2f} s: {why}; damping')
                self.state, self.end_t = 'abort', t + 1.0
            elif t >= self.plan.duration:
                self.state, self.end_t = 'finish', t + 0.5
            else:
                (dq_off, dq_ff, kp, kd), self.label = self.plan.at(t)
                cq[self.j], cdq[self.j], ckp[self.j], ckd[self.j] = self.q0 + dq_off, dq_ff, kp, kd
        if self.state in ('finish', 'abort'):
            self.label = self.state
            if t >= self.end_t:
                self.state = 'done'
                self.stack.close()
                return
        self.stack.publish(cq, cdq, ckp, ckd, np.zeros_like(pos), np.zeros(len(self.stack.wheel_joints)))
        pub = time.time() - self.t0
        extra = self.extra.get(self.joint, {})
        self.rows.append((t, stamp - self.stamp0, pub, self.label, cq[self.j], cdq[self.j], ckp[self.j],
                          ckd[self.j], q, dq, tau, extra.get('temperature', float('nan')),
                          extra.get('temperature_driver', float('nan'))))

    def start_check(self, q):
        others = self.stack.other_publishers()
        if others:
            return f'something else sends to {", ".join(others)}'
        if abs(q) + self.travel_limit > MAX_POSITION:
            return (f'{self.joint} is at {q:+.2f} rad; the run reaches {self.travel_limit:.2f} rad from there, '
                    f'past the driver\'s +-{MAX_POSITION:g} rad')
        extra = self.extra.get(self.joint, {})
        if extra.get('error', 0.0):
            return f'motor fault {int(extra["error"])}'
        hot = max(extra.get('temperature', 0.0), extra.get('temperature_driver', 0.0))
        if hot >= MAX_TEMPERATURE:
            return f'{hot:.0f} C'
        return ''

    def write(self):
        if not self.rows:
            return None
        os.makedirs(self.out_dir, exist_ok=True)
        stamp = time.strftime('%Y%m%d-%H%M%S', time.localtime(self.t0))
        path = os.path.join(self.out_dir, f'{stamp}_{self.experiment}_{self.joint}.csv')
        meta = dict(experiment=self.experiment, joint=self.joint, motor=self.motor, q0=self.q0,
                    start=self.t0, stamp0=self.stamp0, host=socket.gethostname(), params=self.params,
                    travel_limit=self.travel_limit, speed_limit=self.speed_limit,
                    plan_duration=self.plan.duration, aborted=self.reason,
                    controllers=self.stack.describe())
        with open(path, 'w', newline='') as f:
            f.write('# ' + json.dumps(meta) + '\n')
            w = csv.writer(f)
            w.writerow(COLUMNS)
            for r in self.rows:
                w.writerow([r[3] if i == 3 else f'{r[i]:.6g}' for i in range(len(COLUMNS))])
        return path


def run_one(experiment, joint, motor, out_dir):
    node = Bench(experiment, joint, motor, out_dir)
    first_state = time.time() + 5.0
    deadline = time.time() + node.plan.duration + 30.0
    try:
        while rclpy.ok() and node.state != 'done' and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.state == 'wait' and time.time() > first_state:
                node.reason = 'no joint_states for 5 s: is the robot stack running in this ROS domain?'
                break
    finally:
        if node.stack.is_open:
            node.stack.close()
        path = node.write()
        reason = node.reason
        node.destroy_node()
    if path:
        print(f'{experiment}: {path}' + (f'  (aborted: {reason})' if reason else ''), flush=True)
    elif reason:
        print(f'{experiment}: not run: {reason}', flush=True)
    return path, reason


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('experiment', choices=EXPERIMENTS + ('all',))
    ap.add_argument('joint')
    ap.add_argument('--motor', choices=tuple(PROFILES), help='default: from the joint (J4 = 4310)')
    ap.add_argument('--out', default='/experiments/bench', help='directory for the CSV files')
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])
    motor = args.motor or motor_of(args.joint)
    rclpy.init()
    try:
        for experiment in EXPERIMENTS if args.experiment == 'all' else (args.experiment,):
            path, reason = run_one(experiment, args.joint, motor, args.out)
            if reason or not path:
                raise SystemExit(1)
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
