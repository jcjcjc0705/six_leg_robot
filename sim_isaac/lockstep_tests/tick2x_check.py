"""2x graph tick check: the PD outside Isaac, answered on every new physics state.

Isaac plays scene_tick2x.usda (physics 200 Hz, frames 400 Hz, subscribers keep 1). For every new
state on /isaac/joint_states (a state repeated by the second tick of a step is skipped) this node
computes stand.py's stance PD with drive kp = kd = 0, adds a random +-0.5 N*m step on base_leg_lf,
and publishes the efforts. Then it reports:
  - command delay: how many steps after a command Isaac reports it as the applied effort
    (1.00 = applied on the very next physics step, no delay added; isaac_motor_control's check),
  - speed: sim time over wall time,
  - the stance: body height and the fastest joint over the last second.

Isaac's reported effort is the load the joint carries, not the command, so the delay is read from
the probe joint's response: a random +-KICK step on a joint in the air (base_arm_l) should change
its speed on the very next step (correlation peak at "extra delay +0").

Run (docs/ARCHITECTURE.md 6.1): Isaac Sim opens sim_isaac/scene_tick2x.usda; start this first,
then press Play (either order works). In the dev container (docker/scripts/dev.sh):
    python3 /sim_isaac/lockstep_tests/tick2x_check.py [new states, default 2000] [kick N*m, default 0.5]
Measured 2026-11-18, no window: 0.24x real time, no extra delay with a 2 N*m kick.
"""
import math
import random
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

DIRECT, BELT, WRIST = (100.0, 5.0), (200.0, 20.0), (10.0, 0.5)
PROBE = 'base_arm_l'   # in the air: only the PD and the kick act on it
STEPS = int(sys.argv[1]) if len(sys.argv) > 1 else 2000
KICK = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5


def target(j):
    if j.endswith('_wheel'):
        return 0.0, 0.0, 1.0
    if j.startswith('base_'):
        return 0.0, *DIRECT
    if '3_gripper' in j:
        return math.radians(-180.0), *WRIST
    if j[-1] == '4':
        return 0.0, *WRIST
    return math.radians(-45.0), *BELT


class Check(Node):
    def __init__(self):
        super().__init__('tick2x_check')
        self.cmd = self.create_publisher(JointState, '/isaac/joint_command', 1)
        self.gains = self.create_publisher(JointState, '/isaac/joint_gains', 1)
        self.create_subscription(JointState, '/isaac/joint_states', self.on_js, 10)
        self.create_subscription(Odometry, '/isaac/odom', lambda m: setattr(self, 'z', m.pose.pose.position.z), 10)
        self.z = float('nan')
        self.last_q = None
        self.k = 0
        self.rows = []        # (k, sim stamp, wall in, wall out, command on PROBE, reported effort on PROBE)
        self.speeds = []      # (k, max |dq| over non-wheel joints)
        self.names = None
        self.rng = random.Random(1)
        self.dups = 0
        self.x = 0.0

    def on_js(self, m):
        t_in = time.monotonic()
        q = tuple(m.position)
        if q == self.last_q:
            self.dups += 1
            return
        self.last_q = q
        if self.names is None:
            self.names = list(m.name)
            g = JointState(name=self.names, position=[0.0] * len(self.names),
                           velocity=[0.0] * len(self.names), effort=[1000.0] * len(self.names))
            self.gains.publish(g)
        pos = dict(zip(m.name, m.position))
        vel = dict(zip(m.name, m.velocity))
        eff = dict(zip(m.name, m.effort))
        ramp = min(1.0, self.k * 0.005 / 0.5)
        tau = []
        probe_cmd = 0.0
        for j in self.names:
            qs, kp, kd = target(j)
            t = ramp * kp * (qs - pos[j]) - kd * vel[j]
            if j == PROBE:
                self.x = self.rng.choice((-KICK, KICK))
                t += self.x
                probe_cmd = t
            tau.append(t)
        self.cmd.publish(JointState(name=self.names, position=[pos[j] for j in self.names],
                                    velocity=[0.0] * len(self.names), effort=tau))
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.rows.append((self.k, stamp, t_in, time.monotonic(), probe_cmd, eff[PROBE], self.x, vel[PROBE]))
        self.speeds.append((self.k, max(abs(vel[j]) for j in self.names if not j.endswith('_wheel'))))
        if self.k % 20 == 0:   # gains again now and then, in case the first was dropped
            self.gains.publish(JointState(name=self.names, position=[0.0] * len(self.names),
                                          velocity=[0.0] * len(self.names), effort=[1000.0] * len(self.names)))
        self.k += 1


def main():
    rclpy.init()
    n = Check()
    print('waiting for /isaac/joint_states ...', flush=True)
    t_wait = time.monotonic()
    while n.k == 0:
        rclpy.spin_once(n, timeout_sec=0.1)
    print(f'first state after {time.monotonic() - t_wait:.1f} s', flush=True)
    while n.k < STEPS:
        rclpy.spin_once(n, timeout_sec=0.1)
    rows = n.rows[200:]             # skip the first second (spawn, fall, ramp)
    cmd = {r[0]: r[4] for r in rows}
    rep = {r[0]: r[5] for r in rows}
    print(f'{len(n.rows)} new states, {n.dups} repeated ones skipped', flush=True)
    # The random +-0.5 N*m on PROBE, decided at state k, should change PROBE's speed between
    # states k+1+e and k+e, where e is the delay added on top of the one physics step a ZOH
    # command needs anyway (e = 0: isaac_motor_control's "1.00 steps").
    x = {r[0]: r[6] for r in rows}
    v = {r[0]: r[7] for r in rows}
    import statistics as stt
    for e in range(-1, 4):
        a = [x[k] for k in x if k + 1 + e in v and k + e in v]
        b = [v[k + 1 + e] - v[k + e] for k in x if k + 1 + e in v and k + e in v]
        print(f'  extra delay {e:+d} steps: correlation of the kick with the speed change {stt.correlation(a, b):+.3f}', flush=True)
    sim = rows[-1][1] - rows[0][1]
    wall = rows[-1][2] - rows[0][2]
    print(f'speed: {sim:.2f} s of sim in {wall:.2f} s wall = {sim / wall:.2f}x real time '
          f'({1e3 * wall / (len(rows) - 1):.1f} ms wall per 5 ms step)', flush=True)
    lat = sorted(r[3] - r[2] for r in rows)
    print(f'node compute: median {1e3 * lat[len(lat) // 2]:.2f} ms, p99 {1e3 * lat[int(len(lat) * .99)]:.2f} ms', flush=True)
    gaps = sorted(rows[i + 1][2] - rows[i][3] for i in range(len(rows) - 1))
    print(f'from our answer to the next state: median {1e3 * gaps[len(gaps) // 2]:.1f} ms, '
          f'min {1e3 * gaps[0]:.1f} ms', flush=True)
    tail = [s for k, s in n.speeds if k >= STEPS - 200]
    print(f'stance: body z {n.z:+.3f} m; fastest non-wheel joint over the last second {max(tail):.2f} rad/s', flush=True)
    names = n.names
    n.gains.publish(JointState(name=names, position=[20.0] * len(names), velocity=[1.0] * len(names),
                               effort=[1000.0] * len(names)))
    t_end = time.monotonic() + 0.2
    while time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.01)


if __name__ == '__main__':
    main()
