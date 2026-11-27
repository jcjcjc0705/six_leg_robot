"""Stance in lockstep with the PD outside Isaac: does the robot stand, and does it stay still?

Drive kp = kd = 0; every physics step (simulate_steps, 1 frame = 5 ms) the PD torque of
stand.py's stance and gains is computed here from /isaac/joint_states and sent as effort. Wheels
get kd 1 velocity hold. Stiffness ramps in over 0.5 s of sim time. Prints body height from
/isaac/odom and the largest joint speed in the last 0.5 s (a still robot is near 0).

Run (docs/ARCHITECTURE.md 6.1):
  1. Isaac Sim started without the system ROS 2 sourced, with ROS_DOMAIN_ID set to the containers'
     domain; Extension Manager: enable isaacsim.ros2.sim_control. Open sim_isaac/scene_lockstep.usda
     and do NOT press Play (stepping needs it paused).
  2. docker/scripts/dev.sh, then in the dev container:
       apt-get update && apt-get install -y ros-jazzy-simulation-interfaces
       python3 /sim_isaac/lockstep_tests/stance.py [sim seconds]
"""
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from simulation_interfaces.action import SimulateSteps

DIRECT, BELT, WRIST = (100.0, 5.0), (200.0, 20.0), (10.0, 0.5)
SIM_SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0


def target(j):
    """(q*, kp, kd) for joint j, as in stand.py."""
    if j.endswith('_wheel'):
        return 0.0, 0.0, 1.0
    if j.startswith('base_'):
        return 0.0, *DIRECT
    if '3_gripper' in j:
        return math.radians(-180.0), *WRIST
    if j[-1] == '4' or j.endswith('lf4') or '3_' in j and j.split('_')[-1][-1] == '4':
        return 0.0, *WRIST
    return math.radians(-45.0), *BELT


class Stance(Node):
    def __init__(self):
        super().__init__('stance_lockstep')
        self.js, self.z = None, None
        self.create_subscription(JointState, '/isaac/joint_states', lambda m: setattr(self, 'js', m), 10)
        self.create_subscription(Odometry, '/isaac/odom', lambda m: setattr(self, 'z', m.pose.pose.position.z), 10)
        self.cmd = self.create_publisher(JointState, '/isaac/joint_command', 10)
        self.gains = self.create_publisher(JointState, '/isaac/joint_gains', 10)
        self.act = ActionClient(self, SimulateSteps, '/simulate_steps')

    def spin_for(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.001)

    def step(self):
        f = self.act.send_goal_async(SimulateSteps.Goal(steps=1))
        rclpy.spin_until_future_complete(self, f, timeout_sec=10)
        r = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, r, timeout_sec=10)


def main():
    rclpy.init()
    n = Stance()
    n.act.wait_for_server(timeout_sec=30)
    while n.js is None:
        n.step()
        n.spin_for(0.05)
    names = list(n.js.name)
    print('limb J4 joints treated as WRIST gains:', [j for j in names if target(j)[1] == WRIST[0]], flush=True)
    zero = JointState(name=names, position=[0.0] * len(names), velocity=[0.0] * len(names),
                      effort=[1000.0] * len(names))
    for _ in range(3):
        n.gains.publish(zero)
        n.spin_for(0.02)
    z0 = n.z
    steps = int(SIM_SECONDS / 0.005)
    vmax_tail = {}
    t0 = time.monotonic()
    for k in range(steps):
        ramp = min(1.0, k * 0.005 / 0.5)
        q = dict(zip(n.js.name, n.js.position))
        dq = dict(zip(n.js.name, n.js.velocity))
        tau = []
        for j in names:
            qs, kp, kd = target(j)
            tau.append(ramp * kp * (qs - q[j]) - kd * dq[j])
        n.cmd.publish(JointState(name=names, position=[q[j] for j in names],
                                 velocity=[0.0] * len(names), effort=tau))
        n.spin_for(0.002)
        n.step()
        n.spin_for(0.004)
        if any(math.isnan(v) for v in n.js.position):
            print(f'NaN at step {k}', flush=True)
            break
        if k * 0.005 >= SIM_SECONDS - 0.5:
            for j, v in zip(n.js.name, n.js.velocity):
                vmax_tail[j] = max(vmax_tail.get(j, 0.0), abs(v))
        if k % 100 == 99:
            print(f'  sim {(k + 1) * 0.005:4.2f} s: body z {n.z:+.3f} m', flush=True)
    wall = time.monotonic() - t0
    top = sorted(((j, v) for j, v in vmax_tail.items() if not j.endswith('_wheel')), key=lambda kv: -kv[1])[:6]
    print(f'body z {z0:+.3f} -> {n.z:+.3f} m; {steps} steps in {wall:.1f} s wall '
          f'({SIM_SECONDS / wall:.2f}x real time); fastest joints in the last 0.5 s: '
          + ', '.join(f'{j} {v:.2f} rad/s' for j, v in top), flush=True)
    n.gains.publish(JointState(name=names, position=[20.0] * len(names),
                               velocity=[1.0] * len(names), effort=[1000.0] * len(names)))
    n.spin_for(0.1)


if __name__ == '__main__':
    main()
