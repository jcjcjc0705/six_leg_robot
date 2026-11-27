"""Stance check in Isaac Sim: hold test04's stance through ros2_control and report body height.

    docker/scripts/dev.sh                 # then, in the dev container:
    python3 /sim_isaac/stand.py 20

The argument is how many seconds to run (default 12). Publishes MitCommand to every limb's
mit_controller at 50 Hz and prints body height from /isaac/odom and the joint errors every 2 s.
Stance and gains from test_six_leg/six_leg_test (test04.py use_model + gains.py): yaw 100/5,
hip & knee (belt) 200/20, J4 & wrist 10/0.5; J2 = J3 = -45 deg on every limb, wrist -180 deg,
everything else 0. Stiffness ramps in over 2 s. Simulation only: these targets and gains are
for the simulated robot, not for hardware.

In this stance the grippers reach the ground too, so the arms carry part of the body and the
wrists (DM-J4310, 3 N*m) get pushed off their target. The body height is /isaac/odom's, which
counts from where the odometry first ran: it differs by a few cm between scenes, so compare
heights within one scene only (docs/ARCHITECTURE.md 12, 2026-11-24).
"""
import math
import sys
import time

import rclpy
from mit_msgs.msg import MitCommand
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

DIRECT, BELT, WRIST = (100.0, 5.0), (200.0, 20.0), (10.0, 0.5)
LIMBS = {}
for g in ('lf', 'lr', 'rf', 'rr'):
    LIMBS[g] = [('base_leg_' + g, 0.0, DIRECT), (f'leg_{g}1_{g}2', -45.0, BELT),
                (f'leg_{g}2_{g}3', -45.0, BELT), (f'leg_{g}3_{g}4', 0.0, WRIST)]
for s in ('l', 'r'):
    LIMBS['arm_' + s] = [('base_arm_' + s, 0.0, DIRECT), (f'arm_{s}1_{s}2', -45.0, BELT),
                         (f'arm_{s}2_{s}3', -45.0, BELT), (f'arm_{s}3_gripper_{s}', -180.0, WRIST)]


class Stand(Node):
    def __init__(self, seconds):
        super().__init__('stand_check')
        self.seconds = seconds
        self.pubs = {limb: self.create_publisher(MitCommand, f'/mit_controller_{limb}/commands', 10)
                     for limb in LIMBS}
        self.z = self.z0 = None
        self.q = {}
        self.create_subscription(Odometry, '/isaac/odom', self.on_odom, 10)
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.t0 = time.monotonic()
        self.n = 0
        self.create_timer(0.02, self.tick)

    def on_odom(self, m):
        self.z = m.pose.pose.position.z
        if self.z0 is None:
            self.z0 = self.z

    def on_js(self, m):
        self.q = dict(zip(m.name, m.position))

    def tick(self):
        t = time.monotonic() - self.t0
        ramp = min(1.0, t / 2.0)  # stiffness ramps in over 2 s so the robot doesn't jump
        for limb, joints in LIMBS.items():
            msg = MitCommand()
            msg.joint_names = [j for j, _, _ in joints]
            msg.position = [math.radians(deg) for _, deg, _ in joints]
            msg.velocity = [0.0] * len(joints)
            msg.kp = [ramp * kp for _, _, (kp, _) in joints]
            msg.kd = [kd for _, _, (_, kd) in joints]
            msg.effort = [0.0] * len(joints)
            self.pubs[limb].publish(msg)
        self.n += 1
        if self.n % 100 == 0 and self.q:
            errs = {j: self.q[j] - math.radians(deg) for js in LIMBS.values() for j, deg, _ in js if j in self.q}
            worst = max(errs, key=lambda j: abs(errs[j]))
            z = float('nan') if self.z is None else self.z
            z0 = float('nan') if self.z0 is None else self.z0
            self.get_logger().info(
                f't={t:4.1f}s body z {z:.3f} m (start {z0:.3f}); mean |err| '
                f'{sum(abs(e) for e in errs.values()) / len(errs):.3f} rad, worst {worst} {errs[worst]:+.3f}')
        if t >= self.seconds:
            raise SystemExit


def main():
    rclpy.init()
    node = Stand(float(sys.argv[1]) if len(sys.argv) > 1 else 12.0)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass


if __name__ == '__main__':
    main()
