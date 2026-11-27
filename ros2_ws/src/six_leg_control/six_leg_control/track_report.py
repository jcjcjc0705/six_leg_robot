"""How well a gait policy followed its track in Isaac Sim (the step gate, clock:=steps): the same
numbers as sim_isaaclab's eval_gait.py, so a policy can be compared between Isaac Lab and Isaac Sim.

    ros2 run six_leg_control track_report /experiments/<policy>.onnx [--out report.json]
    (on the simulation's ROS domain; start it before experiment start)

Desktop only: it reads the simulation's own body pose from <prefix>/step_state (docs/ARCHITECTURE.md
6.1). It waits for the policy_runner of the namespace (/sim) to announce its track's start
(track_step, the physics step of the policy's first step), takes the state every `every` physics
steps from there (the policy's steps: the state of row n is at track_step + every * n) up to the
track's end, and reports, in the track's frame (the base's pose at the start is the track's start):

  completed   the track's end reached with no tilt over 35 deg
  distance    how far the base got along x, as a share of the track's distance
  xy, z       the base's mean distance from the track's position and mean height error, m, over the
              main phases (the height above --ground_z, the scene's ground: 0 in test04)
  yaw         the base's mean |heading error| over the main phases, deg
  joints      the 24 joints' mean |q - q_ref| over the main phases, rad, wrists excluded
  tilt        the largest tilt, deg

--out writes them as JSON with the path (t, x, y, z, yaw, tilt per row) next to the track's.
"""
import argparse
import collections
import json
import math
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray, String

from .experiment import READY_QOS, READY_TOPIC
from .policy import Policy
from .steps import ROOT

FALL_TILT = 35.0      # deg: Isaac Lab's bad_orientation (0.61 rad)


def yaw_tilt(quat):
    x, y, z, w = quat
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    up_z = 1.0 - 2.0 * (x * x + y * y)                 # the body's z axis, world z component
    return yaw, math.degrees(math.acos(max(-1.0, min(1.0, up_z))))


class Report(Node):
    def __init__(self, args):
        super().__init__('track_report')
        self.policy = Policy(args.policy)
        if self.policy.track is None:
            raise RuntimeError(f'{args.policy} has no track (not a gait policy)')
        self.track = self.policy.track
        self.every = int(round(args.physics_hz / self.policy.rate))
        self.namespace = args.namespace
        self.ground_z = args.ground_z
        self.lock = threading.Lock()
        self.names = None
        self.k0 = None
        self.rows = collections.OrderedDict()   # physics step k (the policy's) -> (position, orientation xyzw, q by joint)
        self.done = threading.Event()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, args.prefix + '/step_names', self.on_names, latched)
        self.create_subscription(Float64MultiArray, args.prefix + '/step_state', self.on_state, 100)
        self.create_subscription(String, READY_TOPIC, self.on_ready, READY_QOS)

    def on_names(self, msg):
        self.names = json.loads(msg.data)

    def on_ready(self, msg):
        info = json.loads(msg.data)
        if info.get('kind') != 'policy' or info.get('namespace') != self.namespace:
            return
        k = info.get('track_step')
        with self.lock:
            if k is not None and self.k0 is None:
                self.k0 = int(k)
                self.get_logger().info(f'track started at physics step {self.k0}')

    def on_state(self, msg):
        d = np.asarray(msg.data, float)
        if self.names is None:
            return
        n_j = len(self.names)
        if len(d) != 2 + 2 * n_j + ROOT:
            return
        k = int(d[0])
        if k % self.every:
            return                                   # the policy computes on every `every`-th step
        body = 2 + 2 * n_j
        with self.lock:
            self.rows[k] = (d[body:body + 3].copy(), d[body + 3:body + 7].copy(), dict(zip(self.names, d[2:2 + n_j])))
            # before the start is known keep the last 10 s: the announcement can come after the first rows
            while self.rows and next(iter(self.rows)) < k - 2000 and (self.k0 is None or next(iter(self.rows)) < self.k0):
                self.rows.popitem(last=False)
            if self.k0 is not None and k >= self.k0 + self.every * (self.track.length - 1):
                self.done.set()

    def result(self):
        t, pol = self.track, self.policy
        with self.lock:
            k0 = self.k0
            rows = [self.rows.get(k0 + self.every * n) for n in range(t.length)]
        if rows[0] is None:
            raise RuntimeError('no state at the track\'s start')
        p0, q0, _ = rows[0]
        yaw0, _ = yaw_tilt(q0)
        c, s = math.cos(yaw0), math.sin(yaw0)
        spec = t.spec
        phases = spec['phases'] + [[t.length / pol.rate, 'end']]
        main = [(a, phases[i + 1][0]) for i, (a, name) in enumerate(phases[:-1]) if name in spec['main_phases']]
        no_wrist = [j for j in pol.joints if '_gripper_' not in j]
        cols = [pol.joints.index(j) for j in no_wrist]
        path, sums, count, tilt_max, fell_at, x_end = [], np.zeros(4), 0, 0.0, None, float('nan')
        for n, row in enumerate(rows):
            if row is None:
                continue
            p, quat, q = row
            yaw, tilt = yaw_tilt(quat)
            dx, dy = p[0] - p0[0], p[1] - p0[1]
            x, y = t.body[0, 0] + c * dx + s * dy, t.body[0, 1] - s * dx + c * dy
            z = p[2] - self.ground_z
            yaw = math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0))
            path.append([n / pol.rate, x, y, z, yaw, tilt])
            tilt_max = max(tilt_max, tilt)
            if tilt > FALL_TILT and fell_at is None:
                fell_at = n / pol.rate
            if fell_at is None:
                x_end = x
            tn = n / pol.rate
            if fell_at is None and n > 0 and any(a <= tn < b for a, b in main):
                qq = np.array([q[j] for j in no_wrist])
                sums += [math.hypot(x - t.body[n, 0], y - t.body[n, 1]), z - t.body[n, 2], abs(yaw),
                         float(np.mean(np.abs(qq - t.q[n, cols])))]
                count += 1
        missing = sum(r is None for r in rows)
        m = sums / max(count, 1)
        return {
            'policy': spec.get('gait'), 'rows': t.length, 'missing_rows': missing,
            'completed': fell_at is None and missing == 0,
            'distance': (x_end - t.body[0, 0]) / t.distance if t.distance else float('nan'),
            'xy': m[0], 'z': m[1], 'yaw': math.degrees(m[2]), 'joints': m[3], 'tilt': tilt_max,
            'fall_at': fell_at, 'track_step': k0, 'start_height': float(p0[2] - self.ground_z),
        }, path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('policy', help='the gait policy (.onnx) the runner of the namespace runs')
    ap.add_argument('--namespace', default='/sim', help='the policy_runner\'s namespace (default /sim)')
    ap.add_argument('--prefix', default='/isaac', help='the step gate\'s topics (default /isaac)')
    ap.add_argument('--physics_hz', type=float, default=200.0)
    ap.add_argument('--ground_z', type=float, default=0.0, help='the ground\'s height in the scene\'s world (default 0)')
    ap.add_argument('--timeout', type=float, default=0.0, help='s to wait for the track to end (default: '
                    'its length + 120 s)')
    ap.add_argument('--out', help='write the report and the path as JSON')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = Report(args)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    timeout = args.timeout or node.track.length / node.policy.rate + 120.0
    node.get_logger().info(f'waiting for {node.namespace}\'s policy_runner to start the track '
                           f'({node.track.length} rows, {node.track.length / node.policy.rate:.1f} s)')
    if not node.done.wait(timeout):
        node.get_logger().error('the track did not end in time' if node.k0 is not None else 'the track never started')
        if node.k0 is None:
            raise SystemExit(1)
    time.sleep(0.2)
    report, path = node.result()
    line = (f'{report["policy"]}: completed {"yes" if report["completed"] else "no"}, distance {100 * report["distance"]:.0f} %, '
            f'xy {100 * report["xy"]:.1f} cm, z {100 * report["z"]:+.1f} cm, yaw {report["yaw"]:.1f} deg, '
            f'joints {report["joints"]:.3f} rad, tilt {report["tilt"]:.1f} deg'
            + (f', fell at {report["fall_at"]:.1f} s' if report['fall_at'] is not None else '')
            + (f', {report["missing_rows"]} rows missing' if report['missing_rows'] else ''))
    print(line, flush=True)
    if args.out:
        t = node.track
        with open(args.out, 'w') as f:
            json.dump({'report': report, 'path': path, 'track': t.body.tolist()}, f)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
