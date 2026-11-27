"""Test only: the RL policy stand-in for the step-gate benchmark.

Every 4th physics step (50 Hz in sim time) it builds the observation of ARCHITECTURE 8 (body angular
velocity and gravity direction from the gate's root state, q, dq, last action, velocity command),
runs an MLP of a usual locomotion size (81 -> 512 -> 256 -> 128 -> 24, ELU, random weights) and
publishes MIT targets on /policy/mit: q* = stance + 0.05 * tanh(action), the stance gains of
stand.py, wheels at 0 rad/s. Random weights only wiggle the joints a little around the stance; the
point is the compute and the message traffic, not the gait.
"""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

DIRECT, BELT, WRIST = (100.0, 5.0), (200.0, 20.0), (10.0, 0.5)
DECIMATION = 4


def target(j):
    if j.startswith('base_'):
        return 0.0, *DIRECT
    if '3_gripper' in j:
        return math.radians(-180.0), *WRIST
    if j[-1] == '4':
        return 0.0, *WRIST
    return math.radians(-45.0), *BELT


def quat_rotate_inverse(qxyzw, v):
    x, y, z, w = qxyzw
    qv = np.array([x, y, z])
    return v * (2 * w * w - 1) - np.cross(qv, v) * 2 * w + qv * (2 * np.dot(qv, v))


def main():
    rclpy.init()
    node = Node('policy_standin')
    pub = node.create_publisher(Float64MultiArray, '/policy/mit', 1)
    rng = np.random.default_rng(3)
    sizes = [81, 512, 256, 128, 24]
    W = [(rng.normal(0, 1 / math.sqrt(a), (a, b)), np.zeros(b)) for a, b in zip(sizes[:-1], sizes[1:])]
    S = {'names': None, 'last': None, 'times': []}

    def on_names(m):
        if S['names'] is None:
            names = json.loads(m.data)
            S['names'] = names
            S['dm'] = [i for i, n in enumerate(names) if not n.endswith('_wheel')]
            S['wheel'] = [i for i, n in enumerate(names) if n.endswith('_wheel')]
            S['stance'] = np.array([target(names[i])[0] for i in S['dm']])
            S['kp'] = np.array([target(names[i])[1] for i in S['dm']])
            S['kd'] = np.array([target(names[i])[2] for i in S['dm']])
            S['last'] = np.zeros(len(S['dm']))
            # Something to hold before the first policy step.
            pub.publish(Float64MultiArray(data=[-1.0] + S['stance'].tolist() + S['kp'].tolist() + S['kd'].tolist()
                                          + [0.0] * len(S['wheel'])))

    def on_state(m):
        if S['names'] is None:
            return
        d = m.data
        k = int(d[0])
        if k % DECIMATION:
            return
        t0 = time.perf_counter()
        n = len(S['names'])
        q = np.array(d[2:2 + n]); dq = np.array(d[2 + n:2 + 2 * n])
        root = np.array(d[2 + 2 * n:2 + 2 * n + 7]); rv = np.array(d[2 + 2 * n + 7:2 + 2 * n + 13])
        quat = root[3:7]                                    # x, y, z, w
        ang_b = quat_rotate_inverse(quat, rv[3:6])
        grav_b = quat_rotate_inverse(quat, np.array([0.0, 0.0, -1.0]))
        dm = S['dm']
        obs = np.concatenate([ang_b, grav_b, q[dm], dq[dm], S['last'], np.zeros(3)])
        h = obs
        for i, (w, b) in enumerate(W):
            h = h @ w + b
            if i < len(W) - 1:
                h = np.where(h > 0, h, np.expm1(h))         # ELU
        a = np.tanh(h)
        S['last'] = a
        qs = S['stance'] + 0.05 * a
        pub.publish(Float64MultiArray(data=[float(k)] + qs.tolist() + S['kp'].tolist() + S['kd'].tolist()
                                      + [0.0] * len(S['wheel'])))
        S['times'].append(time.perf_counter() - t0)
        if len(S['times']) == 500:
            t = sorted(S['times']); S['times'] = []
            node.get_logger().info(f'policy step: median {1e3 * t[250]:.3f} ms, p99 {1e3 * t[495]:.3f} ms')

    node.create_subscription(String, '/isaac/step_names', on_names, 1)
    node.create_subscription(Float64MultiArray, '/isaac/step_state', on_state, 1)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
