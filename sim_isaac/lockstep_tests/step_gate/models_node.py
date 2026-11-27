"""The model side of the step-gate benchmark, as close to the final scheme as we can get today.

Per physics step (every /isaac/step_state from the gate inside Isaac) it computes, for all joints:
  - DM joints: the NSSM motor model, numpy port of actuator_model's ActuatorRuntime, using the
    synthetic_demo package (the only trained one; real motor data doesn't exist yet). Its residual on
    the ideal MIT torque is clamped to +-RESIDUAL_CLAMP so a model trained on another actuator can't
    throw the robot around: the compute is real, the dynamics stay sane.
  - the mechanism model: a stand-in MLP per joint ([q, dq, tau] -> [torque residual, damping]),
    random weights, small output (belt and bearing friction will be learned later, ARCHITECTURE 6.5).
  - wheels: the OID response stand-in (delay, ramp, decay) driving a velocity loop.
then publishes [k, efforts..., dampings...] on /isaac/step_command, answering step k.

MIT commands come from the policy stand-in (policy_node.py) on /policy/mit at 50 Hz; the newest is
held between updates, as the real motor holds its targets between CAN frames.

    python3 models_node.py            # run
    python3 models_node.py --check    # compare one numpy NSSM step with the torch reference
"""
import json
import sys
import time

import numpy as np

import os
HERE = os.environ.get('GATE_DIR', os.path.dirname(os.path.abspath(__file__)))   # nssm_synthetic.npz lives here
TORQUE_LIMIT = 40.0
RESIDUAL_CLAMP = 1.0       # N*m
WHEEL_KD = 1.0             # N*m*s/rad, velocity loop of the wheel stand-in
WHEEL_ACCEL = 20.0         # rad/s^2 (bringup default)
WHEEL_DELAY_STEPS = 16     # 80 ms (dynamic model deck p.99)
DT = 0.005


class NumpyNSSM:
    """actuator_model.runtime.ActuatorRuntime, one row per call, in numpy."""

    def __init__(self, path, count):
        w = dict(np.load(path))
        self.w = w
        self.state_dim = w['stage_electrical.f_net.4.weight'].shape[0]
        self.raw_dim = 7
        feat = w['u_mean'].shape[0]
        self.history_window = feat // self.raw_dim
        self.history_size = self.raw_dim * (self.history_window - 1)
        self.count = count
        self.reset()

    def reset(self):
        self.state = np.zeros((self.count, 2 * self.state_dim + self.history_size))

    def _stage(self, name, u, x):
        w = self.w
        a = 1.0 / (1.0 + np.exp(-w[name + '.alpha_raw'][0]))
        g = np.tanh(x @ w[name + '.g_net.0.weight'].T + w[name + '.g_net.0.bias'])
        y = g @ w[name + '.g_net.2.weight'].T + w[name + '.g_net.2.bias'] + u @ w[name + '.d_net.weight'].T
        h = np.concatenate([x, u], axis=1)
        h = np.tanh(h @ w[name + '.f_net.0.weight'].T + w[name + '.f_net.0.bias'])
        h = np.tanh(h @ w[name + '.f_net.2.weight'].T + w[name + '.f_net.2.bias'])
        f = h @ w[name + '.f_net.4.weight'].T + w[name + '.f_net.4.bias']
        return y, (1.0 - a) * x + a * f

    def step(self, cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel):
        tau_mit = np.clip(kp * (cmd_pos - pos) + kd * (cmd_vel - vel) + tau_ff, -TORQUE_LIMIT, TORQUE_LIMIT)
        raw = np.stack([cmd_pos - pos, cmd_vel - vel, vel, kp, kd, tau_ff, tau_mit], axis=1)
        sd = self.state_dim
        xe, xm = self.state[:, :sd], self.state[:, sd:2 * sd]
        stacked = np.concatenate([raw, self.state[:, 2 * sd:]], axis=1)
        history = stacked[:, :self.history_size]
        u = (stacked - self.w['u_mean']) / self.w['u_std']
        re, xe = self._stage('stage_electrical', u, xe)
        ro, xm = self._stage('stage_mechanical', np.concatenate([u, re], axis=1), xm)
        r_std, r_mean = self.w['r_std'], self.w['r_mean']
        tau_motor = tau_mit + re[:, 0] * r_std[0] + r_mean[0]
        tau_output = tau_mit + ro[:, 0] * r_std[1] + r_mean[1]
        self.state = np.concatenate([xe, xm, history], axis=1)
        return tau_output, tau_motor, tau_mit


class MechanismStandIn:
    """Random MLP per joint: [q, dq, tau] -> [torque residual, damping], small outputs."""

    def __init__(self, count, seed=2):
        rng = np.random.default_rng(seed)
        self.w1 = rng.normal(0, 0.5, (3, 64)); self.b1 = np.zeros(64)
        self.w2 = rng.normal(0, 0.2, (64, 64)); self.b2 = np.zeros(64)
        self.w3 = rng.normal(0, 0.05, (64, 2)); self.b3 = np.zeros(2)

    def step(self, q, dq, tau):
        h = np.tanh(np.stack([q, dq, tau / 10.0], axis=1) @ self.w1 + self.b1)
        h = np.tanh(h @ self.w2 + self.b2)
        o = h @ self.w3 + self.b3
        return 0.05 * np.tanh(o[:, 0]), 0.01 * (1.0 + np.tanh(o[:, 1]))   # +-0.05 N*m, 0-0.02 N*m*s/rad


class WheelStandIn:
    """OID response: command delayed, then ramped at WHEEL_ACCEL; a velocity loop follows it."""

    def __init__(self, count):
        self.count = count
        self.reset()

    def reset(self):
        self.queue = [np.zeros(self.count)] * WHEEL_DELAY_STEPS
        self.target = np.zeros(self.count)

    def step(self, v_cmd, v):
        self.queue.append(v_cmd.copy())
        delayed = self.queue.pop(0)
        self.target += np.clip(delayed - self.target, -WHEEL_ACCEL * DT, WHEEL_ACCEL * DT)
        return WHEEL_KD * (self.target - v)


def check():
    ref = np.load(HERE + '/nssm_ref.npz')
    a = ref['args']
    m = NumpyNSSM(HERE + '/nssm_synthetic.npz', a.shape[1])
    out, mot, _ = m.step(*a)
    print('max |numpy - torch| tau_output', np.abs(out - ref['out']).max(), 'tau_motor', np.abs(mot - ref['mot']).max(),
          'state', np.abs(m.state - ref['st2']).max())


def main():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray, String

    rclpy.init()
    node = Node('step_models')
    pub = node.create_publisher(Float64MultiArray, '/isaac/step_command', 1)
    S = {'names': None, 'mit': None, 'k_last': -1, 'times': []}

    def on_names(m):
        if S['names'] is None:
            names = json.loads(m.data)
            S['names'] = names
            S['dm'] = np.array([i for i, n in enumerate(names) if not n.endswith('_wheel')])
            S['wheel'] = np.array([i for i, n in enumerate(names) if n.endswith('_wheel')])
            S['nssm'] = NumpyNSSM(HERE + '/nssm_synthetic.npz', len(S['dm']))
            S['mech'] = MechanismStandIn(len(names))
            S['wheels'] = WheelStandIn(len(S['wheel']))
            node.get_logger().info(f'{len(names)} joints: {len(S["dm"])} DM, {len(S["wheel"])} wheels')

    def on_mit(m):
        S['mit'] = np.array(m.data)

    def on_state(m):
        t0 = time.perf_counter()
        if S['names'] is None or S['mit'] is None:
            return
        d = np.array(m.data)
        n = len(S['names'])
        k = int(d[0])
        if k < S['k_last']:                 # a new run (Play again): start the models over
            S['nssm'].reset(); S['wheels'].reset()
        S['k_last'] = k
        q, dq = d[2:2 + n], d[2 + n:2 + 2 * n]
        mit = S['mit']
        ndm = len(S['dm'])
        qs, kp, kd = mit[1:1 + ndm], mit[1 + ndm:1 + 2 * ndm], mit[1 + 2 * ndm:1 + 3 * ndm]
        v_wheel = mit[1 + 3 * ndm:]
        dm, wh = S['dm'], S['wheel']
        tau = np.zeros(n)
        damp = np.zeros(n)
        out, _, tau_mit = S['nssm'].step(qs, np.zeros(ndm), kp, kd, np.zeros(ndm), q[dm], dq[dm])
        tau[dm] = tau_mit + np.clip(out - tau_mit, -RESIDUAL_CLAMP, RESIDUAL_CLAMP)
        tau[wh] = S['wheels'].step(v_wheel, dq[wh])
        res, dmp = S['mech'].step(q, dq, tau)
        tau = tau - res
        damp = damp + dmp
        msg = Float64MultiArray()
        msg.data = [float(k)] + tau.tolist() + damp.tolist()
        pub.publish(msg)
        S['times'].append(time.perf_counter() - t0)
        if len(S['times']) == 2000:
            t = sorted(S['times']); S['times'] = []
            node.get_logger().info(f'model step: median {1e3 * t[1000]:.3f} ms, p99 {1e3 * t[1980]:.3f} ms')

    node.create_subscription(String, '/isaac/step_names', on_names, 1)
    node.create_subscription(Float64MultiArray, '/policy/mit', on_mit, 1)
    node.create_subscription(Float64MultiArray, '/isaac/step_state', on_state, 1)
    rclpy.spin(node)


if __name__ == '__main__':
    check() if '--check' in sys.argv else main()
