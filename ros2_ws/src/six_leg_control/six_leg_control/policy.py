"""ONNX policies, and what their inputs and outputs mean.

A policy file is an ONNX model with one input (the observation, [1, N] float32) and one output
(the action, [1, M]), plus a description of both: a JSON string in the model's metadata under
`six_leg.policy`, or, when the model has none, in <name>.json next to <name>.onnx. The policy
carries its own layout, so two different policies (or two versions) can run side by side
(docs/ARCHITECTURE.md 8). The training side writes it when it exports the policy.

{
  "rate_hz": 50,
  "default_joint_pos": {"leg_lf1_lf2": -0.785, ...},        rad; joints not listed are 0
  "observation": [                                          in this order; names as in Isaac Lab
    {"term": "base_ang_vel", "scale": 0.25},                IMU angular velocity, body frame, rad/s
    {"term": "projected_gravity"},                          gravity direction in the body frame, unit
    {"term": "velocity_commands"},                          [vx, vy, wz] from /cmd_vel
    {"term": "joint_pos_rel", "joints": [...]},             q - default
    {"term": "joint_vel_rel", "joints": [...], "scale": 0.05},
    {"term": "last_action"}                                 the previous raw output
  ],
  "action": {
    "joints": [...], "scale": 0.25,                         q* = default + scale * a; dq* = 0, tau_ff = 0
    "kp": 200.0, "kd": 20.0,                                a number, a list over joints, or {joint: value}
    "wheels": [...], "wheel_scale": 10.0,                   wheel speed = wheel_scale * a, rad/s
    "clip": [-1.0, 1.0]                                     optional, on the raw output
  }
}

The output is the joint actions in action.joints order, then the wheels. An observation term may
have "scale" (a number or a list) and "clip" ([lo, hi], applied before the scale, as Isaac Lab
does); "joints" defaults to action.joints. This is the action space of ARCHITECTURE 8 (fixed kp
and kd, dq* = 0, tau_ff = 0).

A gait policy (sim_isaaclab's gait imitation) follows a track, which it carries in the metadata
under `six_leg.track` (a base64 .npz: q, wheel, body, body_vel, swing, load, one row per policy
step), described by "track" in the description. Its action is a correction to the track
("action": {"reference": "track", ...}): at policy step n (0 at its start), q* = q(n + 1) + scale * a,
wheel speed = wheel(n + 1) + wheel_scale * a. Its observation has two more terms:
    {"term": "gait_reference", "lookahead": [5, 10], "wheel_scale": 0.05}
        the next row: q - default, wheel * wheel_scale, body_vel, body height, sin(pi * swing)
        (0 for a limb on the ground), load; then wheel and body_vel `lookahead` rows further on
    {"term": "track_error"}
        where the track is from the base (in the base's heading frame, m) and the heading error
        (rad): needs the base's pose in the track's frame (x forward from the start, as the
        track's body; the policy_runner sets it from the pose at the start)
"""
import base64
import io
import json
import math
import os

import numpy as np

META_KEY = 'six_leg.policy'
TRACK_KEY = 'six_leg.track'
FIXED_SIZE = {'base_ang_vel': 3, 'projected_gravity': 3, 'velocity_commands': 3, 'track_error': 3}


def per_joint(value, joints, what):
    if isinstance(value, dict):
        missing = [j for j in joints if j not in value]
        if missing:
            raise ValueError(f'{what}: no value for {", ".join(missing)}')
        return np.array([float(value[j]) for j in joints])
    a = np.asarray(value, float)
    if a.ndim == 0:
        return np.full(len(joints), float(a))
    if a.shape != (len(joints),):
        raise ValueError(f'{what}: {a.size} values for {len(joints)} joints')
    return a


def quat_rotate_inverse(q_xyzw, v):
    """v (world) in the frame of orientation q (body <- world)."""
    x, y, z, w = q_xyzw
    qv = np.array([x, y, z])
    return v * (2 * w * w - 1) - np.cross(qv, v) * 2 * w + qv * (2 * np.dot(qv, v))


class Track:
    """A gait policy's track: its rows by policy step n (0 at the policy's start; past the end,
    the last row)."""

    def __init__(self, blob, spec):
        with np.load(io.BytesIO(base64.b64decode(blob))) as data:
            for k in ('q', 'wheel', 'body', 'body_vel', 'swing', 'load'):
                setattr(self, k, np.asarray(data[k], float))
        self.spec = spec
        self.length = len(self.q)
        if spec.get('samples', self.length) != self.length:
            raise ValueError(f'the track has {self.length} rows, its description {spec["samples"]}')
        self.distance = float(spec.get('target_distance', 0.0))

    def row(self, n):
        return min(max(int(n), 0), self.length - 1)

    def reference(self, n, offset, lookahead, wheel_scale):
        """gait_reference at policy step n: the row the action at n aims for (n + 1), and further."""
        k = self.row(n + 1)
        swing = self.swing[k]
        parts = [self.q[k] - offset, self.wheel[k] * wheel_scale, self.body_vel[k], self.body[k, 2:3],
                 np.where(swing >= 0.0, np.sin(np.pi * swing), 0.0), self.load[k]]
        for a in lookahead:
            j = self.row(n + 1 + a)
            parts += [self.wheel[j] * wheel_scale, self.body_vel[j]]
        return np.concatenate(parts)

    def error(self, n, pose):
        """track_error at policy step n for the base's pose (x, y, yaw) in the track's frame."""
        x, y, yaw = pose
        k = self.row(n)
        ex, ey = self.body[k, 0] - x, self.body[k, 1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([c * ex + s * ey, -s * ex + c * ey, -yaw])


class Term:
    def __init__(self, spec, policy, default):
        self.name = spec['term']
        self.joints = None
        self.offset = None
        if self.name == 'gait_reference':
            if policy.track is None:
                raise ValueError('gait_reference: the policy has no track')
            self.joints = None
            self.lookahead = [int(n) for n in spec.get('lookahead', [])]
            self.wheel_scale = float(spec.get('wheel_scale', 1.0))
            self.offset = np.array([float(default.get(j, 0.0)) for j in policy.joints])
            t = policy.track
            self.size = t.q.shape[1] + t.wheel.shape[1] + 3 + 2 * t.swing.shape[1] + \
                len(self.lookahead) * (t.wheel.shape[1] + 2)
        elif self.name == 'track_error' and policy.track is None:
            raise ValueError('track_error: the policy has no track')
        elif self.name in ('joint_pos_rel', 'joint_vel_rel'):
            self.joints = list(spec.get('joints', policy.joints))
            self.size = len(self.joints)
            if self.name == 'joint_pos_rel':
                self.offset = np.array([float(default.get(j, 0.0)) for j in self.joints])
        elif self.name == 'last_action':
            self.size = policy.n_action
        elif self.name in FIXED_SIZE:
            self.size = FIXED_SIZE[self.name]
        else:
            known = list(FIXED_SIZE) + ['joint_pos_rel', 'joint_vel_rel', 'last_action', 'gait_reference']
            raise ValueError(f'unknown observation term {self.name!r} (known: {", ".join(known)})')
        scale = np.asarray(spec.get('scale', 1.0), float)
        if scale.ndim and scale.shape != (self.size,):
            raise ValueError(f'{self.name}: scale has {scale.size} values for {self.size}')
        self.scale = scale
        self.clip = spec.get('clip')

    def value(self, raw):
        if self.clip is not None:
            raw = np.clip(raw, self.clip[0], self.clip[1])
        return raw * self.scale


class Policy:
    def __init__(self, path):
        import onnxruntime as ort   # pip, in the robot image (robot_image/Dockerfile)

        self.files = [path]
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1      # one small MLP: threads only add latency
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(path, options, providers=['CPUExecutionProvider'])
        metadata = self.session.get_modelmeta().custom_metadata_map
        text = metadata.get(META_KEY)
        if text is None:
            sidecar = os.path.splitext(path)[0] + '.json'
            if not os.path.exists(sidecar):
                raise ValueError(f'{path} has no "{META_KEY}" metadata and there is no {sidecar}')
            with open(sidecar) as f:
                text = f.read()
            self.files.append(sidecar)
        spec = json.loads(text)

        self.rate = float(spec.get('rate_hz', 50.0))
        default = spec.get('default_joint_pos', {})
        action = spec['action']
        self.joints = list(action.get('joints', []))
        self.wheels = list(action.get('wheels', []))
        self.n_action = len(self.joints) + len(self.wheels)
        self.default = np.array([float(default.get(j, 0.0)) for j in self.joints])
        self.scale = per_joint(action.get('scale', 1.0), self.joints, 'action.scale')
        self.kp = per_joint(action['kp'], self.joints, 'action.kp')
        self.kd = per_joint(action['kd'], self.joints, 'action.kd')
        self.wheel_scale = per_joint(action.get('wheel_scale', 1.0), self.wheels, 'action.wheel_scale')
        self.clip = action.get('clip')
        self.track = None
        if 'track' in spec:
            blob = metadata.get(spec['track'].get('key', TRACK_KEY))
            if blob is None:
                raise ValueError(f'{path}: the description has a track, the metadata not')
            self.track = Track(blob, spec['track'])
            if self.track.q.shape[1] != len(self.joints) or self.track.wheel.shape[1] != len(self.wheels):
                raise ValueError('the track has another number of joints or wheels than the action')
        self.on_track = action.get('reference') == 'track'
        if self.on_track and self.track is None:
            raise ValueError('action.reference is "track" but the policy has no track')
        self.terms = [Term(t, self, default) for t in spec['observation']]
        self.needs_pose = any(t.name == 'track_error' for t in self.terms)
        self.n_obs = sum(t.size for t in self.terms)
        self.state_joints = sorted({j for t in self.terms if t.joints for j in t.joints})

        inp, out = self.session.get_inputs()[0], self.session.get_outputs()[0]
        self.input_name = inp.name
        for what, shape, n in (('input', inp.shape, self.n_obs), ('output', out.shape, self.n_action)):
            if isinstance(shape[-1], int) and shape[-1] != n:
                raise ValueError(f'the model {what} has {shape[-1]} values, the description {n}')
        self.last = np.zeros(self.n_action)

    def reset(self):
        self.last = np.zeros(self.n_action)

    def observe(self, ang_vel, gravity, command, states, step=0, pose=None):
        """states(joints) -> (q, dq) in that order. A gait policy: step, the policy steps since its
        start; pose, the base's (x, y, yaw) in the track's frame (track_error)."""
        parts = []
        for t in self.terms:
            if t.name == 'base_ang_vel':
                raw = ang_vel
            elif t.name == 'projected_gravity':
                raw = gravity
            elif t.name == 'velocity_commands':
                raw = command
            elif t.name == 'last_action':
                raw = self.last
            elif t.name == 'gait_reference':
                raw = self.track.reference(step, t.offset, t.lookahead, t.wheel_scale)
            elif t.name == 'track_error':
                if pose is None:
                    raise ValueError('track_error needs the base pose')
                raw = self.track.error(step, pose)
            else:
                q, dq = states(t.joints)
                raw = q - t.offset if t.name == 'joint_pos_rel' else dq
            parts.append(t.value(np.asarray(raw, float)))
        return np.concatenate(parts).astype(np.float32)[None, :]

    def act(self, obs, step=0):
        """-> (q* over joints, wheel speeds over wheels, the raw output). A gait policy: step, the
        policy steps since its start (the correction is to the track's next row)."""
        raw = np.asarray(self.session.run(None, {self.input_name: obs})[0], float).reshape(-1)
        self.last = raw                        # Isaac Lab's last_action is the output before clipping
        a = raw if self.clip is None else np.clip(raw, self.clip[0], self.clip[1])
        n = len(self.joints)
        if self.on_track:
            k = self.track.row(step + 1)
            return self.track.q[k] + self.scale * a[:n], self.track.wheel[k] + self.wheel_scale * a[n:], raw
        return self.default + self.scale * a[:n], self.wheel_scale * a[n:], raw
