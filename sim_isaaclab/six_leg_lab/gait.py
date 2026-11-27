"""Gait imitation: the rule-based gaits of test_six_leg (scripts/export_gaits.py writes their
tracks to sim_isaaclab/gaits/<gait>.npz) as references the policy follows.

GaitReference (a command term) holds the track and each environment's place on it: the time of
the state is the episode's start on the track plus the steps taken (env.episode_length_buf). At
every reset it puts the robot on the track: at the start, or, with `random_start`, at a random
time (reference state initialization: base pose and velocity, joint angles and rates from the
track), so the later phases are trained from the first iterations.

GaitJointAction / GaitWheelAction: the policy's action is a correction to the track, q* =
q_ref(t + one policy step) + scale * a for the 24 joints (MIT, dq* = 0, tau_ff = 0, kp and kd
fixed per joint, as the deployed policy), the wheels' speed = wheel_ref + wheel_scale * a.

The observation gets the next reference (gait_reference); the rewards compare the state with the
track at the state's time (joints, base position, height, velocity, heading).
"""
from __future__ import annotations

import json
import os
from collections.abc import Sequence
from dataclasses import MISSING

import numpy as np
import torch

from isaaclab.envs.mdp.actions.actions_cfg import JointActionCfg
from isaaclab.envs.mdp.actions.joint_actions import JointAction
from isaaclab.managers import CommandTerm, CommandTermCfg, ManagerTermBase
from isaaclab.utils import configclass

from . import robot_config as rc
from .actuators import WheelActuator
from .policy_spec import GAIT_WHEEL_OBS_SCALE as WHEEL_OBS_SCALE

GAITS_DIR = os.path.join(rc.REPO, 'sim_isaaclab', 'gaits')
GAITS = ('walk_hexapod', 'walk_quadruped', 'roll_quadruped', 'trot_quadruped')
# Joint tracking weights: the wrists carry the arms' lugs, which the ground pushes off their target
# while the arms stand on them (gait_test lets them yield); they count a tenth.
WRIST_WEIGHT = 0.1


def load_track(gait):
    """The track of a gait: arrays (t, q, dq, wheel, body, body_vel, load, swing, tau_ff, phase)
    and 'meta' (export_gaits.py)."""
    path = os.path.join(GAITS_DIR, f'{gait}.npz')
    if not os.path.exists(path):
        raise FileNotFoundError(f'{path}: run sim_isaaclab/scripts/export_gaits.py')
    with np.load(path) as data:
        track = {k: data[k] for k in data.files if k != 'meta'}
        track['meta'] = json.loads(str(data['meta']))
    if track['meta']['joints'] != rc.JOINTS or track['meta']['wheels'] != rc.WHEELS:
        raise ValueError(f'{path} has another joint order; export it again')
    return track


class GaitReference(CommandTerm):
    cfg: GaitReferenceCfg

    def __init__(self, cfg: GaitReferenceCfg, env):
        super().__init__(cfg, env)
        track = load_track(cfg.gait)
        self.meta = track['meta']
        if abs(self.meta['rate'] * env.step_dt - 1.0) > 1e-6:
            raise ValueError(f'{cfg.gait}: track at {self.meta["rate"]} Hz, the policy at {1 / env.step_dt:.0f} Hz')
        self.robot = env.scene[cfg.asset_name]
        f = lambda k: torch.tensor(track[k], dtype=torch.float32, device=self.device)  # noqa: E731
        self.q, self.dq, self.wheel = f('q'), f('dq'), f('wheel')
        self.body, self.body_vel, self.load, self.swing = f('body'), f('body_vel'), f('load'), f('swing')
        self.length = self.q.shape[0]
        self.duration = float(self.meta['duration'])
        self.joint_ids = self.robot.find_joints(rc.JOINTS, preserve_order=True)[0]
        self.wheel_ids = self.robot.find_joints(rc.WHEELS, preserve_order=True)[0]
        self.joint_weight = torch.tensor([WRIST_WEIGHT if '_gripper_' in j else 1.0 for j in rc.JOINTS],
                                         device=self.device)
        self.start = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self.min_left = int(round(cfg.min_time_left / env.step_dt))
        self.metrics['joint_error'] = torch.zeros(self.num_envs, device=self.device)
        self.metrics['body_error'] = torch.zeros(self.num_envs, device=self.device)

    def __str__(self) -> str:
        return (f'GaitReference: {self.cfg.gait}, {self.duration:.1f} s, {self.meta["target_distance"]:.2f} m, '
                f'random start {self.cfg.random_start}')

    # ---------------------------------------------------------------- the track at the state's time
    def index(self, ahead: int = 0) -> torch.Tensor:
        """Each environment's sample of the track at the state's time plus `ahead` policy steps."""
        return torch.clamp(self.start + self._env.episode_length_buf + ahead, 0, self.length - 1)

    def ended(self) -> torch.Tensor:
        return self.start + self._env.episode_length_buf >= self.length - 1

    def joint_target(self, ahead: int = 1) -> torch.Tensor:
        return self.q[self.index(ahead)]

    def wheel_target(self, ahead: int = 1) -> torch.Tensor:
        return self.wheel[self.index(ahead)]

    def body_error(self) -> torch.Tensor:
        """Base position minus the track's, world frame (x, y, z)."""
        p = self.robot.data.root_pos_w - self._env.scene.env_origins
        return p - self.body[self.index()]

    @property
    def command(self) -> torch.Tensor:
        """The next reference: joints (from the stance), wheels, base velocity and height, and
        each limb's swing (sin of its progress, 0 on the ground) and load; then, for each of
        cfg.lookahead, the wheels and the base velocity that many policy steps further on."""
        k = self.index(1)
        swing = self.swing[k]
        terms = [
            self.q[k] - self.robot.data.default_joint_pos[:, self.joint_ids],
            self.wheel[k] * WHEEL_OBS_SCALE,
            self.body_vel[k],
            self.body[k, 2:3],
            torch.where(swing >= 0.0, torch.sin(torch.pi * swing), torch.zeros_like(swing)),
            self.load[k],
        ]
        for n in self.cfg.lookahead:
            ahead = self.index(1 + n)
            terms += [self.wheel[ahead] * WHEEL_OBS_SCALE, self.body_vel[ahead]]
        return torch.cat(terms, dim=-1)

    # ---------------------------------------------------------------- CommandTerm
    def _update_metrics(self):
        q = self.robot.data.joint_pos[:, self.joint_ids]
        self.metrics['joint_error'] = torch.mean(torch.abs(q - self.q[self.index()]), dim=-1)
        self.metrics['body_error'] = torch.norm(self.body_error()[:, :2], dim=-1)

    def _resample_command(self, env_ids: Sequence[int]):
        ids = torch.as_tensor(env_ids, dtype=torch.long, device=self.device)
        start = torch.zeros(len(ids), dtype=torch.long, device=self.device)
        if self.cfg.random_start > 0.0:
            pick = torch.rand(len(ids), device=self.device) < self.cfg.random_start
            last = max(self.length - self.min_left, 1)
            start = torch.where(pick, torch.randint(0, last, (len(ids),), device=self.device), start)
        self.place(ids, start)

    def place(self, ids: torch.Tensor, start: torch.Tensor):
        """Put the robots `ids` on the track at sample `start`: base pose and velocity, joint
        angles and rates, the wheel drives' ramp."""
        self.start[ids] = start
        robot = self.robot
        root = robot.data.default_root_state[ids].clone()
        root[:, :3] = self._env.scene.env_origins[ids] + self.body[start]
        root[:, 2] += self.cfg.drop_height
        root[:, 3:7] = torch.tensor([1.0, 0.0, 0.0, 0.0], device=self.device)
        root[:, 7:9] = self.body_vel[start]
        root[:, 9:] = 0.0
        robot.write_root_pose_to_sim(root[:, :7], env_ids=ids)
        robot.write_root_velocity_to_sim(root[:, 7:], env_ids=ids)
        q = robot.data.default_joint_pos[ids].clone()
        dq = torch.zeros_like(q)
        q[:, self.joint_ids] = self.q[start]
        dq[:, self.joint_ids] = self.dq[start]
        dq[:, self.wheel_ids] = self.wheel[start]
        robot.write_joint_state_to_sim(q, dq, env_ids=ids)
        # The wheel drives' ramp starts where the track is (rolling at a random start), not at 0:
        # the actuators were reset before this.
        for actuator in robot.actuators.values():
            if isinstance(actuator, WheelActuator):
                columns = [rc.WHEELS.index(n) for n in actuator.joint_names]
                actuator.target[ids] = self.wheel[start][:, columns]

    def _update_command(self):
        pass


@configclass
class GaitReferenceCfg(CommandTermCfg):
    class_type: type = GaitReference
    asset_name: str = 'robot'
    gait: str = MISSING
    random_start: float = 0.0       # share of the resets that start at a random time on the track
    min_time_left: float = 2.0      # s, a random start leaves at least this much of the track
    drop_height: float = 0.005      # m above the track's base height at a reset
    lookahead: tuple = ()           # policy steps: also observe the wheels and base velocity this far ahead
    resampling_time_range: tuple[float, float] = (1.0e9, 1.0e9)   # only at resets


class GaitJointAction(JointAction):
    """q* = the track's next joint targets + scale * a (position targets: MIT with dq* = 0)."""

    cfg: GaitJointActionCfg

    def process_actions(self, actions: torch.Tensor):
        self._raw_actions[:] = actions
        reference = self._env.command_manager.get_term(self.cfg.command_name)
        self._processed_actions = reference.joint_target() + self._raw_actions * self._scale

    def apply_actions(self):
        self._asset.set_joint_position_target(self.processed_actions, joint_ids=self._joint_ids)


@configclass
class GaitJointActionCfg(JointActionCfg):
    class_type: type = GaitJointAction
    command_name: str = 'gait'


class GaitWheelAction(JointAction):
    """The wheels' speed = the track's next wheel speeds + scale * a."""

    cfg: GaitWheelActionCfg

    def process_actions(self, actions: torch.Tensor):
        self._raw_actions[:] = actions
        reference = self._env.command_manager.get_term(self.cfg.command_name)
        self._processed_actions = reference.wheel_target() + self._raw_actions * self._scale

    def apply_actions(self):
        self._asset.set_joint_velocity_target(self.processed_actions, joint_ids=self._joint_ids)


@configclass
class GaitWheelActionCfg(JointActionCfg):
    class_type: type = GaitWheelAction
    command_name: str = 'gait'


# -------------------------------------------------------------------- observation, rewards, ends
def _term(env, command_name) -> GaitReference:
    return env.command_manager.get_term(command_name)


def gait_reference(env, command_name: str = 'gait') -> torch.Tensor:
    return _term(env, command_name).command


def track_joints(env, command_name: str = 'gait') -> torch.Tensor:
    """exp(-2 sum w (q - q_ref)^2) over the 24 joints (the wrists weighted WRIST_WEIGHT)."""
    t = _term(env, command_name)
    e = t.robot.data.joint_pos[:, t.joint_ids] - t.q[t.index()]
    return torch.exp(-2.0 * torch.sum(t.joint_weight * e * e, dim=-1))


def track_position(env, std: float, command_name: str = 'gait') -> torch.Tensor:
    e = _term(env, command_name).body_error()[:, :2]
    return torch.exp(-torch.sum(e * e, dim=-1) / std ** 2)


def track_height(env, std: float, command_name: str = 'gait') -> torch.Tensor:
    e = _term(env, command_name).body_error()[:, 2]
    return torch.exp(-e * e / std ** 2)


def track_velocity(env, std: float, command_name: str = 'gait') -> torch.Tensor:
    t = _term(env, command_name)
    e = t.robot.data.root_lin_vel_w[:, :2] - t.body_vel[t.index()]
    return torch.exp(-torch.sum(e * e, dim=-1) / std ** 2)


def base_yaw(robot) -> torch.Tensor:
    w, x, y, z = robot.data.root_quat_w.unbind(-1)
    return torch.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def track_error(env, command_name: str = 'gait') -> torch.Tensor:
    """Where the track is from the base (the track's position minus the base's, in the base's heading
    frame: x forward, y left, m) and the heading error (the track's heading, 0: the tracks run along
    x, minus the base's, rad): what the position and heading rewards depend on, for a policy that is
    to see it (SixLegGaitEnvCfg.pose). On the robot this needs the state estimate's pose."""
    t = _term(env, command_name)
    p = t.robot.data.root_pos_w[:, :2] - env.scene.env_origins[:, :2]
    return _track_error_from(t, p[:, 0], p[:, 1], base_yaw(t.robot))


def _wrap(a: torch.Tensor) -> torch.Tensor:
    return torch.atan2(torch.sin(a), torch.cos(a))


def _track_error_from(t: GaitReference, x, y, yaw) -> torch.Tensor:
    e = t.body[t.index()][:, :2] - torch.stack([x, y], dim=-1)
    c, s = torch.cos(yaw), torch.sin(yaw)
    return torch.stack([c * e[:, 0] + s * e[:, 1], -s * e[:, 0] + c * e[:, 1], -yaw], dim=-1)


class TrackErrorEstimate(ManagerTermBase):
    """track_error from a state estimate's pose instead of the simulation's: how good the estimate
    has to be. The estimate dead-reckons the true motion with a scale error (it moves 1 + scale
    times as far) and a heading drift (yaw_rate, deg/s, each robot a random sign; the drift also
    turns the estimate's steps), then adds Gaussian noise (pos_noise m, yaw_noise deg), comes
    `delay` policy steps late and is new only every `hold` steps. It starts from the true pose at
    every reset (the estimate is set at the start)."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        n = self.num_envs
        self.sign = torch.where(torch.rand(n, device=self.device) < 0.5, -1.0, 1.0)
        delay = int(cfg.params.get('delay', 0))
        self.est = torch.zeros(n, 3, device=self.device)          # x, y, yaw
        self.prev = torch.zeros(n, 3, device=self.device)         # the true pose at the last step
        self.history = torch.zeros(delay + 1, n, 3, device=self.device)   # newest first
        self.out = torch.zeros(n, 3, device=self.device)          # what the policy gets
        self.count = torch.zeros(n, dtype=torch.long, device=self.device)
        self.fresh = torch.ones(n, dtype=torch.bool, device=self.device)

    def reset(self, env_ids=None):
        self.fresh[slice(None) if env_ids is None else env_ids] = True

    def __call__(self, env, command_name: str = 'gait', scale: float = 0.0, yaw_rate: float = 0.0,
                 pos_noise: float = 0.0, yaw_noise: float = 0.0, delay: int = 0, hold: int = 1) -> torch.Tensor:
        t = _term(env, command_name)
        p = t.robot.data.root_pos_w[:, :2] - env.scene.env_origins[:, :2]
        true = torch.cat([p, base_yaw(t.robot)[:, None]], dim=-1)
        f = self.fresh
        if bool(f.any()):
            self.est[f], self.prev[f], self.out[f] = true[f], true[f], true[f]
            self.history[:, f] = true[f]
            self.count[f] = 0
            self.fresh[f] = False
        d = true - self.prev
        d[:, 2] = _wrap(d[:, 2])
        self.prev = true
        h = self.est[:, 2] - true[:, 2]               # the estimate's heading error turns its steps
        c, s = torch.cos(h), torch.sin(h)
        self.est[:, 0] += (1.0 + scale) * (c * d[:, 0] - s * d[:, 1])
        self.est[:, 1] += (1.0 + scale) * (s * d[:, 0] + c * d[:, 1])
        self.est[:, 2] = _wrap(self.est[:, 2] + d[:, 2] + self.sign * np.radians(yaw_rate) * env.step_dt)
        measured = self.est.clone()
        if pos_noise > 0.0:
            measured[:, :2] += pos_noise * torch.randn_like(measured[:, :2])
        if yaw_noise > 0.0:
            measured[:, 2] = _wrap(measured[:, 2] + np.radians(yaw_noise) * torch.randn_like(measured[:, 2]))
        self.history = torch.roll(self.history, 1, dims=0)
        self.history[0] = measured
        new = self.count % max(int(hold), 1) == 0
        self.out[new] = self.history[int(delay)][new]
        self.count += 1
        return _track_error_from(t, self.out[:, 0], self.out[:, 1], self.out[:, 2])


def track_heading(env, std: float, command_name: str = 'gait') -> torch.Tensor:
    yaw = base_yaw(_term(env, command_name).robot)
    return torch.exp(-yaw * yaw / std ** 2)


def track_ended(env, command_name: str = 'gait') -> torch.Tensor:
    return _term(env, command_name).ended()


def off_track(env, distance: float, height: float, command_name: str = 'gait') -> torch.Tensor:
    e = _term(env, command_name).body_error()
    return (torch.norm(e[:, :2], dim=-1) > distance) | (torch.abs(e[:, 2]) > height)
