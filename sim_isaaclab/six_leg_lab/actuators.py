"""The robot's actuators in Isaac Lab: the same motor model packages and wheel model the Isaac Sim
motor model node runs (robot_image/hardware/sim/isaac_sim_hardware/scripts/motor_model_node.py),
here in-process and batched over the environments (ARCHITECTURE 6.2).

PackageActuator: the MIT command (target position from the action, target velocity 0, the joint's
kp and kd, feed-forward 0) is delayed by the control loop's delay (policy_delay_steps, physics
steps: the command made from step k's state acts from step k + delay), plus the package's own
delay; it goes to the motor side through the reduction (q*r, dq*r, kp/r^2, kd/r^2, tau/r), into
the package's module, and the torque comes back times r. The module keeps a state per environment
and joint (none for the ideal package), cleared when the environment resets.

MixedPackageActuator: as PackageActuator, but each environment runs one of several packages
(robot_config.MOTOR_SETS), for training a policy across motor models.

WheelActuator: the wheel model of actuators.yaml (5.2): the speed command arrives the control
loop's delay plus `delay` late, the target ramps toward it at `accel`, and torque = kd * (target -
speed) kept to the model's torque_limit (effort_limit), explicit like the motor model node's (kd
stays at or under 2 x armature / dt).

No torque is limited after the actuators: PhysX's joint force limit (effort_limit_sim, 1e9 for
explicit actuators) caps only a drive, not the actuation forces written here.
"""
from __future__ import annotations

import os
import sys
from collections.abc import Sequence
from dataclasses import MISSING

import torch

from isaaclab.actuators import ActuatorBase, ActuatorBaseCfg
from isaaclab.utils import DelayBuffer, configclass
from isaaclab.utils.types import ArticulationActions

from . import robot_config as rc

if rc.REPO not in sys.path:                 # actuator_model is a folder of the repository
    sys.path.insert(0, rc.REPO)
from actuator_model.package import load_package  # noqa: E402


class PackageActuator(ActuatorBase):
    """Joints driven through one motor model package and one reduction."""

    cfg: PackageActuatorCfg

    def __init__(self, cfg: PackageActuatorCfg, *args, **kwargs):
        super().__init__(cfg, *args, **kwargs)
        package = load_package(cfg.package_dir)
        if abs(package.dt - rc.DT) > 1e-9:
            raise ValueError(f'{cfg.package_dir} was trained at dt {package.dt}, the physics step is {rc.DT}')
        self.module = package.module.to(self._device).eval()
        self.package_delay = int(package.meta.get('delay_steps', 0))
        self.r = float(cfg.reduction)
        history = cfg.max_delay + self.package_delay
        self.delays = [DelayBuffer(history, self._num_envs, device=self._device) for _ in range(3)]
        self.state = self.module.initial_state(self._num_envs * self.num_joints)
        self._all = torch.arange(self._num_envs, device=self._device)

    def reset(self, env_ids: Sequence[int]):
        if env_ids is None or env_ids == slice(None):
            env_ids = self._all
        env_ids = torch.as_tensor(env_ids, device=self._device, dtype=torch.long)
        lags = torch.randint(self.cfg.min_delay, self.cfg.max_delay + 1, (len(env_ids),),
                             dtype=torch.int, device=self._device) + self.package_delay
        for d in self.delays:
            d.set_time_lag(lags, env_ids)
            d.reset(env_ids)
        if self.state.shape[1]:
            rows = (env_ids[:, None] * self.num_joints + torch.arange(self.num_joints, device=self._device)).reshape(-1)
            self.state[rows] = 0.0

    def compute(self, control_action: ArticulationActions, joint_pos: torch.Tensor,
                joint_vel: torch.Tensor) -> ArticulationActions:
        q_t = self.delays[0].compute(control_action.joint_positions)
        dq_t = self.delays[1].compute(control_action.joint_velocities)
        tau_t = self.delays[2].compute(control_action.joint_efforts)
        r, shape = self.r, joint_pos.shape
        with torch.no_grad():
            tau, _, self.state = self.module(
                (q_t * r).reshape(-1), (dq_t * r).reshape(-1),
                (self.stiffness / (r * r)).reshape(-1), (self.damping / (r * r)).reshape(-1),
                (tau_t / r).reshape(-1), (joint_pos * r).reshape(-1), (joint_vel * r).reshape(-1), self.state)
        self.computed_effort = tau.reshape(shape) * r
        self.applied_effort = self.computed_effort      # the package limits the torque itself
        control_action.joint_efforts = self.applied_effort
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


@configclass
class PackageActuatorCfg(ActuatorBaseCfg):
    """stiffness and damping are the joint-side kp and kd of the MIT command."""

    class_type: type = PackageActuator
    package_dir: str = MISSING
    reduction: float = 1.0
    min_delay: int = 0          # physics steps; a delay drawn from [min, max] at every reset
    max_delay: int = 0


class MixedPackageActuator(ActuatorBase):
    """Joints driven through one of several motor model packages (one reduction): each environment
    gets one of them for good (environment i the (i mod n)-th), so a policy trained on all
    environments has to work with every package without knowing which it has. The packages' own
    delays apply per environment; their armatures (armature_options, one per package) are written
    to PhysX per environment by the startup event apply_mixed_armature."""

    cfg: MixedPackageActuatorCfg

    def __init__(self, cfg: MixedPackageActuatorCfg, *args, **kwargs):
        super().__init__(cfg, *args, **kwargs)
        packages = [load_package(d) for d in cfg.package_dirs]
        for d, p in zip(cfg.package_dirs, packages):
            if abs(p.dt - rc.DT) > 1e-9:
                raise ValueError(f'{d} was trained at dt {p.dt}, the physics step is {rc.DT}')
        self.modules = [p.module.to(self._device).eval() for p in packages]
        self.package_delays = torch.tensor([int(p.meta.get('delay_steps', 0)) for p in packages],
                                           dtype=torch.int, device=self._device)
        self.r = float(cfg.reduction)
        self.choice = torch.arange(self._num_envs, device=self._device) % len(packages)
        history = cfg.max_delay + int(self.package_delays.max())
        self.delays = [DelayBuffer(history, self._num_envs, device=self._device) for _ in range(3)]
        self.states = [m.initial_state(self._num_envs * self.num_joints) for m in self.modules]
        self.armature_options = torch.tensor(
            [[float(options[j]) for j in self.joint_names] for options in cfg.armature_options], device=self._device)
        self._all = torch.arange(self._num_envs, device=self._device)

    def reset(self, env_ids: Sequence[int]):
        if env_ids is None or env_ids == slice(None):
            env_ids = self._all
        env_ids = torch.as_tensor(env_ids, device=self._device, dtype=torch.long)
        lags = torch.randint(self.cfg.min_delay, self.cfg.max_delay + 1, (len(env_ids),),
                             dtype=torch.int, device=self._device) + self.package_delays[self.choice[env_ids]]
        for d in self.delays:
            d.set_time_lag(lags, env_ids)
            d.reset(env_ids)
        rows = (env_ids[:, None] * self.num_joints + torch.arange(self.num_joints, device=self._device)).reshape(-1)
        for state in self.states:
            if state.shape[1]:
                state[rows] = 0.0

    def compute(self, control_action: ArticulationActions, joint_pos: torch.Tensor,
                joint_vel: torch.Tensor) -> ArticulationActions:
        q_t = self.delays[0].compute(control_action.joint_positions)
        dq_t = self.delays[1].compute(control_action.joint_velocities)
        tau_t = self.delays[2].compute(control_action.joint_efforts)
        r, shape = self.r, joint_pos.shape
        args = ((q_t * r).reshape(-1), (dq_t * r).reshape(-1), (self.stiffness / (r * r)).reshape(-1),
                (self.damping / (r * r)).reshape(-1), (tau_t / r).reshape(-1), (joint_pos * r).reshape(-1),
                (joint_vel * r).reshape(-1))
        tau = torch.zeros(shape, device=self._device)
        with torch.no_grad():
            for i, module in enumerate(self.modules):
                out, _, self.states[i] = module(*args, self.states[i])
                tau = torch.where((self.choice == i)[:, None], out.reshape(shape), tau)
        self.computed_effort = tau * r
        self.applied_effort = self.computed_effort      # the packages limit the torque themselves
        control_action.joint_efforts = self.applied_effort
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


@configclass
class MixedPackageActuatorCfg(ActuatorBaseCfg):
    """stiffness and damping are the joint-side kp and kd of the MIT command; armature (PhysX's at
    the start) is the first package's, armature_options every package's {joint: armature}."""

    class_type: type = MixedPackageActuator
    package_dirs: list = MISSING
    armature_options: list = MISSING
    reduction: float = 1.0
    min_delay: int = 0
    max_delay: int = 0


def apply_mixed_armature(env, env_ids, asset_cfg):
    """Startup event: each environment's armature for the package its MixedPackageActuators gave it."""
    robot = env.scene[asset_cfg.name]
    ids = torch.arange(env.num_envs, device=env.device) if env_ids is None else torch.as_tensor(env_ids, device=env.device)
    for actuator in robot.actuators.values():
        if isinstance(actuator, MixedPackageActuator):
            armature = actuator.armature_options[actuator.choice[ids]]
            robot.write_joint_armature_to_sim(armature, joint_ids=actuator.joint_indices, env_ids=ids)


class WheelActuator(ActuatorBase):
    """The wheel drives' response model (actuators.yaml `wheels`)."""

    cfg: WheelActuatorCfg

    def __init__(self, cfg: WheelActuatorCfg, *args, **kwargs):
        super().__init__(cfg, *args, **kwargs)
        self.delay = DelayBuffer(cfg.max_delay + cfg.wheel_delay, self._num_envs, device=self._device)
        self.target = torch.zeros(self._num_envs, self.num_joints, device=self._device)
        self.step = cfg.accel * rc.DT
        self._all = torch.arange(self._num_envs, device=self._device)

    def reset(self, env_ids: Sequence[int]):
        if env_ids is None or env_ids == slice(None):
            env_ids = self._all
        env_ids = torch.as_tensor(env_ids, device=self._device, dtype=torch.long)
        lags = torch.randint(self.cfg.min_delay, self.cfg.max_delay + 1, (len(env_ids),),
                             dtype=torch.int, device=self._device) + self.cfg.wheel_delay
        self.delay.set_time_lag(lags, env_ids)
        self.delay.reset(env_ids)
        self.target[env_ids] = 0.0

    def compute(self, control_action: ArticulationActions, joint_pos: torch.Tensor,
                joint_vel: torch.Tensor) -> ArticulationActions:
        late = self.delay.compute(control_action.joint_velocities)
        self.target += torch.clamp(late - self.target, -self.step, self.step)
        self.computed_effort = self.cfg.kd * (self.target - joint_vel)
        self.applied_effort = self._clip_effort(self.computed_effort)
        control_action.joint_efforts = self.applied_effort
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


@configclass
class WheelActuatorCfg(ActuatorBaseCfg):
    class_type: type = WheelActuator
    stiffness: float = 0.0
    damping: float = 0.0
    kd: float = MISSING          # N*m*s/rad, the speed loop
    accel: float = MISSING       # rad/s^2, the target's ramp
    wheel_delay: int = 0         # physics steps, the drive's own delay
    min_delay: int = 0           # physics steps, the control loop's (as PackageActuatorCfg)
    max_delay: int = 0
