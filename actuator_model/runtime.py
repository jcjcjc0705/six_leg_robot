"""Actuator modules in the form a simulator calls: one row per call.

Every actuator module, learned or ideal, has the same interface:

    tau_output, tau_motor, state = module(cmd_pos, cmd_vel, kp, kd, tau_ff,
                                          pos, vel, state)
    state = module.initial_state(count)

All arguments are [count] tensors in joint-side SI units, one entry per joint
per environment; ``state`` is [count, state_size]. ``tau_output`` is the torque
to apply to the joint. ``tau_motor`` is the torque the drive is expected to
report, for comparison with real feedback on the robot. The rotor inertia is
not in the torque: set the joint's armature to the package's value.

Each class also reports the constructor arguments that rebuild it, which is
what a package stores next to the weights.
"""

from typing import Dict, Tuple

import torch
import torch.nn as nn

from .config import ExperimentConfig
from .features import TAU_MIT_INDEX, Scaler, mit_torque, raw_features
from .model import NSSM, CascadedActuator


class ActuatorRuntime(nn.Module):
    """Single-step form of a trained :class:`CascadedActuator`.

    The state carries both stages' latent states and the feature history, so
    stepping this row by row reproduces what training rolled out over a whole
    episode.
    """

    def __init__(self, state_dim: int, hidden_dim: int, raw_dim: int,
                 history_window: int, torque_limit: float):
        super().__init__()
        self.state_dim = state_dim
        self.hidden_dim = hidden_dim
        self.raw_dim = raw_dim
        self.history_window = history_window
        self.torque_limit = torque_limit
        self.history_size = raw_dim * (history_window - 1)
        self.state_size = 2 * state_dim + self.history_size

        feature_dim = raw_dim * history_window
        self.stage_electrical = NSSM(state_dim, feature_dim, 1, hidden_dim)
        self.stage_mechanical = NSSM(state_dim, feature_dim + 1, 1, hidden_dim)
        self.register_buffer("u_mean", torch.zeros(feature_dim))
        self.register_buffer("u_std", torch.ones(feature_dim))
        self.register_buffer("r_mean", torch.zeros(2))
        self.register_buffer("r_std", torch.ones(2))

    @classmethod
    def from_trained(cls, model: CascadedActuator, scaler: Scaler,
                     cfg: ExperimentConfig) -> "ActuatorRuntime":
        """Take the stages of a trained model and the scaler it was trained with."""
        runtime = cls(cfg.state_dim, cfg.hidden_dim, cfg.raw_dim,
                      cfg.history_window, cfg.torque_limit)
        runtime.stage_electrical.load_state_dict(model.stage_electrical.state_dict())
        runtime.stage_mechanical.load_state_dict(model.stage_mechanical.state_dict())
        runtime.u_mean.copy_(scaler.u_mean)
        runtime.u_std.copy_(scaler.u_std)
        runtime.r_mean.copy_(scaler.r_mean)
        runtime.r_std.copy_(scaler.r_std)
        return runtime.eval()

    def arguments(self) -> Dict:
        return {
            "state_dim": self.state_dim,
            "hidden_dim": self.hidden_dim,
            "raw_dim": self.raw_dim,
            "history_window": self.history_window,
            "torque_limit": self.torque_limit,
        }

    def initial_state(self, count: int) -> torch.Tensor:
        return torch.zeros(count, self.state_size, device=self.u_mean.device)

    def forward(self, cmd_pos: torch.Tensor, cmd_vel: torch.Tensor, kp: torch.Tensor,
                kd: torch.Tensor, tau_ff: torch.Tensor, pos: torch.Tensor,
                vel: torch.Tensor, state: torch.Tensor
                ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        raw = raw_features(cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel, self.torque_limit)

        size = self.state_dim
        state_electrical = state[:, :size]
        state_mechanical = state[:, size:2 * size]
        # Newest first, the order features.stack_history uses.
        stacked = torch.cat([raw, state[:, 2 * size:]], dim=1)
        history = stacked[:, :self.history_size]

        u = (stacked - self.u_mean) / self.u_std
        res_motor, state_electrical = self.stage_electrical.step(u, state_electrical)
        res_output, state_mechanical = self.stage_mechanical.step(
            torch.cat([u, res_motor], dim=1), state_mechanical
        )

        tau_mit = raw[:, TAU_MIT_INDEX]
        tau_motor = tau_mit + res_motor[:, 0] * self.r_std[0] + self.r_mean[0]
        tau_output = tau_mit + res_output[:, 0] * self.r_std[1] + self.r_mean[1]
        return tau_output, tau_motor, torch.cat([state_electrical, state_mechanical, history], dim=1)


class IdealActuator(nn.Module):
    """MIT formula with a torque limit and a torque-speed limit, and optionally
    a gearbox's friction.

    For use until a model has been trained. Without friction (the default) it
    has no losses, so results obtained with it are optimistic. It keeps no
    state, so ``state`` is a [count, 0] tensor passed straight through.

    Above ``knee_speed`` the torque available for driving the motion falls
    linearly to zero at ``no_load_speed``. Braking torque is not reduced. Pass
    a ``no_load_speed`` of zero to disable the speed limit.

    Friction, output shaft side: a Stribeck curve, ``static_friction`` at rest
    falling to ``coulomb_friction`` over ``stribeck_speed``, plus
    ``viscous_friction`` times the speed; its sign follows tanh(speed /
    ``friction_speed``), so it is smooth through zero but cannot hold a load
    at rest. It is explicit: keep static_friction / friction_speed well under
    2 x rotor inertia / dt. ``tau_motor`` (what the drive reports) is the
    torque before the friction, ``tau_output`` the torque after it.
    """

    def __init__(self, torque_limit: float, knee_speed: float, no_load_speed: float,
                 static_friction: float = 0.0, coulomb_friction: float = 0.0,
                 viscous_friction: float = 0.0, stribeck_speed: float = 1.0,
                 friction_speed: float = 0.1):
        super().__init__()
        self.torque_limit = torque_limit
        self.knee_speed = knee_speed
        self.no_load_speed = no_load_speed
        self.static_friction = static_friction
        self.coulomb_friction = coulomb_friction
        self.viscous_friction = viscous_friction
        self.stribeck_speed = stribeck_speed
        self.friction_speed = friction_speed
        # Carries no data; it is here so the module knows which device it is on.
        self.register_buffer("device_anchor", torch.zeros(1))

    def arguments(self) -> Dict:
        arguments = {
            "torque_limit": self.torque_limit,
            "knee_speed": self.knee_speed,
            "no_load_speed": self.no_load_speed,
        }
        if self.static_friction or self.coulomb_friction or self.viscous_friction:
            arguments.update(static_friction=self.static_friction, coulomb_friction=self.coulomb_friction,
                             viscous_friction=self.viscous_friction, stribeck_speed=self.stribeck_speed,
                             friction_speed=self.friction_speed)
        return arguments

    def initial_state(self, count: int) -> torch.Tensor:
        return torch.zeros(count, 0, device=self.device_anchor.device)

    def forward(self, cmd_pos: torch.Tensor, cmd_vel: torch.Tensor, kp: torch.Tensor,
                kd: torch.Tensor, tau_ff: torch.Tensor, pos: torch.Tensor,
                vel: torch.Tensor, state: torch.Tensor
                ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        tau = mit_torque(cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel, self.torque_limit)
        if self.no_load_speed > 0.0:
            span = self.no_load_speed - self.knee_speed
            derate = torch.clamp((self.no_load_speed - torch.abs(vel)) / span, 0.0, 1.0)
            limit = self.torque_limit * torch.where(tau * vel > 0.0, derate, torch.ones_like(derate))
            tau = torch.maximum(torch.minimum(tau, limit), -limit)
        if self.static_friction or self.coulomb_friction or self.viscous_friction:
            level = self.coulomb_friction + (self.static_friction - self.coulomb_friction) * torch.exp(
                -torch.abs(vel) / self.stribeck_speed)
            friction = level * torch.tanh(vel / self.friction_speed) + self.viscous_friction * vel
            return tau - friction, tau, state
        return tau, tau, state


# Package "kind" -> the class that rebuilds it.
MODULE_KINDS = {
    "nssm": ActuatorRuntime,
    "ideal": IdealActuator,
}
