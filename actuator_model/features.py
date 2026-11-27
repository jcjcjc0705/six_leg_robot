"""Feature construction and scaling.

Training, visualisation and the exported runtime all build their inputs with
the functions here, which is what keeps them consistent.
"""

import json
from typing import Dict

import torch

# Position of tau_mit in the raw feature vector, see ExperimentConfig.feature_names.
TAU_MIT_INDEX = 6


def mit_torque(cmd_pos: torch.Tensor, cmd_vel: torch.Tensor, kp: torch.Tensor,
               kd: torch.Tensor, tau_ff: torch.Tensor, pos: torch.Tensor,
               vel: torch.Tensor, torque_limit: float) -> torch.Tensor:
    """The torque an ideal MIT-mode drive would output, clipped to its limit."""
    tau = kp * (cmd_pos - pos) + kd * (cmd_vel - vel) + tau_ff
    return torch.clamp(tau, -torque_limit, torque_limit)


def reaction_inertia(kp, kd, dt: float):
    """Inertia-like coefficient of an ideal PD loop's response within one row.

    A drive that closes its loop continuously sees the velocity and position
    change during the row. Averaged over the row, its torque is the torque at
    the row's start minus this coefficient times the row's acceleration.
    """
    return kd * dt / 2.0 + kp * dt * dt / 6.0


def raw_features(cmd_pos: torch.Tensor, cmd_vel: torch.Tensor, kp: torch.Tensor,
                 kd: torch.Tensor, tau_ff: torch.Tensor, pos: torch.Tensor,
                 vel: torch.Tensor, torque_limit: float) -> torch.Tensor:
    """One feature vector per sample, channels in ``feature_names`` order.

    The ideal MIT torque is included as a channel: gains multiply errors in
    it, which a network fed the factors separately would have to learn. The
    model then only has to predict how the real actuator departs from it.

    All arguments share one shape; the result appends a channel dimension.
    """
    tau_mit = mit_torque(cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel, torque_limit)
    return torch.stack(
        [cmd_pos - pos, cmd_vel - vel, vel, kp, kd, tau_ff, tau_mit], dim=-1
    )


def stack_history(raw: torch.Tensor, history_window: int) -> torch.Tensor:
    """Append the previous rows' features to each row.

    Args:
        raw: [T, F] features of one episode.
        history_window: rows stacked, the current one included.

    Returns:
        [T, F * history_window], newest first. Lag ``i`` is shifted forward
        and zero-padded, so row ``t`` never sees a later row.
    """
    lags = [raw]
    for lag in range(1, history_window):
        shifted = torch.zeros_like(raw)
        shifted[lag:] = raw[:-lag]
        lags.append(shifted)
    return torch.cat(lags, dim=-1)


class Scaler:
    """Standardisation shared by training and inference.

    ``u`` are the stacked features. ``r`` are the two residual targets, motor
    stage first: how far the reported torque and the output torque sit from
    the ideal MIT torque. ``torque_scale`` puts both loss terms in the same
    units.
    """

    def __init__(self, u_mean, u_std, r_mean, r_std, torque_scale):
        self.u_mean = torch.as_tensor(u_mean, dtype=torch.float32)
        self.u_std = torch.as_tensor(u_std, dtype=torch.float32)
        self.r_mean = torch.as_tensor(r_mean, dtype=torch.float32)
        self.r_std = torch.as_tensor(r_std, dtype=torch.float32)
        self.torque_scale = float(torque_scale)

    @classmethod
    def fit(cls, features: torch.Tensor, residuals: torch.Tensor,
            tau_sensor: torch.Tensor) -> "Scaler":
        """Fit on [N, T, C] tensors; flat channels get unit std."""
        u_flat = features.reshape(-1, features.shape[-1])
        r_flat = residuals.reshape(-1, residuals.shape[-1])

        u_std = u_flat.std(dim=0)
        r_std = r_flat.std(dim=0)
        u_std[u_std < 1e-6] = 1.0
        r_std[r_std < 1e-6] = 1.0
        torque_scale = max(float(tau_sensor.std()), 1e-6)

        return cls(u_flat.mean(dim=0), u_std, r_flat.mean(dim=0), r_std, torque_scale)

    @classmethod
    def load(cls, path: str) -> "Scaler":
        with open(path, "r") as handle:
            payload: Dict = json.load(handle)
        return cls(payload["u_mean"], payload["u_std"], payload["r_mean"],
                   payload["r_std"], payload["torque_scale"])

    def save(self, path: str) -> None:
        with open(path, "w") as handle:
            json.dump({
                "u_mean": self.u_mean.tolist(),
                "u_std": self.u_std.tolist(),
                "r_mean": self.r_mean.tolist(),
                "r_std": self.r_std.tolist(),
                "torque_scale": self.torque_scale,
            }, handle, indent=4)

    def to(self, device) -> "Scaler":
        return Scaler(self.u_mean.to(device), self.u_std.to(device),
                      self.r_mean.to(device), self.r_std.to(device), self.torque_scale)

    def normalize_u(self, u: torch.Tensor) -> torch.Tensor:
        return (u - self.u_mean) / self.u_std

    def denormalize_r(self, r: torch.Tensor) -> torch.Tensor:
        return r * self.r_std + self.r_mean
