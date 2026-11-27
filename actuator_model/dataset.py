"""Episode dataset and the train/validation split."""

from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import pandas as pd
import torch
from scipy.signal import savgol_filter
from torch.utils.data import Dataset

from .config import ExperimentConfig
from .features import TAU_MIT_INDEX, Scaler, raw_features, reaction_inertia, stack_history

SIGNAL_TYPE_COL = "signal_type"

# Channels of the auxiliary tensor each sample carries next to its features.
AUX_TAU_MIT = 0
AUX_TAU_MOTOR = 1
AUX_TAU_SENSOR = 2
AUX_ACCEL = 3
AUX_REACTION = 4


def required_columns(cfg: ExperimentConfig) -> Tuple[str, ...]:
    return (cfg.command_cols + cfg.state_cols
            + (cfg.motor_torque_col, cfg.sensor_torque_col))


def acceleration(vel: np.ndarray, cfg: ExperimentConfig) -> np.ndarray:
    """Mean acceleration over each row's interval, [len(vel) - 1].

    Row k's torques are averages over (t_k, t_k+1], and the mean acceleration
    over that interval is exactly the forward difference of the velocity. It
    uses the next row, which is fine offline and is also what keeps the model
    from reproducing it: the model only ever sees rows up to k.
    """
    if cfg.accel_smooth_window > 1:
        vel = savgol_filter(vel, cfg.accel_smooth_window, polyorder=2, mode="interp")
    return np.diff(vel) / cfg.dt


def episode_tensors(group: pd.DataFrame, cfg: ExperimentConfig) -> Tuple[torch.Tensor, torch.Tensor]:
    """Turn one episode's rows into unscaled features and auxiliary channels.

    Returns:
        features [T - 1, feature_dim] and aux [T - 1, 5] holding the ideal MIT
        torque, both measured torques, the acceleration and the within-row
        reaction coefficient. The episode's last row is dropped because it has
        no following velocity.
    """
    def column(name: str) -> torch.Tensor:
        return torch.tensor(group[name].to_numpy(dtype=np.float32))

    cmd_pos, cmd_vel, kp, kd, tau_ff = (column(name) for name in cfg.command_cols)
    pos, vel = (column(name) for name in cfg.state_cols)

    raw = raw_features(cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel, cfg.torque_limit)
    features = stack_history(raw, cfg.history_window)[:-1]

    accel = torch.tensor(
        acceleration(group[cfg.state_cols[1]].to_numpy(dtype=np.float64), cfg),
        dtype=torch.float32,
    )
    aux = torch.stack([
        raw[:-1, TAU_MIT_INDEX],
        column(cfg.motor_torque_col)[:-1],
        column(cfg.sensor_torque_col)[:-1],
        accel,
        reaction_inertia(kp, kd, cfg.dt)[:-1],
    ], dim=-1)
    return features, aux


class EpisodeDataset(Dataset):
    """One sample per episode: a full feature sequence and its torques.

    Episodes whose length differs from ``cfg.episode_len`` are dropped, since
    the model is rolled out over a fixed horizon. ``episode_ids`` records which
    source episode each sample came from, which is what lets a split be built
    from the CSV's own metadata rather than from positional arithmetic.
    """

    def __init__(
        self,
        df: pd.DataFrame,
        cfg: ExperimentConfig,
        scaler: Optional[Scaler] = None,
    ):
        self.cfg = cfg
        self.episode_ids: List[int] = []

        missing = [name for name in required_columns(cfg) if name not in df.columns]
        if missing:
            raise ValueError(
                f"The dataset has no {', '.join(missing)} column(s). See the "
                f"data format section of actuator_model/README.md."
            )

        features: List[torch.Tensor] = []
        aux: List[torch.Tensor] = []
        groups = df.groupby("episode_id")
        for episode_id, group in sorted(groups, key=lambda item: item[0]):
            if len(group) != cfg.episode_len:
                continue
            episode_features, episode_aux = episode_tensors(group, cfg)
            features.append(episode_features)
            aux.append(episode_aux)
            self.episode_ids.append(int(episode_id))

        if not features:
            raise ValueError(
                f"No episode has exactly {cfg.episode_len} rows; check "
                f"episode_len against the CSV."
            )

        self.u_data = torch.stack(features)
        self.aux_data = torch.stack(aux)

        dropped = groups.ngroups - len(self.episode_ids)
        if dropped:
            print(f"Warning: dropped {dropped} episode(s) with unexpected length")

        if scaler is None:
            tau_mit = self.aux_data[..., AUX_TAU_MIT]
            # The output residual is taken with the prior inertia; it only sets
            # the scale, the trained inertia enters through the loss.
            residuals = torch.stack([
                self.aux_data[..., AUX_TAU_MOTOR] - tau_mit,
                self.aux_data[..., AUX_TAU_SENSOR]
                + cfg.inertia_init * self.aux_data[..., AUX_ACCEL] - tau_mit,
            ], dim=-1)
            scaler = Scaler.fit(self.u_data, residuals, self.aux_data[..., AUX_TAU_SENSOR])
        self.scaler = scaler
        self.u_data = self.scaler.normalize_u(self.u_data)

    def __len__(self) -> int:
        return self.u_data.shape[0]

    def __getitem__(self, index: int) -> Tuple[torch.Tensor, torch.Tensor]:
        return self.u_data[index], self.aux_data[index]


def episode_signal_types(df: pd.DataFrame, dataset: EpisodeDataset) -> Dict[int, str]:
    """Map each sample index to the signal type that excited it.

    Read from the ``signal_type`` column the bench writes. A CSV without that
    column is treated as a single type, so the split falls back to a plain
    fixed stride.
    """
    if SIGNAL_TYPE_COL in df.columns:
        by_episode = df.groupby("episode_id")[SIGNAL_TYPE_COL].first().to_dict()
        return {i: by_episode[ep] for i, ep in enumerate(dataset.episode_ids)}

    print(f"Warning: '{SIGNAL_TYPE_COL}' column missing, the split is not stratified")
    return {i: "UNKNOWN" for i in range(len(dataset))}


def stratified_split(
    types: Dict[int, str], cfg: ExperimentConfig
) -> Tuple[List[int], List[int]]:
    """Split sample indices so every signal type is represented in validation.

    Each signal type is bucketed separately and sampled at a fixed stride, so
    validation covers every type whatever ``cfg.val_ratio`` is set to.
    """
    buckets: Dict[str, List[int]] = {}
    for index, signal_type in types.items():
        buckets.setdefault(signal_type, []).append(index)

    stride = max(2, round(1.0 / cfg.val_ratio))
    train_indices: List[int] = []
    val_indices: List[int] = []
    for indices in buckets.values():
        held_out = set(indices[::stride])
        val_indices.extend(sorted(held_out))
        train_indices.extend(i for i in indices if i not in held_out)

    return sorted(train_indices), sorted(val_indices)


def describe_split(
    types: Dict[int, str],
    train_indices: Sequence[int],
    val_indices: Sequence[int],
) -> str:
    """Per-type breakdown of the split, for the training log."""
    lines = []
    for name in sorted({t for t in types.values()}):
        n_train = sum(1 for i in train_indices if types[i] == name)
        n_val = sum(1 for i in val_indices if types[i] == name)
        lines.append(f"  {name:<14} train {n_train:>4}  val {n_val:>4}")
    return "\n".join(lines)
