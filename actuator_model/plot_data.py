"""Inspect collected datasets: coverage and per-episode waveforms.

Every CSV under ``cfg.data_dir`` is read in turn. Each one gets a coverage
report on the terminal and a four-panel figure written alongside it:

  - position and torques of ``cfg.inspect_episode_id``
  - which part of the speed-torque plane the dataset reaches
  - reported motor torque against the torque sensor at near-constant speed

The last panel is the check on the drive's feedback. Points on a thin curve
mean the reported torque is repeatable and a fixed mapping can correct it;
a wide cloud means it is not.

A file that is unreadable, empty, or missing a required column is reported and
skipped, so one bad file does not stop the rest.

Usage, from the repo root:

    python -m actuator_model.plot_data

All settings come from actuator_model/config.py. Edit that file and re-run;
this script takes no command-line arguments.
"""

import glob
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import numpy as np
import pandas as pd

from .config import DEFAULT_CONFIG as cfg
from .dataset import required_columns

# rad/s^2 below which a row counts as constant speed for the feedback check.
STEADY_ACCEL = 2.0


def dataset_paths(config) -> list:
    """Every CSV under data_dir, in name order."""
    paths = sorted(glob.glob(os.path.join(config.data_dir, "*.csv")))
    if not paths:
        raise FileNotFoundError(f"No CSV files under {config.data_dir}")
    return paths


def load_dataset(path: str, config):
    """Read one CSV, or return None with a reason printed."""
    try:
        df = pd.read_csv(path)
    except (pd.errors.ParserError, pd.errors.EmptyDataError, UnicodeDecodeError) as error:
        print(f"  Skipped: {error}")
        return None
    if df.empty:
        print("  Skipped: no rows")
        return None
    missing = [name for name in ("episode_id",) + required_columns(config)
               if name not in df.columns]
    if missing:
        print(f"  Skipped: missing column(s) {', '.join(missing)}")
        return None
    return df


def ideal_torque(df: pd.DataFrame, config) -> pd.Series:
    cmd_pos, cmd_vel, kp, kd, tau_ff = (df[name] for name in config.command_cols)
    pos, vel = (df[name] for name in config.state_cols)
    return kp * (cmd_pos - pos) + kd * (cmd_vel - vel) + tau_ff


def steady_rows(df: pd.DataFrame, config) -> pd.Series:
    """Rows where the speed is nearly constant, so no torque goes into inertia."""
    vel = df[config.state_cols[1]]
    accel = vel.groupby(df["episode_id"]).diff().shift(-1) / config.dt
    return accel.abs() < STEADY_ACCEL


def report(df: pd.DataFrame, config) -> None:
    lengths = df.groupby("episode_id").size()
    complete = int((lengths == config.episode_len).sum())
    vel = df[config.state_cols[1]]
    sensor = df[config.sensor_torque_col]
    clipped = float((ideal_torque(df, config).abs() >= config.torque_limit).mean())
    non_finite = int((~np.isfinite(df.select_dtypes("number").to_numpy())).any(axis=1).sum())

    print(f"  Episodes         : {complete} complete of {len(lengths)} "
          f"({config.episode_len} rows expected)")
    print(f"  Speed            : {vel.min():+.2f} .. {vel.max():+.2f} rad/s")
    print(f"  Sensor torque    : {sensor.min():+.1f} .. {sensor.max():+.1f} N*m "
          f"(limit {config.torque_limit})")
    print(f"  Ideal MIT clipped: {clipped * 100:.1f}% of rows")
    print(f"  Constant speed   : {float(steady_rows(df, config).mean()) * 100:.1f}% of rows")
    if non_finite:
        print(f"  Non-finite rows  : {non_finite}")
    if "signal_type" in df.columns:
        counts = df.groupby("signal_type")["episode_id"].nunique()
        print("  Signal types     : " + ", ".join(f"{name} {count}" for name, count in counts.items()))
    if "load_inertia" in df.columns:
        levels = sorted(df["load_inertia"].unique())
        print("  Load inertias    : " + ", ".join(f"{level:g}" for level in levels) + " kg*m^2")
    if "brake_torque" in df.columns:
        levels = sorted(df["brake_torque"].unique())
        print("  Brake levels     : " + ", ".join(f"{level:g}" for level in levels) + " N*m")


def plot(df: pd.DataFrame, path: str, config) -> str:
    episode_ids = df["episode_id"].unique()
    episode_id = config.inspect_episode_id if config.inspect_episode_id in episode_ids else episode_ids[0]
    episode = df[df["episode_id"] == episode_id]
    time_axis = np.arange(len(episode)) * config.dt
    vel = df[config.state_cols[1]]
    sensor = df[config.sensor_torque_col]
    motor = df[config.motor_torque_col]

    plt.figure(figsize=(14, 10))
    plt.suptitle(os.path.basename(path), fontsize=16)

    plt.subplot(2, 2, 1)
    plt.plot(time_axis, episode[config.command_cols[0]], "k--", label="Target")
    plt.plot(time_axis, episode[config.state_cols[0]], "b-", label="Position")
    plt.title(f"Episode {episode_id}: position [rad]")
    plt.xlabel("Time [s]")
    plt.legend(loc="upper right")
    plt.grid(True, alpha=0.3)

    plt.subplot(2, 2, 2)
    plt.plot(time_axis, ideal_torque(episode, config).clip(-config.torque_limit, config.torque_limit),
             color="0.6", label="Ideal MIT")
    plt.plot(time_axis, episode[config.motor_torque_col], "b-", label="Reported")
    plt.plot(time_axis, episode[config.sensor_torque_col], "g-", label="Sensor")
    plt.title(f"Episode {episode_id}: torque [N*m]")
    plt.xlabel("Time [s]")
    plt.legend(loc="upper right")
    plt.grid(True, alpha=0.3)

    plt.subplot(2, 2, 3)
    plt.scatter(vel, sensor, s=1, alpha=0.1, color="tab:blue", rasterized=True)
    plt.title("Coverage: speed against sensor torque")
    plt.xlabel("Velocity [rad/s]")
    plt.ylabel("Sensor torque [N*m]")
    plt.grid(True, alpha=0.3)

    plt.subplot(2, 2, 4)
    steady = steady_rows(df, config)
    plt.scatter(motor[steady], sensor[steady], s=1, alpha=0.2, color="tab:green", rasterized=True)
    bound = config.torque_limit
    plt.plot([-bound, bound], [-bound, bound], "k:", linewidth=1, label="Equal")
    plt.title("Feedback check at constant speed")
    plt.xlabel("Reported motor torque [N*m]")
    plt.ylabel("Sensor torque [N*m]")
    plt.legend(loc="upper left")
    plt.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.subplots_adjust(top=0.93)

    figure_path = os.path.splitext(path)[0] + "_analysis.png"
    plt.savefig(figure_path, dpi=150)
    plt.close()
    return figure_path


def inspect() -> None:
    for path in dataset_paths(cfg):
        print(f"{os.path.abspath(path)}")
        df = load_dataset(path, cfg)
        if df is None:
            continue
        report(df, cfg)
        print(f"  Figure           : {plot(df, path, cfg)}")


if __name__ == "__main__":
    inspect()
