"""Closed-loop check: does a packaged actuator reproduce the recorded motion?

A low torque error on recorded data does not show that a model is good enough
to simulate with. In a simulator the model's own torque decides the next state
it is given, so its errors feed back. This script closes that loop without a
simulator: it replays every test episode with the recorded commands, the
packaged actuator and the bench's known load, stepping at the package's own
``dt`` the way a physics engine with explicit joint torque does, and compares
the resulting motion with the recording.

The load is the one the dataset describes per episode: the ``load_inertia`` and
``brake_torque`` columns. The joint's inertia is that load plus
``package.armature(kp, kd)``.

The ideal MIT actuator is replayed next to the trained package, as the
baseline the simulation would otherwise run on.

Usage, from the repo root:

    python -m bench.closed_loop_check

Reads ``cfg.test_file`` and the package in ``cfg.package_dir``, and writes
figures to ``cfg.plot_dir``. All settings come from actuator_model/config.py;
this script takes no command-line arguments.
"""

import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import numpy as np
import pandas as pd
import torch

from actuator_model.config import DEFAULT_CONFIG as cfg
from actuator_model.package import ActuatorPackage, load_package
from actuator_model.runtime import IdealActuator

LOAD_COLS = ("load_inertia", "brake_torque")


def complete_episodes(df: pd.DataFrame, config) -> pd.DataFrame:
    lengths = df.groupby("episode_id")["episode_id"].transform("size")
    return df[lengths == config.episode_len]


def replay(package: ActuatorPackage, df: pd.DataFrame, config):
    """Replay every episode of ``df`` side by side.

    Returns the simulated position and velocity, [episodes, rows] each.

    The actuator torque is held over the step, as an explicit joint effort is.
    The brake is stepped implicitly: it is a stiff friction, which a physics
    engine also solves as a constraint rather than as an applied torque.
    """
    count = df["episode_id"].nunique()
    rows = config.episode_len

    def table(name: str) -> torch.Tensor:
        return torch.tensor(df[name].to_numpy(dtype=np.float32)).reshape(count, rows)

    commands = [table(name) for name in config.command_cols]
    load_inertia, brake = (table(name)[:, 0] for name in LOAD_COLS)
    kp, kd = commands[2][:, 0], commands[3][:, 0]
    inertia = load_inertia + package.armature(kp, kd)

    pos = table(config.state_cols[0])[:, 0].clone()
    vel = table(config.state_cols[1])[:, 0].clone()
    state = package.module.initial_state(count)
    positions, velocities = [pos.clone()], [vel.clone()]

    with torch.no_grad():
        for k in range(rows - 1):
            tau, _, state = package.module(*[series[:, k] for series in commands], pos, vel, state)

            slip = torch.tanh(vel / config.syn_brake_speed)
            load = brake * slip
            brake_slope = brake / config.syn_brake_speed * (1.0 - slip * slip)

            vel = vel + config.dt * (tau - load) / (inertia + config.dt * brake_slope)
            pos = pos + config.dt * vel
            positions.append(pos.clone())
            velocities.append(vel.clone())

    return torch.stack(positions, dim=1), torch.stack(velocities, dim=1)


def ideal_package(config, rotor_inertia: float) -> ActuatorPackage:
    """The ideal MIT actuator, given the same rotor inertia as the trained one."""
    module = IdealActuator(config.torque_limit, config.knee_speed, config.no_load_speed)
    return ActuatorPackage(module, rotor_inertia, 1.0, config.dt, config.torque_limit, {})


def report(df: pd.DataFrame, results: dict, config) -> None:
    """Print position and velocity RMSE per load inertia."""
    count = df["episode_id"].nunique()
    rows = config.episode_len
    pos_true = torch.tensor(df[config.state_cols[0]].to_numpy(dtype=np.float32)).reshape(count, rows)
    vel_true = torch.tensor(df[config.state_cols[1]].to_numpy(dtype=np.float32)).reshape(count, rows)
    load_inertia = df[LOAD_COLS[0]].to_numpy().reshape(count, rows)[:, 0]

    for level in sorted(set(load_inertia)) + [None]:
        mask = torch.ones(count, dtype=torch.bool) if level is None else torch.tensor(load_inertia == level)
        label = "all episodes" if level is None else f"load inertia {level:g} kg*m^2"
        print(f"{label} ({int(mask.sum())} episodes):")
        for name, (pos, vel) in results.items():
            pos_rmse = (pos[mask] - pos_true[mask]).pow(2).mean().sqrt().item()
            vel_rmse = (vel[mask] - vel_true[mask]).pow(2).mean().sqrt().item()
            print(f"  {name:<14} position RMSE {pos_rmse:.4f} rad, velocity RMSE {vel_rmse:.3f} rad/s")


def plot_episode(index: int, df: pd.DataFrame, results: dict, config) -> str:
    rows = config.episode_len
    episode = df.iloc[index * rows:(index + 1) * rows]
    time_axis = np.arange(rows) * config.dt

    plt.figure(figsize=(12, 7))
    plt.suptitle(
        f"Closed-loop replay, test episode {int(episode['episode_id'].iloc[0])}: "
        f"load inertia {episode['load_inertia'].iloc[0]:g} kg*m^2, "
        f"brake {episode['brake_torque'].iloc[0]:g} N*m", fontsize=13)

    for panel, (column, title) in enumerate(zip(config.state_cols, ("Position [rad]", "Velocity [rad/s]"))):
        plt.subplot(2, 1, panel + 1)
        if panel == 0:
            plt.plot(time_axis, episode[config.command_cols[0]], "k:", linewidth=1, label="Target")
        plt.plot(time_axis, episode[column], "g-", linewidth=2, alpha=0.6, label="Recorded")
        for (name, series), style in zip(results.items(), ("r--", "b-.")):
            plt.plot(time_axis, series[panel][index].numpy(), style, linewidth=1.3, label=name)
        plt.title(title)
        plt.legend(loc="upper right")
        plt.grid(True, alpha=0.3)
    plt.xlabel("Time [s]")
    plt.tight_layout()
    plt.subplots_adjust(top=0.9)

    path = os.path.join(config.plot_dir, f"closed_loop_{int(episode['episode_id'].iloc[0])}.png")
    plt.savefig(path, dpi=150)
    plt.close()
    return path


def check() -> None:
    for path in (cfg.test_file, os.path.join(cfg.package_dir, "package.json")):
        if not os.path.exists(path):
            raise FileNotFoundError(f"Required file not found: {path}")

    df = complete_episodes(pd.read_csv(cfg.test_file), cfg)
    missing = [name for name in LOAD_COLS if name not in df.columns]
    if missing:
        raise ValueError(f"{cfg.test_file} has no {', '.join(missing)} column(s); "
                         f"the load has to be known to replay against it.")

    package = load_package(cfg.package_dir)
    print(f"Package {os.path.abspath(cfg.package_dir)}: rotor inertia "
          f"{package.rotor_inertia:.5f} kg*m^2, within-step share {package.within_step:.2f}")

    results = {
        "trained model": replay(package, df, cfg),
        "ideal MIT": replay(ideal_package(cfg, package.rotor_inertia), df, cfg),
    }
    report(df, results, cfg)

    os.makedirs(cfg.plot_dir, exist_ok=True)
    episode_ids = list(df["episode_id"].unique())
    for episode_id in cfg.viz_test_episodes:
        if episode_id in episode_ids:
            print(f"Saved {plot_episode(episode_ids.index(episode_id), df, results, cfg)}")


if __name__ == "__main__":
    check()
