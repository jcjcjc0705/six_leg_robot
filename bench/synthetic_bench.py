"""A pretend bench: writes the datasets the real bench will write.

It simulates one MIT-mode actuator driving a load through a torque sensor, so
the identification pipeline can be run and checked before the hardware exists.
The actuator it pretends to be is described by the ``syn_*`` settings and is
deliberately not ideal: the reported torque is mis-scaled and saturates, the
current loop lags, the command arrives late, and the gearbox has friction.

Usage, from the repo root:

    python -m bench.synthetic_bench

Writes ``cfg.data_file`` and ``cfg.test_file``, overwriting both. All settings
come from actuator_model/config.py; this script takes no command-line arguments.
"""

import os
from typing import List

import numpy as np
import pandas as pd

from actuator_model.config import DEFAULT_CONFIG as cfg
from actuator_model.signals import (
    EpisodePlan, build_test_schedule, build_training_schedule, render_command,
)


def simulate(config, plans: List[EpisodePlan], rng: np.random.Generator) -> pd.DataFrame:
    """Run every episode of a schedule and return the recorded rows.

    All episodes are integrated side by side. Each starts at rest at zero.

    The shaft is rigid, so one equation of motion covers the rotor and the
    load, and the sensor between them reads the torque the load side takes:

        (J_rotor + J_load) * w' = tau_gear - friction - load
        tau_sensor              = J_load * w' + load

    Torques are averaged over each row, which makes the recorded sensor torque
    plus ``J_rotor`` times the row's mean acceleration equal the mean of
    ``tau_gear - friction``. That is the quantity the model's output stage is
    trained to predict.
    """
    count = len(plans)
    rows = config.episode_len
    substeps = config.syn_substeps
    h = config.dt / substeps

    cmd_pos = np.stack([render_command(config, plan, rows, rng) for plan in plans])
    kp = np.array([plan.kp for plan in plans])
    kd = np.array([plan.kd for plan in plans])
    load_inertia = np.array([plan.load_inertia for plan in plans])
    brake = np.array([plan.brake_torque for plan in plans])

    inertia = config.syn_rotor_inertia + load_inertia
    derate_span = config.syn_no_load_speed - config.syn_knee_speed

    pos = np.zeros(count)
    vel = np.zeros(count)
    tau_reported = np.zeros(count)

    rec_pos = np.zeros((count, rows))
    rec_vel = np.zeros((count, rows))
    rec_motor = np.zeros((count, rows))
    rec_sensor = np.zeros((count, rows))

    for k in range(rows):
        rec_pos[:, k] = pos
        rec_vel[:, k] = vel

        # The drive keeps acting on the previous command until this one lands.
        delayed = k - config.syn_command_delay_rows
        target = cmd_pos[:, delayed] if delayed >= 0 else np.zeros(count)

        sum_reported = np.zeros(count)
        sum_sensor = np.zeros(count)
        for _ in range(substeps):
            tau_ref = kp * (target - pos) - kd * vel
            # Available torque falls with speed, but only when driving the motion.
            motoring = tau_ref * vel > 0.0
            derate = np.clip((config.syn_no_load_speed - np.abs(vel)) / derate_span, 0.0, 1.0)
            limit = config.torque_limit * np.where(motoring, derate, 1.0)
            tau_ref = np.clip(tau_ref, -limit, limit)

            tau_reported += h / config.syn_current_time_constant * (tau_ref - tau_reported)
            tau_gear = config.syn_kt_scale * tau_reported * (
                1.0 - config.syn_kt_saturation * (tau_reported / config.torque_limit) ** 2
            )
            friction = (config.syn_viscous_friction * vel
                        + config.syn_coulomb_friction * np.tanh(vel / config.syn_friction_speed))
            load = brake * np.tanh(vel / config.syn_brake_speed)

            accel = (tau_gear - friction - load) / inertia
            sum_reported += tau_reported
            sum_sensor += load_inertia * accel + load

            vel = vel + h * accel
            pos = pos + h * vel

        rec_motor[:, k] = sum_reported / substeps
        rec_sensor[:, k] = sum_sensor / substeps

    rec_pos += rng.normal(0.0, config.syn_pos_noise, rec_pos.shape)
    rec_vel += rng.normal(0.0, config.syn_vel_noise, rec_vel.shape)
    rec_motor += rng.normal(0.0, config.syn_torque_noise, rec_motor.shape)
    rec_sensor += rng.normal(0.0, config.syn_torque_noise, rec_sensor.shape)

    def per_row(values) -> np.ndarray:
        return np.repeat(np.asarray(values), rows)

    return pd.DataFrame({
        "time": np.arange(count * rows) * config.dt,
        "episode_id": per_row(np.arange(count)),
        "signal_type": per_row([plan.signal_type for plan in plans]),
        "cmd_pos": cmd_pos.ravel(),
        "cmd_vel": 0.0,
        "cmd_kp": per_row(kp),
        "cmd_kd": per_row(kd),
        "cmd_tau_ff": 0.0,
        "pos": rec_pos.ravel(),
        "vel": rec_vel.ravel(),
        "tau_motor": rec_motor.ravel(),
        "tau_sensor": rec_sensor.ravel(),
        "load_inertia": per_row(load_inertia),
        "brake_torque": per_row(brake),
    })


def describe(df: pd.DataFrame, config) -> str:
    """One-paragraph summary of what a dataset covers."""
    tau_mit = df["cmd_kp"] * (df["cmd_pos"] - df["pos"]) - df["cmd_kd"] * df["vel"]
    saturated = float((tau_mit.abs() >= config.torque_limit).mean())
    return (
        f"  episodes            : {df['episode_id'].nunique()} x {config.episode_len} rows "
        f"({len(df) * config.dt:.0f} s)\n"
        f"  speed range         : {df['vel'].min():+.2f} .. {df['vel'].max():+.2f} rad/s\n"
        f"  sensor torque range : {df['tau_sensor'].min():+.1f} .. {df['tau_sensor'].max():+.1f} N*m\n"
        f"  ideal torque clipped: {saturated * 100:.1f}% of rows"
    )


def collect(config, plans: List[EpisodePlan], path: str, rng: np.random.Generator) -> None:
    df = simulate(config, plans, rng)
    if not np.isfinite(df.select_dtypes("number").to_numpy()).all():
        raise RuntimeError("The simulation diverged; nothing was written.")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    df.to_csv(path, index=False, float_format="%.6g")
    print(f"Wrote {os.path.abspath(path)}")
    print(describe(df, config))


def main() -> None:
    rng = np.random.default_rng(cfg.seed)
    print(f"Synthetic actuator: rotor inertia {cfg.syn_rotor_inertia} kg*m^2, "
          f"torque limit {cfg.torque_limit} N*m, row period {cfg.dt * 1000:.0f} ms")
    collect(cfg, build_training_schedule(cfg, rng), cfg.data_file, rng)
    collect(cfg, build_test_schedule(cfg, rng), cfg.test_file, rng)


if __name__ == "__main__":
    main()
