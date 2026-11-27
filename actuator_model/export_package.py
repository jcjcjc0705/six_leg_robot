"""Export the trained model as a package the simulators load.

Writes ``weights.pt`` and ``package.json`` to ``cfg.package_dir``. The
package carries the rotor inertia and within-step share the networks were
trained with, so all of it has to be replaced together.

Before reporting success it replays an episode through the written package one
row at a time and compares the result with the whole-episode rollout training
used. A difference there means the simulator would not see the model that was
validated.

Usage, from the repo root:

    python -m actuator_model.export_package

All settings come from actuator_model/config.py; this script takes no
command-line arguments.
"""

import os

import numpy as np
import pandas as pd
import torch

from .config import DEFAULT_CONFIG as cfg
from .dataset import AUX_ACCEL, AUX_REACTION, AUX_TAU_MIT, AUX_TAU_SENSOR, episode_tensors
from .features import Scaler
from .model import load_model, predict_torques, predicted_measurements
from .package import load_package, save_package, step_through
from .runtime import ActuatorRuntime


def rollout_error(model, scaler, group: pd.DataFrame, package) -> float:
    """Largest gap, in N*m, between stepping the package and rolling the model."""
    features, aux = episode_tensors(group, cfg)
    with torch.no_grad():
        _, tau_output = predict_torques(
            model, scaler, scaler.normalize_u(features).unsqueeze(0), aux[:, AUX_TAU_MIT].unsqueeze(0)
        )
    stepped, _ = step_through(package.module, group, cfg)
    return float(np.max(np.abs(stepped[:-1] - tau_output[0].numpy())))


def sensor_rmse(model, scaler, df: pd.DataFrame) -> dict:
    """Torque-sensor RMSE over a dataset, for the model and for the ideal MIT actuator."""
    model_error, ideal_error = [], []
    for _, group in df.groupby("episode_id"):
        if len(group) != cfg.episode_len:
            continue
        features, aux = episode_tensors(group, cfg)
        tau_mit, accel, reaction = aux[:, AUX_TAU_MIT], aux[:, AUX_ACCEL], aux[:, AUX_REACTION]
        with torch.no_grad():
            tau_motor, tau_output = predict_torques(
                model, scaler, scaler.normalize_u(features).unsqueeze(0), tau_mit.unsqueeze(0)
            )
            _, sensor_model = predicted_measurements(model, tau_motor[0], tau_output[0], accel, reaction)
            _, sensor_ideal = predicted_measurements(model, tau_mit, tau_mit, accel, reaction)
        measured = aux[cfg.burn_in_steps:, AUX_TAU_SENSOR]
        model_error.append(sensor_model[cfg.burn_in_steps:] - measured)
        ideal_error.append(sensor_ideal[cfg.burn_in_steps:] - measured)
    return {
        "sensor_rmse_model": float(torch.cat(model_error).pow(2).mean().sqrt()),
        "sensor_rmse_ideal": float(torch.cat(ideal_error).pow(2).mean().sqrt()),
    }


def export() -> None:
    for path in (cfg.model_save_path, cfg.scaler_save_path):
        if not os.path.exists(path):
            raise FileNotFoundError(f"Required file not found: {path}")

    scaler = Scaler.load(cfg.scaler_save_path)
    model = load_model(cfg, "cpu")
    rotor_inertia = model.inertia.item()
    within_step = model.within_step.item()

    extra = {
        "experiment": cfg.experiment,
        "inertia_init": cfg.inertia_init,
        "state_dim": cfg.state_dim,
        "history_window": cfg.history_window,
        "feature_names": list(cfg.feature_names),
    }
    check_file = cfg.test_file if os.path.exists(cfg.test_file) else cfg.data_file
    df = pd.read_csv(check_file)
    if os.path.exists(cfg.test_file):
        extra.update(sensor_rmse(model, scaler, df))

    directory = save_package(
        cfg.package_dir, ActuatorRuntime.from_trained(model, scaler, cfg), cfg,
        rotor_inertia, within_step, extra,
    )
    package = load_package(directory)

    first_episode = df[df["episode_id"] == df["episode_id"].iloc[0]]
    gap = rollout_error(model, scaler, first_episode, package)
    if gap > 1e-3:
        raise RuntimeError(
            f"The exported package differs from the trained model by {gap:.4f} N*m; "
            f"do not use it."
        )

    print(f"Package written to {os.path.abspath(directory)}")
    print(f"  rotor inertia : {rotor_inertia:.5f} kg*m^2 (training started from {cfg.inertia_init:.5f})")
    print(f"  within-step   : {within_step:.2f}")
    print(f"  armature      : {package.armature(cfg.nominal_kp, cfg.nominal_kd):.5f} kg*m^2 "
          f"at kp {cfg.nominal_kp:g}, kd {cfg.nominal_kd:g}")
    print(f"  step          : {cfg.dt * 1000:.0f} ms, torque limit {cfg.torque_limit} N*m")
    print(f"  row-by-row gap: {gap:.2e} N*m against the training rollout")
    if "sensor_rmse_model" in extra:
        print(f"  test RMSE     : {extra['sensor_rmse_model']:.3f} N*m "
              f"(ideal MIT actuator: {extra['sensor_rmse_ideal']:.3f} N*m)")


if __name__ == "__main__":
    export()
