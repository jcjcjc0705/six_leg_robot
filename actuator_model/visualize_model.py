"""Plot a trained model's predictions against recorded data.

Rolls the checkpoint over the episodes in ``cfg.viz_train_episodes`` and
``cfg.viz_test_episodes`` and writes one figure per episode to
``cfg.plot_dir``. Each torque panel also shows the ideal MIT actuator, which is
what the simulation would use without this model.

Usage, from the repo root:

    python -m actuator_model.visualize_model

All settings come from actuator_model/config.py. Edit that file and re-run;
this script takes no command-line arguments.
"""

import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import numpy as np
import pandas as pd
import torch

from .config import DEFAULT_CONFIG as cfg
from .dataset import (
    AUX_ACCEL, AUX_REACTION, AUX_TAU_MIT, AUX_TAU_MOTOR, AUX_TAU_SENSOR, episode_tensors,
)
from .features import Scaler
from .metrics import r2_score, rmse
from .model import load_model, predict_torques, predicted_measurements


def predict(model, scaler: Scaler, group: pd.DataFrame, config) -> dict:
    """Roll the model over an episode. Every series is [T - 1], in N*m."""
    features, aux = episode_tensors(group, config)
    tau_mit, accel, reaction = aux[:, AUX_TAU_MIT], aux[:, AUX_ACCEL], aux[:, AUX_REACTION]
    with torch.no_grad():
        tau_motor, tau_output = predict_torques(
            model, scaler, scaler.normalize_u(features).unsqueeze(0), tau_mit.unsqueeze(0)
        )
        motor_model, sensor_model = predicted_measurements(
            model, tau_motor[0], tau_output[0], accel, reaction
        )
        # The ideal actuator, given the same acceleration terms.
        motor_ideal, sensor_ideal = predicted_measurements(model, tau_mit, tau_mit, accel, reaction)
    return {
        "motor_true": aux[:, AUX_TAU_MOTOR].numpy(),
        "motor_model": motor_model.numpy(),
        "motor_ideal": motor_ideal.numpy(),
        "sensor_true": aux[:, AUX_TAU_SENSOR].numpy(),
        "sensor_model": sensor_model.numpy(),
        "sensor_ideal": sensor_ideal.numpy(),
    }


def plot_episode(label: str, group: pd.DataFrame, series: dict, config) -> str:
    """Write one figure: command and motion, then the two torque channels."""
    time_axis = np.arange(len(group) - 1) * config.dt
    burn = config.burn_in_steps

    plt.figure(figsize=(12, 12))
    signal = group["signal_type"].iloc[0] if "signal_type" in group.columns else ""
    plt.suptitle(f"Episode {label} {signal}", fontsize=16)

    plt.subplot(4, 1, 1)
    plt.plot(time_axis, group[config.command_cols[0]].values[:-1], "k--", label="Target")
    plt.plot(time_axis, group[config.state_cols[0]].values[:-1], "b-", label="Position")
    plt.title("Position [rad]")
    plt.legend(loc="upper right")
    plt.grid(True, alpha=0.3)

    plt.subplot(4, 1, 2)
    plt.plot(time_axis, group[config.state_cols[1]].values[:-1], "b-")
    plt.title("Velocity [rad/s]")
    plt.grid(True, alpha=0.3)

    panels = (("motor", "Reported motor torque"), ("sensor", "Torque sensor"))
    for panel, (key, title) in enumerate(panels):
        true_series = series[f"{key}_true"]
        model_series = series[f"{key}_model"]
        ideal_series = series[f"{key}_ideal"]

        plt.subplot(4, 1, panel + 3)
        plt.plot(time_axis, true_series, "g-", linewidth=2, alpha=0.6, label="Measured")
        plt.plot(time_axis, ideal_series, color="0.6", linewidth=1, label="Ideal MIT")
        plt.plot(time_axis, model_series, "r--", linewidth=1.5, label="Model")
        plt.title(
            f"{title} [N*m] | model R2 {r2_score(true_series[burn:], model_series[burn:]) * 100:.2f}% "
            f"RMSE {rmse(true_series[burn:], model_series[burn:]):.3f} "
            f"| ideal RMSE {rmse(true_series[burn:], ideal_series[burn:]):.3f}"
        )
        plt.legend(loc="upper right")
        plt.grid(True, alpha=0.3)
    plt.xlabel("Time [s]")

    plt.tight_layout()
    plt.subplots_adjust(top=0.94)

    path = os.path.join(config.plot_dir, f"pred_{label}.png")
    plt.savefig(path, dpi=150)
    plt.close()
    return path


def summarise(name: str, model, scaler, df: pd.DataFrame, config) -> None:
    """Print RMSE over every complete episode of a dataset, model against ideal."""
    collected = {}
    for _, group in df.groupby("episode_id"):
        if len(group) != config.episode_len:
            continue
        for key, values in predict(model, scaler, group, config).items():
            collected.setdefault(key, []).append(values[config.burn_in_steps:])
    if not collected:
        return
    merged = {key: np.concatenate(values) for key, values in collected.items()}
    print(f"{name}:")
    for key, title in (("motor", "reported motor torque"), ("sensor", "torque sensor")):
        print(f"  {title:<22} RMSE model {rmse(merged[f'{key}_true'], merged[f'{key}_model']):.3f} "
              f"N*m, ideal MIT {rmse(merged[f'{key}_true'], merged[f'{key}_ideal']):.3f} N*m")


def visualize() -> None:
    device = torch.device("cpu")

    for path in (cfg.model_save_path, cfg.scaler_save_path, cfg.data_file):
        if not os.path.exists(path):
            raise FileNotFoundError(f"Required file not found: {path}")

    scaler = Scaler.load(cfg.scaler_save_path)
    model = load_model(cfg, device)
    print(f"Loaded {os.path.abspath(cfg.model_save_path)}")
    print(f"Rotor inertia: {model.inertia.item():.5f} kg*m^2 "
          f"(training started from {cfg.inertia_init:.5f}), "
          f"within-step share {model.within_step.item():.2f}")

    os.makedirs(cfg.plot_dir, exist_ok=True)
    sources = [("train", cfg.data_file, cfg.viz_train_episodes)]
    if os.path.exists(cfg.test_file):
        sources.append(("test", cfg.test_file, cfg.viz_test_episodes))
    else:
        print(f"Warning: {cfg.test_file} not found, skipping the test set")

    for name, path, episode_ids in sources:
        df = pd.read_csv(path)
        summarise(name, model, scaler, df, cfg)
        for episode_id in episode_ids:
            group = df[df["episode_id"] == episode_id]
            if len(group) != cfg.episode_len:
                print(f"Episode {name} {episode_id} is missing or incomplete, skipping")
                continue
            series = predict(model, scaler, group, cfg)
            print(f"Saved {plot_episode(f'{name}_{episode_id}', group, series, cfg)}")


if __name__ == "__main__":
    visualize()
