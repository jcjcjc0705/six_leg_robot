"""Train the cascaded NSSM and the rotor inertia on bench data.

Reads ``cfg.data_file``, writes the checkpoint and scaler named by the config,
and logs scalars for TensorBoard, all under ``cfg.experiment_dir``.

Usage, from the repo root:

    python -m actuator_model.train
    tensorboard --logdir results/<experiment>/runs

All settings come from actuator_model/config.py. Edit that file and re-run;
this script takes no command-line arguments.
"""

import os
import time

import pandas as pd
import torch
import torch.optim as optim
from torch.optim.lr_scheduler import ExponentialLR
from torch.utils.data import DataLoader, Subset

try:
    from torch.utils.tensorboard import SummaryWriter
except ImportError:  # tensorboard is optional; training still runs without it
    SummaryWriter = None

from .config import DEFAULT_CONFIG as cfg
from .dataset import (
    AUX_ACCEL, AUX_REACTION, AUX_TAU_MIT, AUX_TAU_MOTOR, AUX_TAU_SENSOR,
    EpisodeDataset, describe_split, episode_signal_types, stratified_split,
)
from .metrics import r2_score
from .model import build_model, predict_torques, predicted_measurements


def set_seeds(config) -> None:
    torch.manual_seed(config.seed)
    if config.deterministic:
        torch.backends.cudnn.deterministic = True
        torch.backends.cudnn.benchmark = False
        print("Determinism enabled: cuDNN autotuning off, runs are slower")


def pick_device(config) -> torch.device:
    if config.device == "auto":
        return torch.device("cuda" if torch.cuda.is_available() else "cpu")
    return torch.device(config.device)


def format_duration(seconds: float) -> str:
    if seconds < 60:
        return f"{seconds:.0f}s"
    if seconds < 3600:
        return f"{seconds / 60:.0f}m"
    return f"{seconds / 3600:.1f}h"


def predict_batch(model, scaler, u_batch, aux_batch):
    """Predicted and measured torques for a batch, [batch, seq_len, 2] each.

    Channel 0 is the reported motor torque, channel 1 the torque sensor. The
    acceleration-dependent terms are added here, which is where the inertia
    and the within-step share get their gradient.
    """
    tau_motor, tau_output = predict_torques(model, scaler, u_batch, aux_batch[..., AUX_TAU_MIT])
    predicted = torch.stack(predicted_measurements(
        model, tau_motor, tau_output, aux_batch[..., AUX_ACCEL], aux_batch[..., AUX_REACTION]
    ), dim=-1)
    measured = torch.stack(
        [aux_batch[..., AUX_TAU_MOTOR], aux_batch[..., AUX_TAU_SENSOR]], dim=-1
    )
    return predicted, measured


def sequence_loss(measured: torch.Tensor, predicted: torch.Tensor, scaler, burn_in: int) -> torch.Tensor:
    """Sum of per-channel mean squared error over the rollout, burn-in excluded."""
    error = (predicted[:, burn_in:] - measured[:, burn_in:]) / scaler.torque_scale
    return sum(torch.mean(error[..., c] ** 2) for c in range(error.shape[-1]))


def run_epoch(model, scaler, loader, device, config, optimizer=None, progress_label=None):
    """Run one pass. Passing an optimizer switches to training mode.

    ``progress_label`` turns on a per-batch line that is overwritten in place,
    so a long epoch visibly moves without filling the scrollback. It is printed
    only when stdout is a terminal, leaving redirected logs clean.
    """
    is_training = optimizer is not None
    model.train(is_training)
    show_progress = progress_label is not None and os.isatty(1)

    loss_sum = 0.0
    r2_sum = 0.0
    batches = len(loader)
    with torch.set_grad_enabled(is_training):
        for index, (u_batch, aux_batch) in enumerate(loader, start=1):
            u_batch = u_batch.to(device)
            aux_batch = aux_batch.to(device)

            predicted, measured = predict_batch(model, scaler, u_batch, aux_batch)
            loss = sequence_loss(measured, predicted, scaler, config.burn_in_steps)

            if is_training:
                optimizer.zero_grad()
                loss.backward()
                optimizer.step()

            loss_sum += loss.item()
            r2_sum += r2_score(measured[:, config.burn_in_steps:].detach(),
                               predicted[:, config.burn_in_steps:].detach())

            if show_progress:
                print(f"\r  {progress_label} batch {index}/{batches} "
                      f"loss {loss_sum / index:.5f} R2 {r2_sum / index * 100:.1f}%",
                      end="", flush=True)

    if show_progress:
        # Erase the transient line so the epoch summary starts on a clean row.
        print("\r\033[K", end="", flush=True)

    return loss_sum / batches, r2_sum / batches


def train() -> None:
    set_seeds(cfg)
    os.makedirs(cfg.model_dir, exist_ok=True)
    os.makedirs(cfg.scaler_dir, exist_ok=True)

    device = pick_device(cfg)
    print(f"Working directory: {os.getcwd()}")
    print(f"Device: {device}")
    print(f"Model: state_dim={cfg.state_dim} hidden_dim={cfg.hidden_dim} "
          f"seq_len={cfg.seq_len} history_window={cfg.history_window}")

    if not os.path.exists(cfg.data_file):
        raise FileNotFoundError(f"Data file not found: {cfg.data_file}")

    print(f"Loading {os.path.abspath(cfg.data_file)}")
    df = pd.read_csv(cfg.data_file)

    dataset = EpisodeDataset(df, cfg)
    print(f"Episodes: {len(dataset)} usable of {df['episode_id'].nunique()} in file")

    dataset.scaler.save(cfg.scaler_save_path)
    print(f"Scaler saved to {os.path.abspath(cfg.scaler_save_path)}")
    scaler = dataset.scaler.to(device)

    signal_types = episode_signal_types(df, dataset)
    train_indices, val_indices = stratified_split(signal_types, cfg)
    print(f"Split at val_ratio={cfg.val_ratio}: "
          f"{len(train_indices)} train / {len(val_indices)} val")
    print(describe_split(signal_types, train_indices, val_indices))

    train_loader = DataLoader(
        Subset(dataset, train_indices), batch_size=cfg.batch_size, shuffle=True
    )
    val_loader = DataLoader(
        Subset(dataset, val_indices), batch_size=cfg.batch_size, shuffle=False
    )

    model = build_model(cfg).to(device)
    scalars = ("log_inertia", "within_step_raw")
    network_parameters = [p for name, p in model.named_parameters() if name not in scalars]
    groups = [
        {"params": network_parameters, "lr": cfg.learning_rate},
        {"params": [model.within_step_raw], "lr": cfg.inertia_learning_rate},
    ]
    if cfg.learn_inertia:
        groups.append({"params": [model.log_inertia], "lr": cfg.inertia_learning_rate})
    optimizer = optim.Adam(groups)
    scheduler = ExponentialLR(optimizer, gamma=cfg.lr_decay_gamma)

    writer = None
    if SummaryWriter is None:
        print("Warning: tensorboard is not installed, scalar logging disabled")
    else:
        run_dir = os.path.join(cfg.tensorboard_dir, f"{cfg.run_name}_{int(time.time())}")
        writer = SummaryWriter(run_dir)
        print(f"Logging to {run_dir}")

    best_val_loss = float("inf")
    print(f"Training start: {cfg.epochs} epochs, "
          f"{len(train_loader)} train + {len(val_loader)} val batches per epoch, "
          f"inertia starts at {cfg.inertia_init:.5f} kg*m^2")
    training_start = time.time()
    for epoch in range(cfg.epochs):
        epoch_start = time.time()
        label = f"Epoch {epoch + 1}/{cfg.epochs}"
        train_loss, train_r2 = run_epoch(
            model, scaler, train_loader, device, cfg, optimizer, progress_label=f"{label} train"
        )
        val_loss, val_r2 = run_epoch(
            model, scaler, val_loader, device, cfg, progress_label=f"{label} val"
        )
        epoch_seconds = time.time() - epoch_start
        inertia = model.inertia.item()
        within_step = model.within_step.item()

        if writer is not None:
            writer.add_scalars("Loss", {"Train": train_loss, "Val": val_loss}, epoch)
            writer.add_scalars("Accuracy_R2", {"Train": train_r2, "Val": val_r2}, epoch)
            writer.add_scalar("Inertia", inertia, epoch)
            writer.add_scalar("Within_step", within_step, epoch)

        if (epoch + 1) % cfg.log_every == 0:
            # ETA from the mean epoch so far, which is steadier than taking the
            # most recent epoch alone.
            mean_epoch = (time.time() - training_start) / (epoch + 1)
            eta = mean_epoch * (cfg.epochs - epoch - 1)
            print(f"Epoch [{epoch + 1}/{cfg.epochs}] "
                  f"loss {train_loss:.5f}/{val_loss:.5f} "
                  f"R2 {train_r2 * 100:.1f}%/{val_r2 * 100:.1f}% "
                  f"inertia {inertia:.5f} within-step {within_step:.2f} "
                  f"{epoch_seconds:.1f}s ETA {format_duration(eta)}", flush=True)

        if val_loss < best_val_loss:
            best_val_loss = val_loss
            torch.save(model.state_dict(), cfg.model_save_path)

        scheduler.step()

    if writer is not None:
        writer.close()
    print(f"Training finished in {format_duration(time.time() - training_start)}. "
          f"Best val loss: {best_val_loss:.6f}")
    print(f"Model: {os.path.abspath(cfg.model_save_path)}")


if __name__ == "__main__":
    train()
