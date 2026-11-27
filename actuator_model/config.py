"""Central configuration for the actuator identification pipeline.

Every tunable parameter lives here: excitation, the synthetic bench, model,
training, visualisation and data inspection. No script takes command-line
flags, so the way to change a setting is to edit this file and re-run. The
bench side and the PyTorch side both import this module, which is what keeps
their episode layout, CSV schema and feature width in agreement.

This module imports nothing heavier than the standard library, so the bench
side can use it on an interpreter without PyTorch.

The dataclass is frozen. Build a variant with ``dataclasses.replace`` rather
than mutating ``DEFAULT_CONFIG``.
"""

import os
from dataclasses import dataclass, field
from typing import Dict, Tuple


@dataclass(frozen=True)
class ExperimentConfig:
    # ------------------------------------------------------------------
    # Paths
    # ------------------------------------------------------------------
    # Every output of a run -- datasets, checkpoint, scaler, plots and
    # TensorBoard logs -- is written under results_root/experiment. Give each
    # configuration its own experiment name and nothing a previous run wrote is
    # overwritten.
    experiment: str = "synthetic_demo"
    results_root: str = "results"
    # One model package per actuator type, written to package_root/actuator.
    # The default names mark everything as coming from the synthetic bench;
    # rename both when recording a real actuator.
    actuator: str = "synthetic_demo"
    package_root: str = os.path.join("actuator_model", "models")

    # ------------------------------------------------------------------
    # Episode layout, shared by the bench and training
    # ------------------------------------------------------------------
    # One recorded row is one physics step of the simulator the model will run
    # in. Row k holds the command and joint state at time t_k and the torques
    # averaged over (t_k, t_k+1], the interval that command and state produce.
    dt: float = 0.005            # 200 Hz
    # The policy updates its target once every this many rows, 50 Hz. The
    # excitation is held the same way so the data looks like what the policy
    # will send.
    command_hold_steps: int = 4
    episode_len: int = 400       # rows per episode, 2 s
    total_episodes: int = 480
    # Leading rows left out of the loss: the latent state starts at zero and
    # needs a moment to catch up with an episode that begins mid-motion.
    burn_in_steps: int = 20

    # ------------------------------------------------------------------
    # CSV schema
    # ------------------------------------------------------------------
    command_cols: Tuple[str, ...] = ("cmd_pos", "cmd_vel", "cmd_kp", "cmd_kd", "cmd_tau_ff")
    state_cols: Tuple[str, ...] = ("pos", "vel")
    motor_torque_col: str = "tau_motor"     # the drive's current-derived torque
    sensor_torque_col: str = "tau_sensor"   # the bench torque sensor

    # ------------------------------------------------------------------
    # Actuator, joint-side SI units
    # ------------------------------------------------------------------
    # The limit the drive clips the MIT output to. It is also the clip of the
    # tau_mit feature, so it has to match what the drive is configured with.
    torque_limit: float = 40.0      # N*m
    nominal_kp: float = 100.0       # N*m/rad
    nominal_kd: float = 5.0         # N*m*s/rad
    # Each episode draws its gains from nominal * (1 +- gain_spread), the range
    # the policy training randomises over.
    gain_spread: float = 0.2
    # Rotor inertia reflected to the joint. Training starts from this value,
    # so take it from the datasheet or a regression rather than a guess. The
    # trained value is exported as the simulator's armature.
    inertia_init: float = 0.008     # kg*m^2
    learn_inertia: bool = True
    # Share of the drive's PD response that happens inside one row, between 0
    # and 1. The drive closes its loop much faster than the row rate, so the
    # torque it averages over a row already reacts to that row's acceleration.
    # A drive with no lag gives 1; current-loop lag pulls it down. Trained.
    within_step_init: float = 0.5
    # Torque-speed limit of the ideal actuator (ideal.py), from the datasheet:
    # the torque available for driving falls linearly from knee to no-load.
    knee_speed: float = 10.0        # rad/s
    no_load_speed: float = 20.0     # rad/s; 0 disables the speed limit
    # Rows of Savitzky-Golay smoothing applied to the velocity before it is
    # differenced into acceleration. 1 disables it; use an odd number.
    accel_smooth_window: int = 1

    # ------------------------------------------------------------------
    # Model
    # ------------------------------------------------------------------
    # Order matters: features.raw_features builds the channels in this order.
    feature_names: Tuple[str, ...] = (
        "err_pos", "err_vel", "vel", "kp", "kd", "tau_ff", "tau_mit",
    )
    state_dim: int = 16         # latent state order of each NSSM stage
    hidden_dim: int = 64        # width of the state-update network
    history_window: int = 3     # rows of features stacked into each input, 15 ms

    # ------------------------------------------------------------------
    # Training
    # ------------------------------------------------------------------
    batch_size: int = 16
    learning_rate: float = 6e-3
    # The inertia is one scalar trained in log space, so it takes its own rate.
    inertia_learning_rate: float = 1e-2
    epochs: int = 60
    lr_decay_gamma: float = 0.97
    val_ratio: float = 0.2
    log_every: int = 5          # epochs between progress lines
    seed: int = 42
    deterministic: bool = False # cuDNN determinism: reproducible but slower
    # "cpu", "cuda" or "auto". The model is a small network stepped in a Python
    # loop, which measured faster on the CPU than on the GPU.
    device: str = "cpu"

    # ------------------------------------------------------------------
    # Excitation
    # ------------------------------------------------------------------
    # signal_mix is the share of episodes each signal type gets.
    signal_mix: Tuple[Tuple[str, float], ...] = (
        ("STEPS", 0.3),
        ("PRBS", 0.15),
        ("CHIRP", 0.2),
        ("MULTISINE", 0.2),
        ("REVERSAL", 0.15),
    )
    # Per-type parameter range. Hz, except STEPS (step size as a share of the
    # amplitude) and PRBS (hold time in command periods). MULTISINE ignores
    # this and draws from its own bands.
    signal_ranges: Dict[str, Tuple[float, float]] = field(default_factory=lambda: {
        "STEPS": (0.05, 0.4),
        "PRBS": (5, 25),
        "CHIRP": (0.2, 6.0),
        "MULTISINE": (0.2, 8.0),
        "REVERSAL": (0.1, 0.5),
        "SMOOTH_NOISE": (0.2, 3.0),
    })
    # Largest target excursion, radians. With the nominal kp this reaches past
    # torque_limit, so the top amplitudes exercise the saturated region.
    cmd_amplitude: float = 0.8
    # Inertia on the load side of the torque sensor (brake rotor and coupling;
    # nothing at no load). Each episode draws one. A model trained on a light
    # load alone has seen little sustained saturation, so let the brake levels
    # reach the saturated region.
    load_inertias: Tuple[float, ...] = (0.02, 0.1, 0.5)     # kg*m^2
    # Load the bench applies, drawn per episode. The brake only resists.
    brake_levels: Tuple[float, ...] = (0.0, 5.0, 10.0, 20.0, 30.0)   # N*m

    # ------------------------------------------------------------------
    # Test-set collection
    # ------------------------------------------------------------------
    test_episodes: int = 40
    test_signal_type: str = "SMOOTH_NOISE"

    # ------------------------------------------------------------------
    # Synthetic bench (bench/synthetic_bench.py)
    # ------------------------------------------------------------------
    # A stand-in for the real bench, so the pipeline can be run and checked
    # before the hardware exists. These describe the pretend actuator and are
    # not read by training; only the CSV it writes is.
    syn_substeps: int = 25              # integration steps per recorded row
    syn_rotor_inertia: float = 0.012    # kg*m^2, what training should recover
    syn_command_delay_rows: int = 1     # rows before a command takes effect
    syn_current_time_constant: float = 0.004    # s, current loop lag
    syn_kt_scale: float = 0.94          # true torque per unit of reported torque
    syn_kt_saturation: float = 0.08     # share of torque lost at torque_limit
    syn_coulomb_friction: float = 0.8   # N*m
    syn_viscous_friction: float = 0.3   # N*m*s/rad
    syn_friction_speed: float = 0.05    # rad/s over which Coulomb friction turns on
    syn_brake_speed: float = 0.3        # rad/s over which the brake turns on
    syn_knee_speed: float = 10.0        # rad/s where available torque starts to fall
    syn_no_load_speed: float = 20.0     # rad/s where it reaches zero
    syn_pos_noise: float = 1e-4         # rad
    syn_vel_noise: float = 0.02         # rad/s
    syn_torque_noise: float = 0.05      # N*m, both torque channels

    # ------------------------------------------------------------------
    # Visualisation (visualize_model.py)
    # ------------------------------------------------------------------
    viz_train_episodes: Tuple[int, ...] = (0, 1, 7, 150, 300)
    viz_test_episodes: Tuple[int, ...] = (0, 3, 6)

    # ------------------------------------------------------------------
    # Data inspection (plot_data.py)
    # ------------------------------------------------------------------
    inspect_episode_id: int = 0

    # ------------------------------------------------------------------
    # Derived values
    # ------------------------------------------------------------------
    @property
    def seq_len(self) -> int:
        """Rows per training sample. The last row of an episode has no
        following velocity to difference against, so it is dropped."""
        return self.episode_len - 1

    @property
    def raw_dim(self) -> int:
        return len(self.feature_names)

    @property
    def feature_dim(self) -> int:
        return self.raw_dim * self.history_window

    @property
    def experiment_dir(self) -> str:
        """Directory holding everything this configuration produces."""
        return os.path.join(self.results_root, self.experiment)

    @property
    def data_dir(self) -> str:
        return os.path.join(self.experiment_dir, "data")

    @property
    def model_dir(self) -> str:
        return os.path.join(self.experiment_dir, "models")

    @property
    def scaler_dir(self) -> str:
        return os.path.join(self.experiment_dir, "scalers")

    @property
    def plot_dir(self) -> str:
        return os.path.join(self.experiment_dir, "plots")

    @property
    def tensorboard_dir(self) -> str:
        return os.path.join(self.experiment_dir, "runs")

    @property
    def data_file(self) -> str:
        return os.path.join(self.data_dir, "train.csv")

    @property
    def test_file(self) -> str:
        return os.path.join(self.data_dir, "test.csv")

    @property
    def run_name(self) -> str:
        return f"{self.actuator}_dim{self.state_dim}"

    @property
    def model_save_path(self) -> str:
        return os.path.join(self.model_dir, f"{self.run_name}_model.pth")

    @property
    def scaler_save_path(self) -> str:
        return os.path.join(self.scaler_dir, f"{self.actuator}_scaler.json")

    @property
    def package_dir(self) -> str:
        """Where export_package.py writes this actuator's model package."""
        return os.path.join(self.package_root, self.actuator)


DEFAULT_CONFIG = ExperimentConfig()
