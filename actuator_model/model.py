"""Neural state-space model of one actuator.

Built through :func:`build_model` by training and inference alike, so the two
always instantiate the same architecture. :func:`load_model` adds the
checkpoint named by the config.
"""

import math
from typing import List, Tuple

import torch
import torch.nn as nn

from .config import ExperimentConfig
from .features import Scaler, reaction_inertia


class NSSM(nn.Module):
    """Discrete-time non-linear state-space model.

        y_t     = g(x_t) + D u_t
        x_{t+1} = (1 - a) x_t + a f(x_t, u_t)

    The state update is a residual (forward Euler) step whose leak rate ``a`` is
    learned through a sigmoid, initialised small so the state starts out nearly
    constant and backpropagation through several hundred steps stays stable.

    Both output paths start at zero, so an untrained model predicts a zero
    residual: it begins as the ideal MIT actuator and learns the departure.
    """

    def __init__(self, state_dim: int, input_dim: int, output_dim: int, hidden_dim: int):
        super().__init__()
        self.state_dim = state_dim

        self.f_net = nn.Sequential(
            nn.Linear(state_dim + input_dim, hidden_dim),
            nn.Tanh(),
            nn.Linear(hidden_dim, hidden_dim),
            nn.Tanh(),
            nn.Linear(hidden_dim, state_dim),
        )
        self.g_net = nn.Sequential(
            nn.Linear(state_dim, 32),
            nn.Tanh(),
            nn.Linear(32, output_dim),
        )
        # Direct feedthrough from input to output.
        self.d_net = nn.Linear(input_dim, output_dim, bias=False)
        # sigmoid(-2.0) ~ 0.12
        self.alpha_raw = nn.Parameter(torch.tensor([-2.0]))

        nn.init.zeros_(self.g_net[2].weight)
        nn.init.zeros_(self.g_net[2].bias)
        nn.init.zeros_(self.d_net.weight)

    def step(self, u_t: torch.Tensor, state: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
        """Advance one row.

        Args:
            u_t: [batch, input_dim]
            state: [batch, state_dim]

        Returns:
            The output for this row and the state for the next one.
        """
        alpha = torch.sigmoid(self.alpha_raw)
        y_t = self.g_net(state) + self.d_net(u_t)
        next_state = (1.0 - alpha) * state + alpha * self.f_net(torch.cat((state, u_t), dim=1))
        return y_t, next_state

    def forward(self, u_sequence: torch.Tensor, x_initial: torch.Tensor) -> torch.Tensor:
        """Roll the model over an input sequence.

        Args:
            u_sequence: [batch, seq_len, input_dim]
            x_initial: [batch, state_dim]

        Returns:
            [batch, seq_len, output_dim]
        """
        state = x_initial
        outputs: List[torch.Tensor] = []
        for t in range(u_sequence.shape[1]):
            y_t, state = self.step(u_sequence[:, t, :], state)
            outputs.append(y_t.unsqueeze(1))
        return torch.cat(outputs, dim=1)


class CascadedActuator(nn.Module):
    """Two NSSM stages plus the rotor inertia.

    The electrical stage maps the MIT command and joint state to the torque
    the drive reports from its current. The mechanical stage takes the same
    inputs plus the electrical stage's prediction, detached so output-side
    error does not back-propagate into it, and predicts the torque at the
    output shaft. Both predict a residual on the ideal MIT torque.

    Two things depend on a row's acceleration, which is not known until the
    row has been simulated, so neither network can supply them. Both are single
    parameters, trained through :func:`predicted_measurements` and handed to
    the simulator as armature, where the physics engine solves them together
    with the rest of the mass:

      - the rotor inertia;
      - ``within_step``, the share of the drive's PD response that happens
        inside one row. Without it the networks would have to predict the
        acceleration, which means learning the bench's load.

    Output channel 0 is the electrical stage, channel 1 the mechanical stage.
    """

    def __init__(self, state_dim: int, feature_dim: int, hidden_dim: int,
                 inertia_init: float, learn_inertia: bool, within_step_init: float):
        super().__init__()
        self.stage_electrical = NSSM(state_dim, feature_dim, 1, hidden_dim)
        self.stage_mechanical = NSSM(state_dim, feature_dim + 1, 1, hidden_dim)
        # Trained in log space: stays positive and starts exactly at the prior.
        self.log_inertia = nn.Parameter(
            torch.tensor(math.log(inertia_init)), requires_grad=learn_inertia
        )
        # Trained through a sigmoid: stays between 0 and 1.
        self.within_step_raw = nn.Parameter(
            torch.tensor(math.log(within_step_init / (1.0 - within_step_init)))
        )

    @property
    def inertia(self) -> torch.Tensor:
        return torch.exp(self.log_inertia)

    @property
    def within_step(self) -> torch.Tensor:
        return torch.sigmoid(self.within_step_raw)

    def armature(self, kp: float, kd: float, dt: float) -> float:
        """What to set a joint's armature to when it runs with these gains."""
        return self.inertia.item() + self.within_step.item() * reaction_inertia(kp, kd, dt)

    def forward(self, features: torch.Tensor, initial_states) -> torch.Tensor:
        res_motor = self.stage_electrical(features, initial_states[0])
        mechanical_input = torch.cat([features, res_motor.detach()], dim=2)
        res_output = self.stage_mechanical(mechanical_input, initial_states[1])
        return torch.cat([res_motor, res_output], dim=2)

    def initial_states(self, batch_size: int, device) -> list:
        """Zero initial state for each stage."""
        return [
            torch.zeros(batch_size, stage.state_dim, device=device)
            for stage in (self.stage_electrical, self.stage_mechanical)
        ]


def predict_torques(model: CascadedActuator, scaler: Scaler, features: torch.Tensor,
                    tau_mit: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
    """Roll the model over normalised features and return torques in N*m.

    Args:
        features: [batch, seq_len, feature_dim], already normalised.
        tau_mit: [batch, seq_len] ideal MIT torque of the same rows.

    Returns:
        The reported motor torque and the output-shaft torque, [batch, seq_len]
        each, as the simulator applies them: computed from the start of each
        row. Use :func:`predicted_measurements` to compare with recorded data.
    """
    states = model.initial_states(features.shape[0], features.device)
    residuals = scaler.denormalize_r(model(features, states))
    return tau_mit + residuals[..., 0], tau_mit + residuals[..., 1]


def predicted_measurements(model: CascadedActuator, tau_motor: torch.Tensor,
                           tau_output: torch.Tensor, accel: torch.Tensor,
                           reaction: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
    """What the drive and the torque sensor should read, given the motion.

    Takes the torques of :func:`predict_torques` and adds the two terms that
    depend on the row's acceleration: the drive's PD response within the row,
    which lowers both readings, and the rotor's own inertia, which sits between
    the drive and the sensor. ``reaction`` is ``features.reaction_inertia`` of
    the row's gains.
    """
    within_row = model.within_step * reaction * accel
    return tau_motor - within_row, tau_output - within_row - model.inertia * accel


def build_model(cfg: ExperimentConfig) -> CascadedActuator:
    """Construct the model described by the config."""
    return CascadedActuator(cfg.state_dim, cfg.feature_dim, cfg.hidden_dim,
                            cfg.inertia_init, cfg.learn_inertia, cfg.within_step_init)


def load_model(cfg: ExperimentConfig, device) -> CascadedActuator:
    """Build the model and restore the checkpoint named by the config."""
    model = build_model(cfg).to(device)
    model.load_state_dict(torch.load(cfg.model_save_path, map_location=device))
    model.eval()
    return model
