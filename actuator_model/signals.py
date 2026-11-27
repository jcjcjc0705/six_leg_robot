"""Excitation signal generation and episode scheduling.

Pure NumPy with no PyTorch or hardware dependency, so waveforms can be
generated and plotted anywhere, and the synthetic bench and the real one draw
from the same schedule.

The excitation is the MIT position target. Every generator produces a waveform
shape at unit amplitude; :func:`render_command` scales it to the episode's
share of ``cfg.cmd_amplitude`` and holds it at the policy's command rate.
"""

import math
from typing import Dict, List, NamedTuple, Optional, Tuple

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.signal import chirp, sawtooth

from .config import ExperimentConfig


class EpisodePlan(NamedTuple):
    """One episode's recipe: the waveform, the gains and the load."""

    signal_type: str
    amplitude_fraction: float
    param_range: Optional[Tuple[float, float]]
    sign: int
    kp: float
    kd: float
    load_inertia: float
    brake_torque: float


# ----------------------------------------------------------------------
# Generators, all sharing the (cfg, plan, length, rng) signature
# ----------------------------------------------------------------------

def _make_steps(cfg: ExperimentConfig, plan: EpisodePlan, length: int,
                rng: np.random.Generator) -> np.ndarray:
    """A new target every command period, the way a policy issues them.

    ``plan.param_range`` is the standard deviation of one step as a share of
    the amplitude. The walk is clipped to the unit band.
    """
    hold = cfg.command_hold_steps
    count = math.ceil(length / hold)
    step = rng.uniform(*plan.param_range)

    values = np.zeros(count)
    value = 0.0
    for index in range(count):
        value = float(np.clip(value + rng.normal(0.0, step), -1.0, 1.0))
        values[index] = value
    return plan.sign * np.repeat(values, hold)[:length]


def _make_prbs(cfg: ExperimentConfig, plan: EpisodePlan, length: int,
               rng: np.random.Generator) -> np.ndarray:
    """Alternating-sign square pulses with randomised hold times.

    ``plan.param_range`` is the hold time in command periods. The large jumps
    are what drive the actuator into its torque and speed limits.
    """
    u = np.zeros(length)
    min_hold, max_hold = int(plan.param_range[0]), int(plan.param_range[1])

    index = 0
    sign = plan.sign
    while index < length:
        level = sign * rng.uniform(0.3, 1.0)
        periods = int(rng.integers(min_hold, max_hold + 1))
        end = min(index + periods * cfg.command_hold_steps, length)
        u[index:end] = level
        sign *= -1
        index = end
    return u


def _make_chirp(cfg: ExperimentConfig, plan: EpisodePlan, length: int,
                rng: np.random.Generator) -> np.ndarray:
    """Linear frequency sweep across the plan's range."""
    t = np.arange(length) * cfg.dt
    low, high = plan.param_range
    return plan.sign * chirp(t, f0=low, t1=t[-1], f1=high, method="linear")


# Hz, one tone drawn from each. The top band stops at 8 Hz, which the 50 Hz
# command rate still resolves with six samples per cycle.
MULTISINE_BANDS = ((0.2, 1.0), (1.0, 3.0), (3.0, 8.0))


def _make_multisine(cfg: ExperimentConfig, plan: EpisodePlan, length: int,
                    rng: np.random.Generator) -> np.ndarray:
    """Sum of three randomised tones, one per band of MULTISINE_BANDS."""
    t = np.arange(length) * cfg.dt

    u = np.zeros(length)
    normaliser = 0.0
    for low, high in MULTISINE_BANDS:
        weight = rng.uniform(0.5, 1.5)
        frequency = rng.uniform(low, high)
        u += weight * np.sin(2.0 * np.pi * frequency * t + rng.uniform(0, 2 * np.pi))
        normaliser += 1.5
    return plan.sign * u / normaliser


# Share of the amplitude a reversal episode uses. Kept small so the joint
# crosses zero speed slowly, where friction dominates the torque.
REVERSAL_SCALE = 0.3


def _make_reversal(cfg: ExperimentConfig, plan: EpisodePlan, length: int,
                   rng: np.random.Generator) -> np.ndarray:
    """Slow triangle wave: repeated low-speed direction changes."""
    t = np.arange(length) * cfg.dt
    frequency = rng.uniform(*plan.param_range)
    phase = rng.uniform(0, 2 * np.pi)
    return plan.sign * REVERSAL_SCALE * sawtooth(2.0 * np.pi * frequency * t + phase, 0.5)


def _make_smooth_noise(cfg: ExperimentConfig, plan: EpisodePlan, length: int,
                       rng: np.random.Generator) -> np.ndarray:
    """Cubic spline through alternating-sign random key points.

    ``plan.param_range`` is the key-point rate in Hz. Successive points
    alternate in sign, so placing them half a period apart puts the waveform's
    fundamental at the drawn frequency.
    """
    frequency = rng.uniform(*plan.param_range)
    spacing = max(1, int((1.0 / (2.0 * frequency)) / cfg.dt))
    num_points = length // spacing + 2

    x_key = np.linspace(0, length, num_points)
    magnitudes = rng.uniform(0.1, 1.0, num_points)
    signs = np.ones(num_points)
    signs[1::2] = -1

    spline = CubicSpline(x_key, magnitudes * signs)
    return plan.sign * np.clip(spline(np.arange(length)), -1.0, 1.0)


GENERATORS = {
    "STEPS": _make_steps,
    "PRBS": _make_prbs,
    "CHIRP": _make_chirp,
    "MULTISINE": _make_multisine,
    "REVERSAL": _make_reversal,
    "SMOOTH_NOISE": _make_smooth_noise,
}


def hold_at_command_rate(signal: np.ndarray, hold: int) -> np.ndarray:
    """Sample once per command period and hold, as the policy's output is."""
    return np.repeat(signal[::hold], hold)[:len(signal)]


def render_command(cfg: ExperimentConfig, plan: EpisodePlan, length: int,
                   rng: np.random.Generator) -> np.ndarray:
    """Build the position-target sequence for one episode, in radians."""
    generator = GENERATORS.get(plan.signal_type)
    if generator is None:
        raise ValueError(
            f"Unknown signal type {plan.signal_type!r}, expected one of {sorted(GENERATORS)}"
        )
    shape = generator(cfg, plan, length, rng)
    command = shape * plan.amplitude_fraction * cfg.cmd_amplitude
    return hold_at_command_rate(command, cfg.command_hold_steps)


# ----------------------------------------------------------------------
# Scheduling
# ----------------------------------------------------------------------

AMPLITUDE_FRACTIONS = (0.25, 0.5, 0.75, 1.0)


def frequency_split_levels(num_episodes: int) -> List[int]:
    """Powers of two up to sqrt(num_episodes), coarsest first.

    Sets how finely a signal type's parameter range is subdivided, so the
    schedule sweeps from wide ranges down to narrow ones.
    """
    if num_episodes < 2:
        return [1]
    levels = [1]
    current = 2
    while current <= int(math.sqrt(num_episodes)):
        levels.append(current)
        current *= 2
    return sorted(levels, reverse=True)


def _draw_conditions(cfg: ExperimentConfig,
                     rng: np.random.Generator) -> Tuple[float, float, float, float]:
    """Gains and load for the episode at ``index``.

    The inertia and brake level are drawn at random rather than cycled, so
    they do not fall into step with the interleaved signal types.
    """
    spread = cfg.gain_spread
    kp = cfg.nominal_kp * rng.uniform(1.0 - spread, 1.0 + spread)
    kd = cfg.nominal_kd * rng.uniform(1.0 - spread, 1.0 + spread)
    load_inertia = float(rng.choice(cfg.load_inertias))
    return kp, kd, load_inertia, float(rng.choice(cfg.brake_levels))


def build_type_schedule(
    signal_type: str,
    num_episodes: int,
    ranges: Dict[str, Tuple[float, float]],
) -> List[Tuple[str, float, Tuple[float, float], int]]:
    """Grid-sweep amplitude share x sub-range x sign for one signal type."""
    full_range = ranges.get(signal_type, (0.1, 1.0))

    schedule = []
    while len(schedule) < num_episodes:
        for fraction in AMPLITUDE_FRACTIONS:
            for splits in frequency_split_levels(num_episodes):
                edges = np.linspace(full_range[0], full_range[1], splits + 1)
                # PRBS ranges are integer hold counts; collapse degenerate splits.
                if signal_type == "PRBS" and len(np.unique(edges.astype(int))) < len(edges):
                    edges = np.array([full_range[0], full_range[1]])
                for i in range(len(edges) - 1):
                    for sign in (1, -1):
                        schedule.append(
                            (signal_type, fraction, (float(edges[i]), float(edges[i + 1])), sign)
                        )
    return schedule[:num_episodes]


def split_episode_counts(
    total_episodes: int, signal_mix: Tuple[Tuple[str, float], ...]
) -> Dict[str, int]:
    """Divide episodes by ratio, giving the remainder to the last signal type."""
    counts: Dict[str, int] = {}
    assigned = 0
    for name, ratio in signal_mix[:-1]:
        counts[name] = int(total_episodes * ratio)
        assigned += counts[name]
    counts[signal_mix[-1][0]] = total_episodes - assigned
    return counts


def build_training_schedule(cfg: ExperimentConfig,
                            rng: np.random.Generator) -> List[EpisodePlan]:
    """Interleave the per-type schedules into the episode order to be recorded.

    Interleaving spreads every signal type across the whole session, so a drift
    part-way through, such as the motor warming up, does not land on one type.
    """
    counts = split_episode_counts(cfg.total_episodes, cfg.signal_mix)
    per_type = {
        name: build_type_schedule(name, count, cfg.signal_ranges)
        for name, count in counts.items()
    }

    schedule: List[EpisodePlan] = []
    longest = max((len(plans) for plans in per_type.values()), default=0)
    for i in range(longest):
        for name, _ in cfg.signal_mix:
            if i < len(per_type[name]):
                waveform = per_type[name][i]
                schedule.append(EpisodePlan(*waveform, *_draw_conditions(cfg, rng)))
    return schedule


def build_test_schedule(cfg: ExperimentConfig,
                        rng: np.random.Generator) -> List[EpisodePlan]:
    """Held-out schedule: one signal type the training set never uses."""
    param_range = cfg.signal_ranges.get(cfg.test_signal_type)
    return [
        EpisodePlan(
            cfg.test_signal_type,
            AMPLITUDE_FRACTIONS[index % len(AMPLITUDE_FRACTIONS)],
            param_range,
            1 if index % 2 == 0 else -1,
            *_draw_conditions(cfg, rng),
        )
        for index in range(cfg.test_episodes)
    ]
