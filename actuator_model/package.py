"""The actuator model package: what the simulators load.

A package is a directory holding two files that only make sense together:

    weights.pt      the module's parameters and scaling constants
    package.json    how to rebuild the module, the rotor inertia and
                    within-step share it was trained with, and metadata

The simulator applies the module's torque and sets each joint's armature to
``package.armature(kp, kd)`` for the gains that joint runs with.

:func:`load_package` rebuilds the module with the classes in runtime.py, so
whoever loads a package needs this ``actuator_model`` package importable. See
runtime.py for the interface every loaded module has.
"""

import json
import os
import time
from dataclasses import dataclass
from typing import Dict, Tuple

import numpy as np
import pandas as pd
import torch
import torch.nn as nn

from .config import ExperimentConfig
from .features import reaction_inertia
from .runtime import MODULE_KINDS

PACKAGE_FORMAT = 1
WEIGHTS_FILE = "weights.pt"
META_FILE = "package.json"


@dataclass
class ActuatorPackage:
    module: nn.Module
    rotor_inertia: float    # kg*m^2, joint side
    within_step: float      # share of the PD response inside one step, 0 to 1
    dt: float               # s, the step the module was trained at
    torque_limit: float     # N*m
    meta: Dict

    def armature(self, kp: float, kd: float) -> float:
        """Armature for a joint running with these gains, kg*m^2.

        The rotor inertia plus the part of the drive's PD response that happens
        inside one step. Only valid at the package's own ``dt``.
        """
        return self.rotor_inertia + self.within_step * reaction_inertia(kp, kd, self.dt)


def save_package(directory: str, module: nn.Module, cfg: ExperimentConfig,
                 rotor_inertia: float, within_step: float, extra: Dict) -> str:
    """Write a module's weights and metadata. Returns the directory."""
    kinds = [kind for kind, cls in MODULE_KINDS.items() if type(module) is cls]
    if not kinds:
        raise TypeError(f"{type(module).__name__} is not a known actuator module")

    os.makedirs(directory, exist_ok=True)
    torch.save(module.state_dict(), os.path.join(directory, WEIGHTS_FILE))

    meta = {
        "format": PACKAGE_FORMAT,
        "actuator": cfg.actuator,
        "kind": kinds[0],
        "arguments": module.arguments(),
        "rotor_inertia": rotor_inertia,
        "within_step": within_step,
        # For reference only; load_package derives it from the two values above.
        "armature_at_nominal_gains": rotor_inertia + within_step * reaction_inertia(
            cfg.nominal_kp, cfg.nominal_kd, cfg.dt),
        "nominal_kp": cfg.nominal_kp,
        "nominal_kd": cfg.nominal_kd,
        "dt": cfg.dt,
        "torque_limit": cfg.torque_limit,
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    meta.update(extra)
    with open(os.path.join(directory, META_FILE), "w") as handle:
        json.dump(meta, handle, indent=4)
    return directory


def load_package(directory: str, device="cpu") -> ActuatorPackage:
    """Load a package written by :func:`save_package`."""
    with open(os.path.join(directory, META_FILE), "r") as handle:
        meta = json.load(handle)
    if meta.get("format") != PACKAGE_FORMAT:
        raise ValueError(
            f"{directory} is package format {meta.get('format')}, "
            f"this code reads format {PACKAGE_FORMAT}"
        )
    module = MODULE_KINDS[meta["kind"]](**meta["arguments"])
    module.load_state_dict(
        torch.load(os.path.join(directory, WEIGHTS_FILE), map_location=device)
    )
    module.to(device).eval()
    return ActuatorPackage(module, meta["rotor_inertia"], meta["within_step"],
                           meta["dt"], meta["torque_limit"], meta)


def step_through(module: nn.Module, group: pd.DataFrame,
                 cfg: ExperimentConfig) -> Tuple[np.ndarray, np.ndarray]:
    """Drive an actuator module with one recorded episode, one row per call.

    This is how a simulator uses the module. Returns the output torque and the
    reported motor torque for every row of the episode.
    """
    def column(name: str) -> torch.Tensor:
        return torch.tensor(group[name].to_numpy(dtype=np.float32))

    commands = [column(name) for name in cfg.command_cols]
    states = [column(name) for name in cfg.state_cols]

    state = module.initial_state(1)
    tau_output, tau_motor = [], []
    with torch.no_grad():
        for row in range(len(group)):
            inputs = [series[row:row + 1] for series in commands + states]
            output, motor, state = module(*inputs, state)
            tau_output.append(output.item())
            tau_motor.append(motor.item())
    return np.array(tau_output), np.array(tau_motor)
