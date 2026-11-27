"""Export every model package's single step as ONNX, model.onnx next to its weights.

Usage, from the repo root (needs the onnx package next to PyTorch):

    python -m actuator_model.export_onnx

Isaac Sim's motor model node (isaac_sim_hardware's motor_model_node.py, in the
robot stack) runs packages with onnxruntime, so the robot image needs no
PyTorch; Isaac Lab keeps loading the package itself (package.py). The model is
defined once, here in PyTorch, and the ONNX file is checked against it.

The graph is one call of the package's module (runtime.py's interface),
batched over joints, output shaft side:

    inputs   cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel    [N] float32
             state                                         [N, S] float32
    outputs  tau_output, tau_motor                         [N]
             state_next                                    [N, S]

A stateless module (the ideal actuator) gets a state of size 1 that passes
through. The numbers the node needs from package.json are copied into the
model's metadata under ``six_leg.actuator`` (JSON): kind, state_size,
rotor_inertia, within_step, dt, torque_limit, delay_steps (0 until packages
record a delay, 5.3). Every package directory under ``cfg.package_root`` is
exported; this script takes no command-line arguments.
"""

import json
import os

import numpy as np
import torch
import torch.nn as nn

from .config import DEFAULT_CONFIG as cfg
from .package import META_FILE, load_package

ONNX_FILE = "model.onnx"
META_KEY = "six_leg.actuator"
INPUTS = ["cmd_pos", "cmd_vel", "kp", "kd", "tau_ff", "pos", "vel", "state"]
OUTPUTS = ["tau_output", "tau_motor", "state_next"]


class Step(nn.Module):
    def __init__(self, module: nn.Module, state_size: int):
        super().__init__()
        self.module = module
        self.state_size = state_size

    def forward(self, cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel, state):
        if self.state_size == 0:
            out, mot, _ = self.module(cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel, state[:, :0])
            return out, mot, state * 1.0
        return self.module(cmd_pos, cmd_vel, kp, kd, tau_ff, pos, vel, state)


def random_inputs(count: int, state_size: int, torque_limit: float, seed: int = 0):
    g = torch.Generator().manual_seed(seed)
    r = lambda scale: (torch.rand(count, generator=g) * 2 - 1) * scale
    kp = torch.rand(count, generator=g) * 2 * cfg.nominal_kp
    kd = torch.rand(count, generator=g) * 2 * cfg.nominal_kd
    state = torch.randn(count, max(state_size, 1), generator=g) * 0.1
    return [r(1.0), r(5.0), kp, kd, r(0.2 * torque_limit), r(1.0), r(5.0), state]


def export(directory: str) -> None:
    import onnx
    import onnxruntime as ort

    package = load_package(directory)
    module = package.module
    state_size = int(module.initial_state(1).shape[1])
    step = Step(module, state_size).eval()
    path = os.path.join(directory, ONNX_FILE)
    example = random_inputs(4, state_size, package.torque_limit)
    axes = {name: {0: "joints"} for name in INPUTS + OUTPUTS}
    with torch.no_grad():
        torch.onnx.export(step, tuple(example), path, input_names=INPUTS, output_names=OUTPUTS,
                          dynamic_axes=axes, opset_version=17, dynamo=False)

    meta = {
        "kind": package.meta["kind"],
        "actuator": package.meta.get("actuator"),
        "state_size": max(state_size, 1),
        "rotor_inertia": package.rotor_inertia,
        "within_step": package.within_step,
        "dt": package.dt,
        "torque_limit": package.torque_limit,
        "delay_steps": int(package.meta.get("delay_steps", 0)),
        "created": package.meta.get("created"),
    }
    model = onnx.load(path)
    entry = model.metadata_props.add()
    entry.key, entry.value = META_KEY, json.dumps(meta)
    onnx.save(model, path)

    # The same step in PyTorch and onnxruntime, on inputs it wasn't traced with.
    test = random_inputs(24, state_size, package.torque_limit, seed=1)
    with torch.no_grad():
        expected = [t.numpy() for t in step(*test)]
    session = ort.InferenceSession(path, providers=["CPUExecutionProvider"])
    got = session.run(None, {name: t.numpy() for name, t in zip(INPUTS, test)})
    error = max(float(np.max(np.abs(e - g))) for e, g in zip(expected, got))
    print(f"{path}: {meta['kind']}, state {meta['state_size']}, max |onnx - torch| {error:.2e}")
    if error > 1e-4:
        raise RuntimeError(f"{path} doesn't match the package ({error:.2e})")


def main() -> None:
    root = cfg.package_root
    for name in sorted(os.listdir(root)):
        directory = os.path.join(root, name)
        if os.path.isfile(os.path.join(directory, META_FILE)):
            export(directory)


if __name__ == "__main__":
    main()
