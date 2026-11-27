"""Write the motor model hypotheses: plausible ways the real DM drives may differ from their ideal
packages, as packages next to them, for testing how well a policy tolerates a wrong motor model
(sim_isaaclab's gait tasks, docs/ARCHITECTURE.md 12, 2026-11-24). Until the drives' NSSM models are
trained, the truth is somewhere around these.

Usage, from the repo root:

    python -m actuator_model.hypotheses
    python -m actuator_model.export_onnx      # model.onnx for Isaac Sim (needs onnx, onnxruntime)

Writes actuator_model/models/<motor>-<hypothesis>/ (weights.pt, package.json) for each motor in
ideal.DATASHEETS:

  ideal   (not written here: ideal.py's <motor>-ideal) the datasheet's ideal drive, with the rotor
          inertia measured with the current loop at I_BW 2000 (5.6).
  slow    a slower drive than measured: the rotor inertia as at I_BW 1000 (x 1.75 / 1.35: the loop
          leaves the back EMF uncompensated, less so at a higher bandwidth; ARCHITECTURE 12,
          2026-11-24), and 2 physics steps (10 ms) of delay of its own, as much as the 100 Hz
          feedback can't resolve (13).
  lossy   the gearbox's friction measured on the bench, and 15 % less torque and speed (battery
          sag, heat). DM-J10010, output shaft (12, 2026-11-18): about 1.8 N*m to get moving, then
          1.0 N*m at 5 rad/s and 1.7-2.2 N*m at 15 rad/s, so a Stribeck curve from 1.8 N*m at rest
          to 0.5 N*m Coulomb, plus 0.095 N*m*s/rad. DM-J4310: not measured; the same scaled by its
          rated torque (3 / 40).

Held out: never trained with, only run (sim_isaaclab/scripts/eval_gait.py), to see whether a policy
copes with a drive outside what it was trained on:

  worst   slow and lossy together, each within the range trained with, never together.
  late    ideal, but 4 physics steps (20 ms) of delay of its own: 40 ms in all, past slow's 30.
  weak    lossy, further: 30 % less torque and speed, 1.5 x the friction.
  extreme all of them past the range: weak's torque and friction, late's delay, and the rotor
          inertia 1.6 x ideal's.
"""

import dataclasses
import os

from .config import DEFAULT_CONFIG as cfg
from .ideal import DATASHEETS
from .package import save_package
from .runtime import IdealActuator

SLOW_INERTIA = 1.75 / 1.35          # I_BW 1000 vs 2000, from the bench's pulses
SLOW_DELAY_STEPS = 2
LOSSY_DERATE = 0.85
FRICTION_10010 = dict(static_friction=1.8, coulomb_friction=0.5, viscous_friction=0.095, stribeck_speed=1.0)
# The friction's sign is smoothed over friction_speed; its slope static / friction_speed acts as an
# explicit damping, kept under a quarter of 2 x rotor inertia / dt (27.6 and 1.0) at the bench's
# friction (weak's and extreme's 1.5 x: under half).
FRICTION_SPEED = {"dm10010": 0.3, "dm4310": 1.0}

# name: (rotor inertia x, delay steps of its own, torque and speed x, friction x bench's,
#        held out, description)
HYPOTHESES = {
    "slow": (SLOW_INERTIA, SLOW_DELAY_STEPS, 1.0, 0.0, False,
             "rotor inertia as at I_BW 1000 (x1.30), 10 ms delay of its own"),
    "lossy": (1.0, 0, LOSSY_DERATE, 1.0, False,
              "bench gearbox friction (Stribeck), 15 % less torque and speed"),
    "worst": (SLOW_INERTIA, SLOW_DELAY_STEPS, LOSSY_DERATE, 1.0, True,
              "slow and lossy together"),
    "late": (1.0, 4, 1.0, 0.0, True,
             "ideal with 20 ms delay of its own"),
    "weak": (1.0, 0, 0.70, 1.5, True,
             "30 % less torque and speed, 1.5 x the bench friction"),
    "extreme": (1.6, 4, 0.70, 1.5, True,
                "rotor inertia x1.6, 20 ms delay of its own, 30 % less torque and speed, 1.5 x the bench friction"),
}
DESCRIPTIONS = {name: h[-1] for name, h in HYPOTHESES.items()}


def hypothesis(motor: str, name: str):
    """(module, rotor inertia, extra package.json entries) of a motor's hypothesis."""
    inertia, delay, derate, friction_scale, held_out, _ = HYPOTHESES[name]
    sheet = DATASHEETS[motor]
    friction = {}
    if friction_scale:
        scale = friction_scale * sheet["torque_limit"] / DATASHEETS["dm10010"]["torque_limit"]
        friction = {k: (v * scale if k.endswith("friction") else v) for k, v in FRICTION_10010.items()}
        friction["friction_speed"] = FRICTION_SPEED[motor]
    module = IdealActuator(sheet["torque_limit"] * derate, sheet["knee_speed"] * derate,
                           sheet["no_load_speed"] * derate, **friction)
    extra = {"delay_steps": delay} if delay else {}
    if held_out:
        extra["held_out"] = True
    return module, sheet["rotor_inertia"] * inertia, extra


def main() -> None:
    for motor, sheet in DATASHEETS.items():
        for name in DESCRIPTIONS:
            module, inertia, extra = hypothesis(motor, name)
            motor_cfg = dataclasses.replace(cfg, actuator=motor, torque_limit=module.torque_limit,
                                            knee_speed=module.knee_speed, no_load_speed=module.no_load_speed)
            directory = os.path.join(cfg.package_root, f"{motor}-{name}")
            save_package(directory, module, motor_cfg, rotor_inertia=inertia, within_step=1.0,
                         extra={"source": "hypothesis", "hypothesis": name,
                                "description": DESCRIPTIONS[name], **extra})
            print(f"{directory}: {DESCRIPTIONS[name]}; {module.arguments()}, rotor inertia {inertia:.5f}, "
                  f"delay {extra.get('delay_steps', 0)} steps")


if __name__ == "__main__":
    main()
