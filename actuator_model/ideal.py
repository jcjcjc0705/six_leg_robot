"""Export the ideal MIT actuator as a package, for use until a model is trained.

The ideal actuator outputs the MIT formula clipped to the torque limit, with
the limit falling off at speed. It has no friction and no losses, so results
obtained with it are optimistic.

Usage, from the repo root:

    python -m actuator_model.ideal

Writes a package to ``cfg.package_dir`` with ``-ideal`` appended, taking the
rotor inertia from ``cfg.inertia_init``, and one ``<motor>-ideal`` package for
each motor of the robot in DATASHEETS below (what the simulation runs until a
model of that motor is trained; robot/config/actuators.yaml picks them). An
ideal drive has no lag, so its whole PD response happens within the step and
the within-step share is 1. Settings come from actuator_model/config.py and
DATASHEETS; this script takes no command-line arguments.
"""

import dataclasses
import os

from .config import DEFAULT_CONFIG as cfg
from .package import load_package, save_package
from .runtime import IdealActuator


# The robot's motors from their datasheets (docs/ARCHITECTURE.md 5.6), output
# shaft side. The torque limit is the rated torque, the URDF's effort; the peak
# torque is not modelled. Above the rated speed (knee) the torque available for
# driving falls to zero at the no-load speed.
DATASHEETS = {
    # The rotor inertias are at the output shaft and as the commands see it, with the drive's
    # current loop at I_BW 2000 (docs/ARCHITECTURE.md 5.6): the loop does not compensate the back
    # EMF, so the drive gives less torque while the rotor accelerates, as if the rotor were about
    # 1.35 times heavier. Measured with feed-forward torque pulses on the bench (2026-11-24); the
    # rotors themselves are the drives' register 0x0C times 10^2.
    #
    # DM-J10010-2EC at 48 V. Pulses: 0.068-0.070 on the three drives; the rotor itself is
    # 0.0502-0.0523 (test04 has 0.0512).
    "dm10010": dict(torque_limit=40.0, knee_speed=10.47, no_load_speed=15.7, rotor_inertia=0.069),
    # DM-J4310-2EC, 24 V version (no-load 200 rpm). Pulses: 0.0025-0.00255; the rotor itself is
    # 0.00184.
    "dm4310": dict(torque_limit=3.0, knee_speed=12.57, no_load_speed=20.9, rotor_inertia=0.0025),
}


def export_datasheet(name: str) -> None:
    sheet = DATASHEETS[name]
    motor_cfg = dataclasses.replace(cfg, actuator=name, torque_limit=sheet["torque_limit"],
                                    knee_speed=sheet["knee_speed"], no_load_speed=sheet["no_load_speed"])
    directory = motor_cfg.package_dir + "-ideal"
    module = IdealActuator(sheet["torque_limit"], sheet["knee_speed"], sheet["no_load_speed"])
    save_package(directory, module, motor_cfg, rotor_inertia=sheet["rotor_inertia"], within_step=1.0,
                 extra={"source": "datasheet"})
    print(f"Ideal package for {name} written to {os.path.abspath(directory)}: "
          f"{sheet['torque_limit']} N*m, {sheet['knee_speed']} to {sheet['no_load_speed']} rad/s, "
          f"rotor inertia {sheet['rotor_inertia']} kg*m^2")


def export_ideal() -> None:
    directory = cfg.package_dir + "-ideal"
    module = IdealActuator(cfg.torque_limit, cfg.knee_speed, cfg.no_load_speed)
    save_package(directory, module, cfg, rotor_inertia=cfg.inertia_init, within_step=1.0, extra={})
    package = load_package(directory)
    print(f"Ideal package written to {os.path.abspath(directory)}")
    print(f"  rotor inertia {cfg.inertia_init} kg*m^2 (from inertia_init), "
          f"armature {package.armature(cfg.nominal_kp, cfg.nominal_kd):.5f} kg*m^2 at nominal gains")
    print(f"  torque limit {cfg.torque_limit} N*m, "
          f"speed limit {cfg.knee_speed} to {cfg.no_load_speed} rad/s")


if __name__ == "__main__":
    export_ideal()
    for motor in DATASHEETS:
        export_datasheet(motor)
