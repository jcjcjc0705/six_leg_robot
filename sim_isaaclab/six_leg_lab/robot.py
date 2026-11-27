"""The robot's Isaac Lab articulation: the robot of Isaac Sim's scenes (sim_isaaclab/usd/six_leg.usda,
scripts/make_usd.py) with the motor model packages, gains, armatures and delays of robot_config
(actuators.yaml), and the source scene's articulation solver iterations."""
from __future__ import annotations

import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg

from . import robot_config as rc
from .actuators import MixedPackageActuatorCfg, PackageActuatorCfg, WheelActuatorCfg


def robot_cfg(stance: str = 'six', delay: tuple[int, int] | None = None,
              motor_set: str | None = None) -> ArticulationCfg:
    """The articulation standing in `stance` (robot_config.STANCES).

    delay: (min, max) physics steps of the control loop, drawn at every reset; default
    actuators.yaml's policy_delay_steps for both (no randomization).
    motor_set: robot_config.MOTOR_SETS, which motor model packages the motors run (and the
    armatures that go with them); default actuators.yaml's. 'mixed': every set, one per
    environment (MixedPackageActuator; the environment needs the startup event
    actuators.apply_mixed_armature)."""
    mixed = motor_set == 'mixed'
    config = rc.load_actuators(None if mixed else motor_set)
    if delay is None:
        d = rc.policy_delay_steps(config)
        delay = (d, d)
    actuators = {}
    if mixed:
        sets = [rc.load_actuators(s) for s in rc.MOTOR_SETS]
        groups = zip(*(rc.motor_groups(c) for c in sets))
        for options in groups:
            _, r, joints = options[0]
            rules = {j: rc.joint_rule(j, config) for j in joints}
            name = f'mixed_{options[0][0].rstrip("/").split("/")[-1]}_x{r:.2f}'.replace('.', '_')
            actuators[name] = MixedPackageActuatorCfg(
                joint_names_expr=joints,
                package_dirs=[d for d, _, _ in options],
                armature_options=[{j: rc.joint_armature(j, c) for j in joints} for c in sets],
                reduction=r,
                stiffness={j: rules[j][2] for j in joints},
                damping={j: rules[j][3] for j in joints},
                armature={j: rc.joint_armature(j, sets[0]) for j in joints},
                min_delay=delay[0],
                max_delay=delay[1],
            )
    for directory, r, joints in ([] if mixed else rc.motor_groups(config)):
        rules = {j: rc.joint_rule(j, config) for j in joints}
        name = f'{directory.rstrip("/").split("/")[-1]}_x{r:.2f}'.replace('.', '_')
        actuators[name] = PackageActuatorCfg(
            joint_names_expr=joints,
            package_dir=directory,
            reduction=r,
            stiffness={j: rules[j][2] for j in joints},
            damping={j: rules[j][3] for j in joints},
            armature={j: rc.joint_armature(j, config) for j in joints},
            min_delay=delay[0],
            max_delay=delay[1],
        )
    wheel_delay, accel, kd, torque_limit = rc.wheel_model(config)
    actuators['wheels'] = WheelActuatorCfg(
        joint_names_expr=rc.WHEELS,
        effort_limit=torque_limit,
        kd=kd,
        accel=accel,
        wheel_delay=wheel_delay,
        armature={j: rc.joint_armature(j, config) for j in rc.WHEELS},
        min_delay=delay[0],
        max_delay=delay[1],
    )
    pose = {j: 0.0 for j in rc.JOINTS + rc.WHEELS}
    pose.update(rc.STANCES[stance])
    return ArticulationCfg(
        spawn=sim_utils.UsdFileCfg(
            usd_path=rc.USD_PATH,
            activate_contact_sensors=True,
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False, solver_position_iteration_count=rc.SOLVER_ITERATIONS[0],
                solver_velocity_iteration_count=rc.SOLVER_ITERATIONS[1]),
        ),
        init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, 0.5), joint_pos=pose, joint_vel={'.*': 0.0}),
        soft_joint_pos_limit_factor=0.95,
        actuators=actuators,
    )
