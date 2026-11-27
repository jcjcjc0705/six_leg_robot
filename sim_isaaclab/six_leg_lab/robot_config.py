"""The robot as the training sees it, from the repository's one source of each fact (pure Python,
no Isaac): joints and their order, the stances, each joint's motor package, reduction, gains and
armature (robot/config/actuators.yaml and the packages, as sim_isaac/make_scene.py --gate does),
the control loop's delay, and the wheel model.
"""
import fnmatch
import json
import math
import os
import re

import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
ROBOT_DIR = os.path.join(REPO, 'robot')
URDF_XACRO = os.path.join(ROBOT_DIR, 'urdf', 'six_leg.xacro')
ACTUATORS_YAML = os.path.join(ROBOT_DIR, 'config', 'actuators.yaml')
MODELS_DIR = os.path.join(REPO, 'actuator_model', 'models')
USD_DIR = os.path.join(REPO, 'sim_isaaclab', 'usd')
USD_PATH = os.path.join(USD_DIR, 'six_leg.usda')          # scripts/make_usd.py
# The scene Isaac Sim's scenes are built on (sim_isaac/make_scene.py's default source) and its robot.
SOURCE_USD = os.path.normpath(os.path.join(REPO, '..', 'test_six_leg', 'test04.usd'))
SOURCE_PRIM = 'test04'


def urdf_added_masses(path=URDF_XACRO):
    """{link: kg} of the links whose mass in robot/urdf/six_leg.xacro is a xacro expression
    (${...}): mass added by hand on top of the CAD export (for now each limb's DC-DC, dcdc_mass),
    which test04.usd, imported from the export, doesn't have. make_usd.py (Isaac Lab) and
    sim_isaac/make_scene.py (Isaac Sim) write these masses over test04's; the centre of mass and the
    inertia stay test04's. A new export (plain numbers) ends it."""
    with open(path) as f:
        text = f.read()
    props = {m.group(1): float(m.group(2)) for m in
             re.finditer(r'<xacro:property\s+name="(\w+)"\s+value="([-+0-9.eE]+)"\s*/>', text)}
    masses = {}
    for m in re.finditer(r'<link name="([^"]+)">(.*?)</link>', text, re.S):
        expr = re.search(r'<mass value="\$\{([^}]*)\}"\s*/>', m.group(2))
        if expr is None:
            continue
        if not re.fullmatch(r'[\w.\s+\-*/()]+', expr.group(1)):
            raise ValueError(f'{m.group(1)}: mass expression {expr.group(1)!r}: only numbers, properties, + - * / ( )')
        masses[m.group(1)] = float(eval(expr.group(1), {'__builtins__': {}}, props))   # noqa: S307
    return masses

# The source scene's physics, which the Isaac Lab environment copies (ARCHITECTURE 12, 2026-11-24):
# TGS, CCD and stabilization on, the articulation's solver iterations 32 / 1, and no physics
# material anywhere, so PhysX's default one: friction 0.5 static and dynamic, restitution 0,
# combined by averaging.
SOLVER_ITERATIONS = (32, 1)
FRICTION = (0.5, 0.5)                                       # static, dynamic

PHYSICS_HZ = 200.0             # the motor packages are trained at this step (ARCHITECTURE 4.4)
POLICY_HZ = 50.0
DT = 1.0 / PHYSICS_HZ
DECIMATION = int(round(PHYSICS_HZ / POLICY_HZ))

LEGS = ('lf', 'lr', 'rf', 'rr')
ARMS = ('l', 'r')


def limb_joints(limb):
    """J1-J4 of a limb ('lf'... or 'arm_l', 'arm_r')."""
    if limb.startswith('arm_'):
        s = limb[-1]
        return [f'base_arm_{s}', f'arm_{s}1_{s}2', f'arm_{s}2_{s}3', f'arm_{s}3_gripper_{s}']
    return [f'base_leg_{limb}', f'leg_{limb}1_{limb}2', f'leg_{limb}2_{limb}3', f'leg_{limb}3_{limb}4']


LIMBS = list(LEGS) + [f'arm_{s}' for s in ARMS]
JOINTS = [j for limb in LIMBS for j in limb_joints(limb)]     # the policy's joint order (24)
WHEELS = [f'leg_{g}_wheel' for g in LEGS]                      # the policy's wheel order (4)

# Stances, joint -> rad (joints not listed: 0).
#   six      sim_isaac/stand.py, test04's stance: J2 = J3 = -45 deg on every limb, wrist -180 deg.
#            The grippers reach the ground too (ARCHITECTURE 12, 2026-11-24).
#   arms_up  test04's quadruped gaits: the legs as above, the arms raised (70, -40, -30 deg),
#            grippers level and forward, off the ground.
_DEG = math.pi / 180.0


def _stance(arm):
    pose = {}
    for g in LEGS:
        _, j2, j3, _ = limb_joints(g)
        pose[j2] = pose[j3] = -45 * _DEG
    for s in ARMS:
        _, j2, j3, j4 = limb_joints(f'arm_{s}')
        pose[j2], pose[j3], pose[j4] = (a * _DEG for a in arm)
    return pose


STANCES = {
    'six': _stance((-45.0, -45.0, -180.0)),
    'arms_up': _stance((70.0, -40.0, -30.0)),
}


# Motor model sets: which packages the motors run. actuators.yaml's are the '-ideal' ones;
# actuator_model/hypotheses.py writes '-slow' and '-lossy' (plausible ways the real drives may
# differ), for testing how well a policy tolerates a wrong motor model. HELD_OUT_SETS: its sets
# that are never trained with, only run (eval_gait.py), outside what the policies were trained on.
MOTOR_SETS = ('ideal', 'slow', 'lossy')
HELD_OUT_SETS = ('worst', 'late', 'weak', 'extreme')


def load_actuators(motor_set=None):
    """actuators.yaml; with motor_set, every motor runs its '<motor>-<motor_set>' package."""
    with open(ACTUATORS_YAML) as f:
        config = yaml.safe_load(f)
    if motor_set is not None:
        if motor_set not in MOTOR_SETS + HELD_OUT_SETS:
            raise ValueError(f'motor set {motor_set!r}: one of {MOTOR_SETS + HELD_OUT_SETS}')
        config['motors'] = {motor: f'{motor}-{motor_set}' for motor in config['motors']}
    return config


def joint_rule(name, config=None):
    """(package directory, reduction, nominal kp, nominal kd) of a motor joint, from actuators.yaml."""
    config = config or load_actuators()
    for rule in config['joints']:
        if fnmatch.fnmatch(name, rule['match']):
            package = config['motors'][rule['motor']]
            return (os.path.join(MODELS_DIR, package), float(rule['reduction']),
                    float(rule['kp']), float(rule['kd']))
    raise KeyError(f'{name}: no motor in {ACTUATORS_YAML}')


def package_meta(directory):
    with open(os.path.join(directory, 'package.json')) as f:
        return json.load(f)


def joint_armature(name, config=None):
    """Joint-side armature, kg*m^2: the rotor inertia through the reduction plus the within-step
    share of the PD response at the joint's nominal gains (ARCHITECTURE 5.4; make_scene.py --gate)."""
    config = config or load_actuators()
    wheels = config['wheels']
    if fnmatch.fnmatch(name, wheels['match']):
        return 0.5 * float(wheels['kd']) * DT          # the wheel's explicit velocity loop
    directory, r, kp, kd = joint_rule(name, config)
    meta = package_meta(directory)
    return r * r * float(meta['rotor_inertia']) + float(meta['within_step']) * (kd * DT / 2 + kp * DT * DT / 6)


def motor_groups(config=None):
    """[(package directory, reduction, [joints])]: the joints that share a package and a reduction,
    in JOINTS order."""
    config = config or load_actuators()
    groups = {}
    for j in JOINTS:
        directory, r, _, _ = joint_rule(j, config)
        groups.setdefault((directory, r), []).append(j)
    return [(d, r, js) for (d, r), js in groups.items()]


def policy_delay_steps(config=None):
    """Physics steps from the step a policy command is computed on to the step it starts acting:
    the robot's control loop, measured on the bench (actuators.yaml, ARCHITECTURE 12)."""
    config = config or load_actuators()
    return int(config.get('policy_delay_steps', 0))


def wheel_model(config=None):
    """The wheels' response model (5.2): delay in physics steps, accel rad/s^2, kd N*m*s/rad,
    torque limit N*m."""
    config = config or load_actuators()
    w = config['wheels']
    return int(round(float(w['delay']) * PHYSICS_HZ)), float(w['accel']), float(w['kd']), float(w['torque_limit'])
