"""What a policy of these tasks observes and does, as the deployed side reads it (pure Python).

POLICY holds the scales the environments use (env_cfg.py); policy_spec() writes the description
six_leg_control's policy_runner reads from the ONNX metadata "six_leg.policy" (its README): the
same terms in the same order, the stance as default_joint_pos, each joint's kp and kd.
gait_policy_spec() does the same for a gait policy, from its training run's environment, with its
track.
"""
import hashlib
import json
import os

from . import robot_config as rc

META_KEY = 'six_leg.policy'

POLICY = dict(
    action_scale=0.25,                    # rad per unit of action, every joint
    wheel_scale=10.0,                     # rad/s per unit of action
    obs_scale={'base_ang_vel': 0.25, 'joint_vel_rel': 0.05},
    vel_joints=rc.JOINTS + rc.WHEELS,     # joint_vel_rel's joints
)

TASK_STANCE = {
    'SixLeg-Velocity-Flat-v0': 'six',
    'SixLeg-Velocity-Flat-Play-v0': 'six',
    'SixLeg-Velocity-Flat-ArmsUp-v0': 'arms_up',
    'SixLeg-Velocity-Flat-ArmsUp-Play-v0': 'arms_up',
}


def _sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


# Gait policies (gait_env_cfg.py): the wheel speeds in the reference observation are scaled by this
# (gait.GaitReference.command).
GAIT_WHEEL_OBS_SCALE = 0.05
TRACK_KEY = 'six_leg.track'           # the ONNX metadata entry with a gait policy's track
TRACK_ARRAYS = ('q', 'wheel', 'body', 'body_vel', 'swing', 'load')
# The environment's observation functions and the deployed side's terms (policy.py)
GAIT_TERMS = {
    'isaaclab.envs.mdp.observations:base_ang_vel': 'base_ang_vel',
    'isaaclab.envs.mdp.observations:projected_gravity': 'projected_gravity',
    'isaaclab.envs.mdp.observations:joint_pos_rel': 'joint_pos_rel',
    'isaaclab.envs.mdp.observations:joint_vel_rel': 'joint_vel_rel',
    'isaaclab.envs.mdp.observations:last_action': 'last_action',
    'six_leg_lab.gait:gait_reference': 'gait_reference',
    'six_leg_lab.gait:track_error': 'track_error',
}


def gait_policy_spec(env, task=None, run=None):
    """The description of a gait policy, from its run's params/env.yaml (the environment as it was
    trained: its observation terms in their order, scales, the stance, the actions' scales), and
    its track's arrays (TRACK_ARRAYS, from sim_isaaclab/gaits/<gait>.npz), which export_policy.py
    puts into the ONNX metadata under TRACK_KEY. -> (spec, {name: array})."""
    import numpy as np

    gait, motor_set = env['gait'], env['motor_set']
    path = os.path.join(rc.REPO, 'sim_isaaclab', 'gaits', f'{gait}.npz')
    with np.load(path) as data:
        arrays = {k: np.asarray(data[k], np.float32) for k in TRACK_ARRAYS}
        meta = json.loads(str(data['meta']))
    if meta['joints'] != rc.JOINTS or meta['wheels'] != rc.WHEELS:
        raise ValueError(f'{path} has another joint order')
    observation = []
    for name, term in env['observations']['policy'].items():
        if not isinstance(term, dict) or 'func' not in term:
            continue
        kind = GAIT_TERMS.get(term['func'])
        if kind is None:
            raise ValueError(f'observation {name}: {term["func"]} has no deployed term (policy.py)')
        entry = {'term': kind}
        joints = ((term.get('params') or {}).get('asset_cfg') or {}).get('joint_names')
        if joints:
            entry['joints'] = list(joints)
        if term.get('scale') is not None:
            entry['scale'] = term['scale']
        if term.get('clip') is not None:
            entry['clip'] = list(term['clip'])
        if kind == 'gait_reference':
            # runs from before GaitReferenceCfg.lookahead existed have none
            entry['lookahead'] = [int(n) for n in env['commands']['gait'].get('lookahead') or []]
            entry['wheel_scale'] = GAIT_WHEEL_OBS_SCALE
        observation.append(entry)
    joints, wheels = env['actions']['joints'], env['actions']['wheels']
    if list(joints['joint_names']) != rc.JOINTS or list(wheels['joint_names']) != rc.WHEELS:
        raise ValueError('the actions drive another joint order')
    config = rc.load_actuators()
    rules = {j: rc.joint_rule(j, config) for j in rc.JOINTS}
    sets = rc.MOTOR_SETS if motor_set == 'mixed' else (motor_set,)
    packages = sorted({os.path.basename(rc.joint_rule(j, rc.load_actuators(s))[0]) for s in sets for j in rc.JOINTS})
    pose = env['scene']['robot']['init_state']['joint_pos']
    spec = {
        'rate_hz': rc.POLICY_HZ,
        'default_joint_pos': {j: float(pose.get(j, 0.0)) for j in rc.JOINTS},
        'observation': observation,
        'action': {
            'joints': rc.JOINTS,
            'scale': float(joints['scale']),
            'kp': {j: rules[j][2] for j in rc.JOINTS},
            'kd': {j: rules[j][3] for j in rc.JOINTS},
            'wheels': rc.WHEELS,
            'wheel_scale': float(wheels['scale']),
            'reference': 'track',
        },
        'track': {
            'gait': gait,
            'key': TRACK_KEY,
            'samples': int(len(arrays['q'])),
            'rate_hz': float(meta['rate']),
            'target_distance': float(meta['target_distance']),
            'phases': meta['phases'],
            'main_phases': meta['main_phases'],
            'limbs': meta['limbs'],
        },
        'training': {
            'task': task,
            'run': run,
            'motor_set': motor_set,
            'policy_delay_steps': rc.policy_delay_steps(config),
            'physics_hz': rc.PHYSICS_HZ,
            'motor_packages': {p: _sha256(os.path.join(rc.MODELS_DIR, p, 'package.json')) for p in packages},
            'actuators_yaml_sha256': _sha256(rc.ACTUATORS_YAML),
            'track_sha256': _sha256(path),
        },
    }
    return spec, arrays


def policy_spec(stance, task=None, run=None):
    config = rc.load_actuators()
    rules = {j: rc.joint_rule(j, config) for j in rc.JOINTS}
    pose = rc.STANCES[stance]
    packages = sorted({os.path.basename(d) for d, _, _, _ in rules.values()})
    return {
        'rate_hz': rc.POLICY_HZ,
        'default_joint_pos': {j: float(pose.get(j, 0.0)) for j in rc.JOINTS},
        'observation': [
            {'term': 'base_ang_vel', 'scale': POLICY['obs_scale']['base_ang_vel']},
            {'term': 'projected_gravity'},
            {'term': 'velocity_commands'},
            {'term': 'joint_pos_rel', 'joints': rc.JOINTS},
            {'term': 'joint_vel_rel', 'joints': POLICY['vel_joints'], 'scale': POLICY['obs_scale']['joint_vel_rel']},
            {'term': 'last_action'},
        ],
        'action': {
            'joints': rc.JOINTS,
            'scale': POLICY['action_scale'],
            'kp': {j: rules[j][2] for j in rc.JOINTS},
            'kd': {j: rules[j][3] for j in rc.JOINTS},
            'wheels': rc.WHEELS,
            'wheel_scale': POLICY['wheel_scale'],
        },
        'training': {
            'task': task,
            'run': run,
            'stance': stance,
            'policy_delay_steps': rc.policy_delay_steps(config),
            'physics_hz': rc.PHYSICS_HZ,
            'motor_packages': {p: _sha256(os.path.join(rc.MODELS_DIR, p, 'package.json')) for p in packages},
            'actuators_yaml_sha256': _sha256(rc.ACTUATORS_YAML),
        },
    }
