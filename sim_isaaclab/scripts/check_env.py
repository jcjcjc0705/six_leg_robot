"""Check a task's robot before training: zero actions (the stance held through the motor models)
for a few seconds, then what PhysX holds (joint order, actuator groups, armatures) and how the
robot stands (base height above the ground, joint errors and torques, terminations).

    conda activate isaaclab
    python sim_isaaclab/scripts/check_env.py [--task SixLeg-Velocity-Flat-Play-v0] [--seconds 4]
"""
import argparse
import os
import sys

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--task', default='SixLeg-Velocity-Flat-Play-v0')
parser.add_argument('--num_envs', type=int, default=8)
parser.add_argument('--seconds', type=float, default=4.0)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.headless = True
app = AppLauncher(args).app

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import gymnasium as gym  # noqa: E402
import torch  # noqa: E402

import six_leg_lab  # noqa: E402,F401
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402
from six_leg_lab import robot_config as rc  # noqa: E402
from six_leg_lab.policy_spec import TASK_STANCE  # noqa: E402

cfg = parse_env_cfg(args.task, num_envs=args.num_envs)
cfg.events.reset_base.params['pose_range'] = {}             # every robot at its env origin
cfg.commands.base_velocity.ranges.lin_vel_x = (0.0, 0.0)
env = gym.make(args.task, cfg=cfg)
uw = env.unwrapped
robot = uw.scene['robot']
env.reset()

print('joints in the articulation:', robot.joint_names)
print('bodies:', robot.body_names)
arm = robot.root_physx_view.get_dof_armatures()[0]
maxf = robot.root_physx_view.get_dof_max_forces()[0]
fr = robot.root_physx_view.get_dof_friction_coefficients()[0]
kps = robot.root_physx_view.get_dof_stiffnesses()[0]
kds = robot.root_physx_view.get_dof_dampings()[0]
for name, act in robot.actuators.items():
    ids = act.joint_indices if not isinstance(act.joint_indices, slice) else list(range(robot.num_joints))
    print(f'actuator {name}: {type(act).__name__}, {len(act.joint_names)} joints, armature in PhysX '
          f'{sorted({round(float(arm[i]), 5) for i in ids})}, kp {sorted({float(x) for x in act.stiffness[0]})}, '
          f'torque limit (actuator) {sorted({round(float(x), 3) for x in act.effort_limit[0]})}, '
          f'force limit in PhysX {sorted({float(maxf[i]) for i in ids})}, joint friction {sorted({round(float(fr[i]), 4) for i in ids})}, '
          f'PhysX drive stiffness {sorted({round(float(kps[i]), 4) for i in ids})} damping {sorted({round(float(kds[i]), 4) for i in ids})}')

actions = torch.zeros(uw.num_envs, uw.action_manager.total_action_dim, device=uw.device)
steps = int(args.seconds * rc.POLICY_HZ)
dones = 0
for k in range(steps):
    _, _, term, trunc, _ = env.step(actions)
    dones += int((term | trunc).sum())
stance = rc.STANCES[TASK_STANCE[args.task]]
names = robot.joint_names
q = robot.data.joint_pos[0]
tau = robot.data.applied_torque[0]
dq = robot.data.joint_vel
print(f'after {args.seconds} s of zero actions: {dones} resets; base z {robot.data.root_pos_w[:, 2].mean():.3f} m '
      f'(envs {robot.data.root_pos_w[:, 2].min():.3f}..{robot.data.root_pos_w[:, 2].max():.3f}); '
      f'max |joint speed| {dq.abs().max():.3f} rad/s')
print(f'{"joint":20s} {"target":>7} {"q":>7} {"err":>7} {"torque":>8}')
for i, n in enumerate(names):
    if n in rc.WHEELS:
        continue
    t = stance.get(n, 0.0)
    print(f'{n:20s} {t:7.3f} {float(q[i]):7.3f} {float(q[i]) - t:+7.3f} {float(tau[i]):8.3f}')
env.close()
app.close()
