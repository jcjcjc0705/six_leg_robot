"""Run a trained policy through a fixed velocity-command schedule in Isaac Lab and report what the
body does in each phase: the same schedule and statistics as the Isaac Sim run (sim-to-sim), so
the two sets of numbers compare directly.

    conda activate isaaclab
    python -u sim_isaaclab/scripts/eval_commands.py --task SixLeg-Velocity-Flat-v0 [--run DIR] [--checkpoint model_N.pt]

No observation noise and no randomization: the robot's friction is the environment's nominal one
(Isaac Sim's), every robot starts at its env origin. Each phase is reported over its last 60 %.

--collapse-start starts as an Isaac Sim run does: first the joints with only damping (kp 0, kd 1,
as scene_gate.usda before the motor commands come; the robot sinks), then policy_runner's stand
phase (targets at the stance, kd at its value, kp ramping from 0 over --stand-time s), then the
policy.
"""
import argparse
import math
import os
import sys

from isaaclab.app import AppLauncher

PHASES = [('stand', 0.0, 0.0, 0.0, 5.0), ('forward 0.5', 0.5, 0.0, 0.0, 10.0),
          ('turn 0.5', 0.0, 0.0, 0.5, 6.0), ('back 0.3', -0.3, 0.0, 0.0, 6.0), ('stop', 0.0, 0.0, 0.0, 4.0)]

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--task', default='SixLeg-Velocity-Flat-v0')
parser.add_argument('--run')
parser.add_argument('--checkpoint')
parser.add_argument('--num_envs', type=int, default=4)
parser.add_argument('--collapse-start', action='store_true')
parser.add_argument('--collapse-time', type=float, default=3.0)
parser.add_argument('--stand-time', type=float, default=2.0)
parser.add_argument('--friction', type=float, help='the ground\'s and the robot\'s friction (static and dynamic) instead of the nominal')
parser.add_argument('--perturb', action='store_true',
                    help='each robot its own friction (the training range) and joints +-10 %% off the stance at the start')
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.headless = True
app = AppLauncher(args).app

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, HERE)
import glob  # noqa: E402
import re  # noqa: E402

import gymnasium as gym  # noqa: E402
import torch  # noqa: E402
import yaml  # noqa: E402

import six_leg_lab  # noqa: E402,F401
from export_policy import EXPERIMENT, Actor  # noqa: E402
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402
from six_leg_lab import robot_config as rc  # noqa: E402
from six_leg_lab.policy_spec import POLICY  # noqa: E402

experiment = EXPERIMENT[args.task]
run = os.path.abspath(args.run or sorted(glob.glob(os.path.join(HERE, '..', 'logs', 'rsl_rl', experiment, '*/')))[-1])
ckpt = os.path.join(run, args.checkpoint) if args.checkpoint else max(
    glob.glob(os.path.join(run, 'model_*.pt')), key=lambda p: int(re.search(r'model_(\d+)', p).group(1)))
with open(os.path.join(run, 'params', 'agent.yaml')) as f:
    agent = yaml.unsafe_load(f)

cfg = parse_env_cfg(args.task, num_envs=args.num_envs)
cfg.observations.policy.enable_corruption = False
if not args.perturb:
    cfg.events.physics_material = None
else:
    cfg.events.reset_robot_joints.params['position_range'] = (0.9, 1.1)
cfg.events.add_base_mass = None
if args.friction is not None:
    cfg.scene.terrain.physics_material.static_friction = args.friction
    cfg.scene.terrain.physics_material.dynamic_friction = args.friction
    cfg.sim.physics_material = cfg.scene.terrain.physics_material
cfg.events.reset_base.params['pose_range'] = {}
cfg.commands.base_velocity.resampling_time_range = (1.0e9, 1.0e9)
cfg.commands.base_velocity.rel_standing_envs = 0.0
cfg.commands.base_velocity.debug_vis = False
cfg.terminations.base_contact = None             # a fall is reported, not reset
cfg.terminations.bad_orientation = None
cfg.episode_length_s = sum(p[4] for p in PHASES) + 60.0
env = gym.make(args.task, cfg=cfg)
uw = env.unwrapped
robot = uw.scene['robot']
command = uw.command_manager.get_term('base_velocity')
state = torch.load(ckpt, map_location='cpu', weights_only=False)['model_state_dict']
actor = Actor(state, agent['policy']['activation']).to(uw.device).eval()

obs, _ = env.reset()
rows = []
wheel_stats = []
per_env = []
wheel_ids = [robot.joint_names.index(w) for w in rc.WHEELS]
step_dt = rc.DECIMATION * rc.DT
t = 0.0
if args.collapse_start:
    gains = {n: (a.stiffness.clone(), a.damping.clone()) for n, a in robot.actuators.items() if n != 'wheels'}
    zero = torch.zeros(uw.num_envs, uw.action_manager.total_action_dim, device=uw.device)
    command.vel_command_b[:] = 0.0
    for n, a in robot.actuators.items():
        if n in gains:
            a.stiffness[:] = 0.0
            a.damping[:] = 1.0
    for _ in range(int(round(args.collapse_time / step_dt))):
        env.step(zero)
    z_low = (robot.data.root_pos_w[:, 2] - uw.scene.env_origins[:, 2]).mean().item()
    jp = robot.data.joint_pos[0]
    print('collapsed (env 0): ' + ', '.join(f'{n} {float(jp[i]):+.2f}' for i, n in enumerate(robot.joint_names)
                                            if n.startswith(('base_leg_lf', 'leg_lf', 'base_arm_l', 'arm_l'))))
    steps = int(round(args.stand_time / step_dt))
    for i in range(steps):
        for n, a in robot.actuators.items():
            if n in gains:
                a.stiffness[:] = gains[n][0] * (i + 1) / steps
                a.damping[:] = gains[n][1]
        env.step(zero)
    uw.action_manager.reset()                                   # last_action from zero, as policy_runner
    print(f'collapse start: sank to {z_low:.3f} m, stood up to '
          f'{(robot.data.root_pos_w[:, 2] - uw.scene.env_origins[:, 2]).mean().item():.3f} m')
for name, vx, vy, wz, duration in PHASES:
    for _ in range(int(round(duration / step_dt))):
        command.vel_command_b[:] = torch.tensor([vx, vy, wz], device=uw.device)
        obs = uw.observation_manager.compute_group('policy')     # with this step's command
        with torch.no_grad():
            actions = actor(obs)
        obs, _, term, trunc, _ = env.step(actions)
        t += step_dt
        wa = robot.actuators['wheels']
        v_cmd = actions[:, -len(rc.WHEELS):] * POLICY['wheel_scale']
        v = robot.data.joint_vel[:, wheel_ids]
        wheel_stats.append((t, wa.computed_effort.abs().mean().item(),
                            (wa.computed_effort.abs() > wa.effort_limit).float().mean().item(),
                            (v_cmd - v).abs().mean().item(), v.abs().mean().item(), wa.target.abs().mean().item()))
        g = robot.data.projected_gravity_b
        tilt = torch.rad2deg(torch.acos(torch.clamp(-g[:, 2], -1.0, 1.0)))
        per_env.append((t, robot.data.root_lin_vel_b[:, 0].clone(), robot.data.root_ang_vel_b[:, 2].clone()))
        rows.append((t, robot.data.root_lin_vel_b[:, 0].mean().item(), robot.data.root_lin_vel_b[:, 1].mean().item(),
                     robot.data.root_ang_vel_b[:, 2].mean().item(),
                     (robot.data.root_pos_w[:, 2] - uw.scene.env_origins[:, 2]).mean().item(), tilt.max().item(),
                     int((term | trunc).sum())))

print(f'{ckpt}: {args.num_envs} robots, friction {args.friction if args.friction is not None else rc.FRICTION}, no noise or randomization')
print(f'{"phase":12s} {"cmd vx":>6} {"cmd wz":>6} | {"vx":>6} {"vy":>6} {"wz":>6} | {"z":>6} {"tilt max":>8}')
start = 0.0
for name, vx, vy, wz, duration in PHASES:
    sel = [r for r in rows if start + 0.4 * duration <= r[0] < start + duration]
    start += duration
    mean = [sum(r[i] for r in sel) / len(sel) for i in (1, 2, 3, 4)]
    print(f'{name:12s} {vx:6.2f} {wz:6.2f} | {mean[0]:6.3f} {mean[1]:6.3f} {mean[2]:6.3f} | {mean[3]:6.3f} '
          f'{max(r[5] for r in sel):8.1f}')
print(f'resets during the run: {sum(r[6] for r in rows)}')
if args.num_envs > 1:
    print('per robot (min .. max over the robots):')
    start = 0.0
    for name, vx, vy, wz, duration in PHASES:
        sel = [r for r in per_env if start + 0.4 * duration <= r[0] < start + duration]
        start += duration
        mvx = torch.stack([r[1] for r in sel]).mean(0)
        mwz = torch.stack([r[2] for r in sel]).mean(0)
        print(f'  {name:12s} vx {mvx.min():6.3f} .. {mvx.max():6.3f}   wz {mwz.min():6.3f} .. {mwz.max():6.3f}')
print('wheels (the torque the model asks, before the 2.5 N*m limit; sampled every policy step):')
for a in range(0, int(wheel_stats[-1][0]) + 1, 5):
    sel = [r for r in wheel_stats if a <= r[0] < a + 5]
    if sel:
        print(f'  {a:2d}-{a + 5:2d} s: |tau| mean {sum(r[1] for r in sel) / len(sel):.2f}, over the limit '
              f'{100 * sum(r[2] for r in sel) / len(sel):4.1f} %, |v_cmd - v| {sum(r[3] for r in sel) / len(sel):.2f}, '
              f'|v| {sum(r[4] for r in sel) / len(sel):.2f}, |target| {sum(r[5] for r in sel) / len(sel):.2f} rad/s')
env.close()
app.close()
