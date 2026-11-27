"""Run a trained gait policy through its whole track with one motor model set and report how well
it follows: the tolerance test runs every policy (trained with one set) on every set.

    conda activate isaaclab
    python -u sim_isaaclab/scripts/eval_gait.py --gait walk_hexapod --trained ideal --motors slow [--run DIR]
    python -u sim_isaaclab/scripts/eval_gait.py --gait walk_hexapod --open_loop --motors slow

--motors takes the training sets and the held-out ones (worst, late, weak, extreme:
actuator_model/hypotheses.py), which no policy is trained with.

--pose: a policy of the -Pose tasks, which also sees where the track is. The --est_* options give
it a state estimate's pose instead of the simulation's (gait.TrackErrorEstimate): --est_scale
(the estimate moves 1 + this times as far), --est_yaw_rate (heading drift, deg/s, each robot a
random sign), --est_pos_noise (m) and --est_yaw_noise (deg) (Gaussian), --est_delay (policy steps
late), --est_hold (new every this many policy steps).

--open_loop runs the track with zero actions (no policy: the reference through the motors' PD),
the baseline the policies are compared with.

The robots start at the track's start, with no observation noise, no randomization (friction
0.5, nominal mass) and no early end but a fall (base contact or a tilt over 35 deg); each robot's
first episode counts. Reported, and appended as one JSON line to logs/gait_eval.jsonl:
  completed   share of the robots that reach the track's end without a fall
  distance    how far the base got along x, as a share of the track's distance (completed robots)
  xy, z       the base's mean distance from the track's position and mean height error, m, over the
              main phases (walk / trot / roll ...), completed robots
  yaw         the base's mean |heading error| over the main phases, deg, completed robots
  joints      the 24 joints' mean |q - q_ref| over the main phases, rad, wrists excluded
  tilt        the largest tilt, deg (median over the robots)
  fall at     the median time of the falls, s
"""
import argparse
import glob
import json
import os
import re
import sys

from isaaclab.app import AppLauncher

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import six_leg_lab  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--gait', required=True, choices=sorted(six_leg_lab.GAIT_TASKS))
parser.add_argument('--open_loop', action='store_true', help='zero actions: the track alone, no policy')
parser.add_argument('--trained', choices=six_leg_lab.TRAINING_SETS, help='the motor set the policy was trained with')
parser.add_argument('--motors', required=True, choices=six_leg_lab.MOTOR_SETS + six_leg_lab.HELD_OUT_SETS,
                    help='the motor set to run it with (a held-out one: never trained with)')
parser.add_argument('--pose', action='store_true', help='a policy that sees where the track is (the -Pose tasks)')
for _name, _type, _help in (('scale', float, 'share'), ('yaw_rate', float, 'deg/s'), ('pos_noise', float, 'm'),
                            ('yaw_noise', float, 'deg'), ('delay', int, 'policy steps'), ('hold', int, 'policy steps')):
    parser.add_argument(f'--est_{_name}', type=_type, help=f'pose estimate error ({_help}; --pose)')
parser.add_argument('--run', help='the training run (default: the newest of the gait and trained set)')
parser.add_argument('--checkpoint')
parser.add_argument('--num_envs', type=int, default=32)
parser.add_argument('--out', default=os.path.join(HERE, '..', 'logs', 'gait_eval.jsonl'))
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.headless = True
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
import yaml  # noqa: E402

from export_policy import Actor  # noqa: E402
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402
from six_leg_lab import robot_config as rc  # noqa: E402
from isaaclab.managers import ObservationTermCfg as ObsTerm  # noqa: E402
from six_leg_lab import gait  # noqa: E402
from six_leg_lab.gait import base_yaw  # noqa: E402

EST = ('scale', 'yaw_rate', 'pos_noise', 'yaw_noise', 'delay', 'hold')
estimate = {k: getattr(args, f'est_{k}') for k in EST if getattr(args, f'est_{k}') is not None}
if estimate and not args.pose:
    parser.error('--est_* need --pose')

if args.open_loop:
    args.trained, run, ckpt = 'open_loop', '', ''
elif args.trained is None:
    parser.error('--trained or --open_loop')
else:
    experiment = six_leg_lab.gait_experiment(args.gait, args.trained, args.pose)
    run = os.path.abspath(args.run or sorted(glob.glob(os.path.join(HERE, '..', 'logs', 'rsl_rl', experiment, '*/')))[-1])
    ckpt = os.path.join(run, args.checkpoint) if args.checkpoint else max(
        glob.glob(os.path.join(run, 'model_*.pt')), key=lambda p: int(re.search(r'model_(\d+)', p).group(1)))
    with open(os.path.join(run, 'params', 'agent.yaml')) as f:
        agent = yaml.unsafe_load(f)

task = six_leg_lab.gait_task(args.gait, args.motors, play=True, pose=args.pose)
cfg = parse_env_cfg(task, num_envs=args.num_envs)
if estimate:
    cfg.observations.policy.track_error = ObsTerm(func=gait.TrackErrorEstimate, params=dict(estimate))
env = gym.make(task, cfg=cfg)
uw = env.unwrapped
ref = uw.command_manager.get_term('gait')
robot = ref.robot
if args.open_loop:
    actor = lambda o: torch.zeros(uw.num_envs, uw.action_manager.total_action_dim, device=uw.device)  # noqa: E731
else:
    state = torch.load(ckpt, map_location='cpu', weights_only=False)['model_state_dict']
    actor = Actor(state, agent['policy']['activation']).to(uw.device).eval()

meta = ref.meta
phases = meta['phases'] + [(meta['duration'], 'end')]
main = [(t0, phases[i + 1][0]) for i, (t0, name) in enumerate(phases[:-1]) if name in meta['main_phases']]
in_main = lambda t: any(a <= t < b for a, b in main)  # noqa: E731
no_wrist = torch.tensor(['_gripper_' not in j for j in rc.JOINTS], device=uw.device)

n = uw.num_envs
alive = torch.ones(n, dtype=torch.bool, device=uw.device)
fell_at = torch.full((n,), float('nan'), device=uw.device)
completed = torch.zeros(n, dtype=torch.bool, device=uw.device)
x_end = torch.zeros(n, device=uw.device)
sums = {k: torch.zeros(n, device=uw.device) for k in ('xy', 'z', 'yaw', 'joints', 'count')}
tilt = torch.zeros(n, device=uw.device)
obs, _ = env.reset()
x0 = (robot.data.root_pos_w[:, 0] - uw.scene.env_origins[:, 0]).clone()
for k in range(ref.length - 1):
    with torch.no_grad():
        actions = actor(obs['policy'])
    obs, _, term, trunc, _ = env.step(actions)
    t = (k + 1) / meta['rate']
    done = term | trunc
    ended = done & alive
    fell = ended & term
    fell_at[fell] = t
    completed |= ended & trunc & ~term
    if bool(ended.any()):
        # the state of the step that ended was replaced by the reset; the step before counts
        alive &= ~ended
    if in_main(t):
        e = ref.body_error()
        q = robot.data.joint_pos[:, ref.joint_ids]
        je = torch.abs(q - ref.q[ref.index()])[:, no_wrist].mean(-1)
        m = alive.float()
        sums['xy'] += m * torch.norm(e[:, :2], dim=-1)
        sums['z'] += m * e[:, 2]
        sums['yaw'] += m * torch.abs(base_yaw(robot))
        sums['joints'] += m * je
        sums['count'] += m
    g = robot.data.projected_gravity_b
    tilt = torch.where(alive, torch.maximum(tilt, torch.rad2deg(torch.acos(torch.clamp(-g[:, 2], -1, 1)))), tilt)
    x_end = torch.where(alive, robot.data.root_pos_w[:, 0] - uw.scene.env_origins[:, 0] - x0, x_end)
    if not bool(alive.any()):
        break
completed |= alive
ok = completed
c = sums['count'].clamp(min=1)
result = {
    'gait': args.gait, 'trained': args.trained, 'pose': args.pose, 'motors': args.motors,
    **({'estimate': estimate} if estimate else {}),
    'run': os.path.basename(run.rstrip('/')), 'seed': agent.get('seed') if run else None,
    'checkpoint': os.path.basename(ckpt), 'robots': n,
    'completed': float(ok.float().mean()),
    'distance': float((x_end[ok] / meta['target_distance']).mean()) if ok.any() else float('nan'),
    'xy': float((sums['xy'] / c)[ok].mean()) if ok.any() else float('nan'),
    'z': float((sums['z'] / c)[ok].mean()) if ok.any() else float('nan'),
    'yaw': float(torch.rad2deg(sums['yaw'] / c)[ok].mean()) if ok.any() else float('nan'),
    'joints': float((sums['joints'] / c)[ok].mean()) if ok.any() else float('nan'),
    'tilt': float(tilt.median()),
    'fall_at': float(np.nanmedian(fell_at.cpu().numpy())) if (~ok).any() else None,
}
est = (' (estimate ' + ', '.join(f'{k} {v:g}' for k, v in estimate.items()) + ')') if estimate else ''
print(f'{args.gait}, trained {args.trained}{" (pose)" if args.pose else ""}, run with {args.motors}{est}: completed {result["completed"] * 100:.0f} %, '
      f'distance {result["distance"] * 100:.0f} %, xy {result["xy"] * 100:.1f} cm, z {result["z"] * 100:+.1f} cm, '
      f'yaw {result["yaw"]:.1f} deg, '
      f'joints {result["joints"]:.3f} rad, tilt {result["tilt"]:.1f} deg'
      + (f', falls at {result["fall_at"]:.1f} s' if result['fall_at'] is not None else ''), flush=True)
os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
with open(args.out, 'a') as f:
    f.write(json.dumps(result) + '\n')
env.close()
app.close()
