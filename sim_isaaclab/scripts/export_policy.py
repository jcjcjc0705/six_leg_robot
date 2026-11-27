"""Export a trained policy as the ONNX that six_leg_control's policy_runner runs (no simulator).

    conda activate isaaclab
    python sim_isaaclab/scripts/export_policy.py --task SixLeg-Velocity-Flat-v0 [--run DIR] [--checkpoint model_N.pt]
    python sim_isaaclab/scripts/export_policy.py --task SixLeg-Gait-Trot-Ideal-Pose-v0 [--run DIR] ...

Rebuilds the actor from the rsl_rl checkpoint (the newest run of the task's experiment and its
newest model_N.pt unless given), exports it with one input (the observation, [1, N]) and one
output (the action, [1, M]), and writes the description policy_runner reads into the metadata
"six_leg.policy" (six_leg_lab/policy_spec.py: the same terms, scales, stance and gains the
environment uses). Writes experiments/<experiment>_<run>_<iteration>.onnx.

A gait policy (SixLeg-Gait-*): the description comes from the run's own params/env.yaml (its
observation terms in their order, scales, stance; policy_spec.gait_policy_spec), and the track it
follows goes into the metadata too, under "six_leg.track" (a base64 .npz of the arrays the
deployed side needs: joints, wheels, base position and velocity, swing, load).
"""
import base64
import io
import argparse
import glob
import json
import os
import re
import sys

import onnx
import torch
import torch.nn as nn
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from six_leg_lab import robot_config as rc  # noqa: E402
import numpy as np  # noqa: E402
import six_leg_lab  # noqa: E402
from six_leg_lab.policy_spec import META_KEY, TASK_STANCE, TRACK_KEY, gait_policy_spec, policy_spec  # noqa: E402

EXPERIMENT = {'SixLeg-Velocity-Flat-v0': 'six_leg_flat', 'SixLeg-Velocity-Flat-ArmsUp-v0': 'six_leg_flat_arms_up'}
GAITS = {six_leg_lab.gait_task(g, m, pose=p): six_leg_lab.gait_experiment(g, m, p)
         for g in six_leg_lab.GAIT_TASKS for m in six_leg_lab.TRAINING_SETS for p in (False, True)}
ACTIVATIONS = {'elu': nn.ELU, 'relu': nn.ReLU, 'tanh': nn.Tanh, 'selu': nn.SELU, 'lrelu': nn.LeakyReLU}


class _AnyLoader(yaml.SafeLoader):
    """params/env.yaml as plain data (its python tags as mappings, sequences and strings)."""


def _plain(loader, suffix, node):
    if isinstance(node, yaml.MappingNode):
        return loader.construct_mapping(node, deep=True)
    if isinstance(node, yaml.SequenceNode):
        return loader.construct_sequence(node, deep=True)
    return loader.construct_scalar(node)


_AnyLoader.add_multi_constructor('', _plain)


def load_env_yaml(run):
    with open(os.path.join(run, 'params', 'env.yaml')) as f:
        return yaml.load(f, Loader=_AnyLoader)


def gait_obs_size(spec):
    """The observation's size by the description (policy.py's terms)."""
    n_act = len(spec['action']['joints']) + len(spec['action']['wheels'])
    limbs, wheels = len(spec['track']['limbs']), len(spec['action']['wheels'])
    size = {'base_ang_vel': 3, 'projected_gravity': 3, 'track_error': 3, 'last_action': n_act}
    total = 0
    for t in spec['observation']:
        if t['term'] == 'gait_reference':
            total += len(spec['action']['joints']) + wheels + 2 + 1 + 2 * limbs + len(t['lookahead']) * (wheels + 2)
        elif 'joints' in t:
            total += len(t['joints'])
        else:
            total += size[t['term']]
    return total


class Actor(nn.Module):
    def __init__(self, state, activation):
        super().__init__()
        idx = sorted({int(m.group(1)) for k in state for m in [re.match(r'actor\.(\d+)\.weight', k)] if m})
        layers = []
        for n, i in enumerate(idx):
            w = state[f'actor.{i}.weight']
            lin = nn.Linear(w.shape[1], w.shape[0])
            lin.weight.data.copy_(w)
            lin.bias.data.copy_(state[f'actor.{i}.bias'])
            layers.append(lin)
            if n < len(idx) - 1:
                layers.append(ACTIVATIONS[activation]())
        self.net = nn.Sequential(*layers)
        # rsl_rl's empirical normalization of the actor's input, when it was on
        n = layers[0].in_features
        mean, var = state.get('actor_obs_normalizer._mean'), state.get('actor_obs_normalizer._var')
        self.register_buffer('mean', mean.reshape(-1) if mean is not None else torch.zeros(n))
        self.register_buffer('std', torch.sqrt(var.reshape(-1) + 1e-2) if var is not None else torch.ones(n))

    def forward(self, obs):
        return self.net((obs - self.mean) / self.std)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--task', default='SixLeg-Velocity-Flat-v0', choices=sorted(EXPERIMENT) + sorted(GAITS))
    ap.add_argument('--run', help='the run directory (default: the newest of the task\'s experiment)')
    ap.add_argument('--checkpoint', help='model_N.pt in the run (default: the newest)')
    ap.add_argument('--out', help='the ONNX to write (default: experiments/<experiment>_<run>_<iteration>.onnx)')
    args = ap.parse_args()

    experiment = EXPERIMENT.get(args.task) or GAITS[args.task]
    run = args.run or sorted(glob.glob(os.path.join(HERE, '..', 'logs', 'rsl_rl', experiment, '*/')))[-1]
    run = os.path.abspath(run)
    ckpt = os.path.join(run, args.checkpoint) if args.checkpoint else max(
        glob.glob(os.path.join(run, 'model_*.pt')), key=lambda p: int(re.search(r'model_(\d+)', p).group(1)))
    with open(os.path.join(run, 'params', 'agent.yaml')) as f:
        agent = yaml.unsafe_load(f)
    state = torch.load(ckpt, map_location='cpu', weights_only=False)['model_state_dict']
    actor = Actor(state, agent['policy']['activation']).eval()

    name = f'{experiment}/{os.path.basename(run.rstrip("/"))}/{os.path.basename(ckpt)}'
    track = None
    if args.task in GAITS:
        spec, track = gait_policy_spec(load_env_yaml(run), task=args.task, run=name)
        n_obs = gait_obs_size(spec)
    else:
        spec = policy_spec(TASK_STANCE[args.task], task=args.task, run=name)
        n_obs = 9 + len(spec['observation'][3]['joints']) + len(spec['observation'][4]['joints']) + len(rc.JOINTS + rc.WHEELS)
    n_act = len(rc.JOINTS) + len(rc.WHEELS)
    if actor.net[0].in_features != n_obs or actor.net[-1].out_features != n_act:
        raise SystemExit(f'the checkpoint maps {actor.net[0].in_features} -> {actor.net[-1].out_features}, '
                         f'the description {n_obs} -> {n_act}: not the same task?')

    iteration = re.search(r'model_(\d+)', ckpt).group(1)
    out = args.out or os.path.join(rc.REPO, 'experiments', f'{experiment}_{os.path.basename(run.rstrip("/"))}_{iteration}.onnx')
    torch.onnx.export(actor, torch.zeros(1, n_obs), out, input_names=['obs'], output_names=['actions'],
                      opset_version=17, dynamo=False)
    model = onnx.load(out)
    entry = model.metadata_props.add()
    entry.key, entry.value = META_KEY, json.dumps(spec)
    if track is not None:
        blob = io.BytesIO()
        np.savez_compressed(blob, **track)
        entry = model.metadata_props.add()
        entry.key, entry.value = TRACK_KEY, base64.b64encode(blob.getvalue()).decode('ascii')
    onnx.checker.check_model(model)
    onnx.save(model, out)
    what = f'track {spec["track"]["gait"]}' if track is not None else f'stance {spec["training"]["stance"]}'
    print(f'{ckpt} -> {out}: {n_obs} observations -> {n_act} actions, {what}')


if __name__ == '__main__':
    main()
