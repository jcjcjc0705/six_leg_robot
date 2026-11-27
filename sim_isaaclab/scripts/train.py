"""Isaac Lab's rsl_rl train script with this repository's tasks registered.

    conda activate isaaclab
    python sim_isaaclab/scripts/train.py --task SixLeg-Velocity-Flat-v0 --headless [its other options]

Runs ISAACLAB_PATH/scripts/reinforcement_learning/rsl_rl/train.py (the conda env sets
ISAACLAB_PATH) from sim_isaaclab/, so the runs land in sim_isaaclab/logs/rsl_rl/<experiment>/.
"""
import os
import runpy
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
import six_leg_lab  # noqa: E402,F401  (registers the tasks)

script = os.path.join(os.environ.get('ISAACLAB_PATH', os.path.expanduser('~/Desktop/IsaacLab')),
                      'scripts', 'reinforcement_learning', 'rsl_rl', 'train.py')
os.chdir(os.path.join(HERE, '..'))
sys.path.insert(0, os.path.dirname(script))
sys.argv[0] = script
runpy.run_path(script, run_name='__main__')
