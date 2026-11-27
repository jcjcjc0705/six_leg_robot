"""The six-legged robot in Isaac Lab (ARCHITECTURE 6.2, 8). Importing this registers the tasks;
nothing here imports Isaac, so it can be imported before the simulator starts. Without gymnasium
(outside the isaaclab environment) only the pure-Python modules are usable.

Tasks:
  SixLeg-Velocity-Flat[-ArmsUp][-Play]-v0     velocity tracking (env_cfg.py)
  SixLeg-Gait-<gait>-<motors>[-Play]-v0       gait imitation (gait_env_cfg.py): <gait> one of
      GAIT_TASKS' names (test_six_leg's gaits), <motors> the motor model set (Ideal, Slow, Lossy;
      robot_config.MOTOR_SETS) or Mixed (each environment one of them); the runs go to logs/rsl_rl/six_leg_gait_<gait>_<motor set>/
  SixLeg-Gait-<gait>-<held out>-Play-v0      a gait with a held-out motor set (Worst, Late, Weak,
      Extreme; robot_config.HELD_OUT_SETS), for running policies only
  SixLeg-Gait-<gait>-<motors>-Pose[-Play]-v0 the policy also sees where the track is
      (gait_env_cfg.SixLegGaitEnvCfg.pose); runs in six_leg_gait_<gait>_<motor set>_pose/
"""
try:
    import gymnasium as gym
except ImportError:
    gym = None

_AGENTS = f'{__name__}.agents.rsl_rl_ppo_cfg'
_ENV = f'{__name__}.env_cfg'

for task, env_cfg, agent in (
    ('SixLeg-Velocity-Flat-v0', 'SixLegFlatEnvCfg', 'SixLegFlatPPORunnerCfg'),
    ('SixLeg-Velocity-Flat-Play-v0', 'SixLegFlatEnvCfg_PLAY', 'SixLegFlatPPORunnerCfg'),
    ('SixLeg-Velocity-Flat-ArmsUp-v0', 'SixLegFlatArmsUpEnvCfg', 'SixLegFlatArmsUpPPORunnerCfg'),
    ('SixLeg-Velocity-Flat-ArmsUp-Play-v0', 'SixLegFlatArmsUpEnvCfg_PLAY', 'SixLegFlatArmsUpPPORunnerCfg'),
):
    if gym is not None:
        gym.register(
            id=task,
            entry_point='isaaclab.envs:ManagerBasedRLEnv',
            disable_env_checker=True,
            kwargs={'env_cfg_entry_point': f'{_ENV}:{env_cfg}', 'rsl_rl_cfg_entry_point': f'{_AGENTS}:{agent}'},
        )


# Gait imitation: test_six_leg's gaits (gait.GAITS) x the motor model sets (robot_config.MOTOR_SETS).
GAIT_TASKS = {'walk_hexapod': 'Hexapod', 'walk_quadruped': 'Crawl', 'roll_quadruped': 'Roll',
              'trot_quadruped': 'Trot'}
MOTOR_SETS = ('ideal', 'slow', 'lossy')
TRAINING_SETS = MOTOR_SETS + ('mixed',)      # 'mixed': each environment one of the sets
HELD_OUT_SETS = ('worst', 'late', 'weak', 'extreme')     # never trained with


def gait_task(gait, motor_set, play=False, pose=False):
    return (f'SixLeg-Gait-{GAIT_TASKS[gait]}-{motor_set.capitalize()}{"-Pose" if pose else ""}'
            f'{"-Play" if play else ""}-v0')


def gait_experiment(gait, motor_set, pose=False):
    return f'six_leg_gait_{gait}_{motor_set}{"_pose" if pose else ""}'


def _gait_env(gait, motor_set, play, pose=False):
    def make():
        from .gait_env_cfg import SixLegGaitEnvCfg
        from .gait_env_cfg import play as for_play
        cfg = SixLegGaitEnvCfg(gait=gait, motor_set=motor_set, pose=pose)
        return for_play(cfg) if play else cfg
    return make


def _gait_agent(gait, motor_set, pose=False):
    def make():
        from .agents.rsl_rl_ppo_cfg import GAIT_ENTROPY, SixLegGaitPPORunnerCfg
        cfg = SixLegGaitPPORunnerCfg(experiment_name=gait_experiment(gait, motor_set, pose))
        cfg.algorithm.entropy_coef = GAIT_ENTROPY.get(gait, cfg.algorithm.entropy_coef)
        return cfg
    return make


if gym is not None:
    for _gait in GAIT_TASKS:
        for _pose in (False, True):
            for _set in TRAINING_SETS:
                for _play in (False, True):
                    gym.register(
                        id=gait_task(_gait, _set, _play, _pose),
                        entry_point='isaaclab.envs:ManagerBasedRLEnv',
                        disable_env_checker=True,
                        kwargs={'env_cfg_entry_point': _gait_env(_gait, _set, _play, _pose),
                                'rsl_rl_cfg_entry_point': _gait_agent(_gait, _set, _pose)},
                    )
            for _set in HELD_OUT_SETS:
                gym.register(
                    id=gait_task(_gait, _set, True, _pose),
                    entry_point='isaaclab.envs:ManagerBasedRLEnv',
                    disable_env_checker=True,
                    kwargs={'env_cfg_entry_point': _gait_env(_gait, _set, True, _pose)},
                )
