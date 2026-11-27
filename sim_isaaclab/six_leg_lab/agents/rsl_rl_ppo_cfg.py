"""PPO (rsl_rl) for the flat velocity-tracking tasks."""
from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg


@configclass
class SixLegFlatPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 1500
    save_interval = 100
    experiment_name = 'six_leg_flat'
    policy = RslRlPpoActorCriticCfg(
        init_noise_std=1.0,
        actor_obs_normalization=False,
        critic_obs_normalization=False,
        actor_hidden_dims=[512, 256, 128],
        critic_hidden_dims=[512, 256, 128],
        activation='elu',
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.005,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=1.0e-3,
        schedule='adaptive',
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )


@configclass
class SixLegFlatArmsUpPPORunnerCfg(SixLegFlatPPORunnerCfg):
    experiment_name = 'six_leg_flat_arms_up'


# Rolling and trotting: less entropy bonus. With 0.005 the exploration noise grows (rolling 0.6 ->
# 1.0, trotting 0.5 -> 0.9, every motor set) and the robot never stays on the track: the policy
# that comes out is wherever training stopped (ARCHITECTURE 12, 2026-11-25).
GAIT_ENTROPY = {'roll_quadruped': 0.001, 'trot_quadruped': 0.001}


@configclass
class SixLegGaitPPORunnerCfg(SixLegFlatPPORunnerCfg):
    """Gait imitation (gait_env_cfg.py): the actions are corrections to the track, so the
    exploration starts smaller. experiment_name is set per task (six_leg_gait_<gait>_<motor set>)."""

    experiment_name = 'six_leg_gait'
    policy = RslRlPpoActorCriticCfg(
        init_noise_std=0.5,
        actor_obs_normalization=False,
        critic_obs_normalization=False,
        actor_hidden_dims=[512, 256, 128],
        critic_hidden_dims=[512, 256, 128],
        activation='elu',
    )
