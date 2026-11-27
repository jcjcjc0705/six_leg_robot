"""Velocity tracking on flat ground (ARCHITECTURE 8): the first environment.

Observation and action are exactly the deployed policy's (six_leg_control's policy_runner reads
them from the ONNX metadata that export_policy.py writes from POLICY below):
- observation: base_ang_vel, projected_gravity, velocity_commands, joint_pos_rel (24 joints),
  joint_vel_rel (24 joints and the 4 wheels), last_action;
- action: the 24 joints' MIT targets q* = stance + scale * a (dq* = 0, tau_ff = 0, kp and kd fixed
  per joint), then the 4 wheels' speeds = wheel_scale * a.
Physics at 200 Hz (the motor packages' step), the policy at 50 Hz; the commands act after the
robot's control-loop delay (actuators.yaml policy_delay_steps). The robot and the physics are Isaac
Sim's scene_gate.usda's (robot_config: TGS, CCD and stabilization, solver iterations 32 / 1, friction
0.5 averaged); training draws the robot's friction around that.
"""
from __future__ import annotations

import math

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.noise import AdditiveUniformNoiseCfg as Unoise

from . import robot_config as rc
from .policy_spec import POLICY          # export_policy.py writes the same into the ONNX metadata
from .robot import robot_cfg

ROBOT = SceneEntityCfg('robot')
JOINTS = SceneEntityCfg('robot', joint_names=rc.JOINTS, preserve_order=True)
VEL_JOINTS = SceneEntityCfg('robot', joint_names=POLICY['vel_joints'], preserve_order=True)


@configclass
class SceneCfg(InteractiveSceneCfg):
    terrain = TerrainImporterCfg(
        prim_path='/World/ground',
        terrain_type='plane',
        collision_group=-1,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode='average', restitution_combine_mode='average',
            static_friction=rc.FRICTION[0], dynamic_friction=rc.FRICTION[1], restitution=0.0),
    )
    robot: ArticulationCfg = robot_cfg().replace(prim_path='{ENV_REGEX_NS}/Robot')
    contact_forces = ContactSensorCfg(prim_path='{ENV_REGEX_NS}/Robot/.*', history_length=3, track_air_time=False)
    light = AssetBaseCfg(
        prim_path='/World/light',
        spawn=sim_utils.DistantLightCfg(color=(0.75, 0.75, 0.75), intensity=3000.0),
    )


@configclass
class CommandsCfg:
    base_velocity = mdp.UniformVelocityCommandCfg(
        asset_name='robot',
        resampling_time_range=(10.0, 10.0),
        rel_standing_envs=0.05,
        rel_heading_envs=0.0,
        heading_command=False,
        debug_vis=True,
        ranges=mdp.UniformVelocityCommandCfg.Ranges(lin_vel_x=(-1.0, 1.0), lin_vel_y=(-0.2, 0.2), ang_vel_z=(-1.0, 1.0)),
    )


@configclass
class ActionsCfg:
    joints = mdp.JointPositionActionCfg(asset_name='robot', joint_names=rc.JOINTS, preserve_order=True,
                                        scale=POLICY['action_scale'], use_default_offset=True)
    wheels = mdp.JointVelocityActionCfg(asset_name='robot', joint_names=rc.WHEELS, preserve_order=True,
                                        scale=POLICY['wheel_scale'], use_default_offset=False)


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        base_ang_vel = ObsTerm(func=mdp.base_ang_vel, scale=POLICY['obs_scale']['base_ang_vel'],
                               noise=Unoise(n_min=-0.2, n_max=0.2))
        projected_gravity = ObsTerm(func=mdp.projected_gravity, noise=Unoise(n_min=-0.05, n_max=0.05))
        velocity_commands = ObsTerm(func=mdp.generated_commands, params={'command_name': 'base_velocity'})
        joint_pos_rel = ObsTerm(func=mdp.joint_pos_rel, params={'asset_cfg': JOINTS},
                                noise=Unoise(n_min=-0.01, n_max=0.01))
        joint_vel_rel = ObsTerm(func=mdp.joint_vel_rel, params={'asset_cfg': VEL_JOINTS},
                                scale=POLICY['obs_scale']['joint_vel_rel'], noise=Unoise(n_min=-1.5, n_max=1.5))
        last_action = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = True
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class EventCfg:
    physics_material = EventTerm(
        func=mdp.randomize_rigid_body_material,
        mode='startup',
        # averaged with the ground's 0.5: 0.4-0.75 static, as Isaac Sim's 0.5 in the middle
        params={'asset_cfg': SceneEntityCfg('robot', body_names='.*'), 'static_friction_range': (0.3, 1.0),
                'dynamic_friction_range': (0.3, 0.9), 'restitution_range': (0.0, 0.0), 'num_buckets': 64},
    )
    add_base_mass = EventTerm(
        func=mdp.randomize_rigid_body_mass,
        mode='startup',
        params={'asset_cfg': SceneEntityCfg('robot', body_names='base_link'),
                'mass_distribution_params': (-3.0, 5.0), 'operation': 'add'},
    )
    reset_base = EventTerm(
        func=mdp.reset_root_state_uniform,
        mode='reset',
        params={'pose_range': {'x': (-0.5, 0.5), 'y': (-0.5, 0.5), 'yaw': (-math.pi, math.pi)},
                'velocity_range': {}},
    )
    reset_robot_joints = EventTerm(
        func=mdp.reset_joints_by_scale,
        mode='reset',
        params={'position_range': (1.0, 1.0), 'velocity_range': (0.0, 0.0)},
    )


@configclass
class RewardsCfg:
    track_lin_vel_xy_exp = RewTerm(func=mdp.track_lin_vel_xy_exp, weight=1.0,
                                   params={'command_name': 'base_velocity', 'std': 0.5})
    track_ang_vel_z_exp = RewTerm(func=mdp.track_ang_vel_z_exp, weight=0.5,
                                  params={'command_name': 'base_velocity', 'std': 0.5})
    lin_vel_z_l2 = RewTerm(func=mdp.lin_vel_z_l2, weight=-2.0)
    ang_vel_xy_l2 = RewTerm(func=mdp.ang_vel_xy_l2, weight=-0.05)
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2, weight=-1.0)
    joint_torques_l2 = RewTerm(func=mdp.joint_torques_l2, weight=-1.0e-5, params={'asset_cfg': JOINTS})
    joint_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-2.5e-7, params={'asset_cfg': JOINTS})
    action_rate_l2 = RewTerm(func=mdp.action_rate_l2, weight=-0.01)
    terminated = RewTerm(func=mdp.is_terminated, weight=-10.0)


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    base_contact = DoneTerm(func=mdp.illegal_contact,
                            params={'sensor_cfg': SceneEntityCfg('contact_forces', body_names='base_link'),
                                    'threshold': 1.0})
    bad_orientation = DoneTerm(func=mdp.bad_orientation, params={'limit_angle': 1.0})


@configclass
class SixLegFlatEnvCfg(ManagerBasedRLEnvCfg):
    """stance 'six' (all six limbs on the ground, sim_isaac/stand.py's)."""

    scene: SceneCfg = SceneCfg(num_envs=4096, env_spacing=2.5)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()

    stance: str = 'six'

    def __post_init__(self):
        self.decimation = rc.DECIMATION
        self.episode_length_s = 20.0
        self.sim.dt = rc.DT
        self.sim.render_interval = self.decimation
        self.sim.physics_material = self.scene.terrain.physics_material
        self.sim.physx.gpu_max_rigid_patch_count = 10 * 2**15
        self.sim.physx.solver_type = 1                       # TGS
        self.sim.physx.enable_ccd = True
        self.sim.physx.enable_stabilization = True
        self.scene.robot = robot_cfg(self.stance).replace(prim_path='{ENV_REGEX_NS}/Robot')
        self.scene.contact_forces.update_period = self.sim.dt


@configclass
class SixLegFlatArmsUpEnvCfg(SixLegFlatEnvCfg):
    """stance 'arms_up' (the arms raised, test04's quadruped gaits')."""

    stance: str = 'arms_up'


def _play(cfg):
    cfg.scene.num_envs = 32
    cfg.scene.env_spacing = 3.0
    cfg.observations.policy.enable_corruption = False
    cfg.events.add_base_mass = None
    return cfg


@configclass
class SixLegFlatEnvCfg_PLAY(SixLegFlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        _play(self)


@configclass
class SixLegFlatArmsUpEnvCfg_PLAY(SixLegFlatArmsUpEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        _play(self)
