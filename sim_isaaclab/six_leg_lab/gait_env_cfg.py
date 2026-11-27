"""Gait imitation on flat ground: the policy follows one of test_six_leg's rule-based gaits
(gait.py), with one motor model set (robot_config.MOTOR_SETS), or 'mixed': each environment one of them
(robot.robot_cfg), so the policy has to work with all three.

- observation: base_ang_vel, projected_gravity, the next reference (gait.GaitReference.command:
  joints, wheels, base velocity and height, swing and load of each limb), joint_pos_rel (24
  joints), with `pose` where the track is (gait.track_error), joint_vel_rel (24 joints and the 4
  wheels), last_action;
- action: corrections to the track, q* = q_ref + 0.2 * a for the 24 joints (MIT, dq* = 0,
  tau_ff = 0, kp and kd fixed per joint), wheel speeds = wheel_ref + 5 * a;
- rewards: following the track (joints, base position, height, velocity, heading), level body,
  small torques and smooth actions; terminations: the track's end (time out), base contact, a
  tilt over 35 deg, the base 0.4 m off the track or 0.15 m off its height.
Physics, robot, delay and randomization as the velocity task (env_cfg.py). Training starts 75 % of
the episodes at a random time on the track (gait.GaitReferenceCfg.random_start).
"""
from __future__ import annotations

import isaaclab.envs.mdp as mdp
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass
from isaaclab.utils.noise import AdditiveUniformNoiseCfg as Unoise

from . import gait
from . import robot_config as rc
from .actuators import apply_mixed_armature
from .env_cfg import JOINTS, VEL_JOINTS, SceneCfg
from .robot import robot_cfg

ACTION_SCALE = 0.2      # rad
WHEEL_SCALE = 5.0       # rad/s
# Rolling needs to see the speed changes coming: the wheel drives answer 0.08 s plus the control
# loop's 4 steps late, and the base lags the track by more than the off-track limit unless the
# wheels are commanded ahead (open loop: 0.47 m behind; 0.1 s ahead and 1 rad/s faster: 0.14 m).
LOOKAHEAD = {'roll_quadruped': (5, 10)}
# The wheels' correction range: rolling needs about 1-2 rad/s (the lead above, the wheels' slip);
# with 5 rad/s the exploration alone throws the rolling robot off the track and training diverges.
WHEEL_SCALES = {'roll_quadruped': 2.0}


@configclass
class CommandsCfg:
    gait = gait.GaitReferenceCfg(gait='walk_hexapod', random_start=0.75)


@configclass
class ActionsCfg:
    joints = gait.GaitJointActionCfg(asset_name='robot', joint_names=rc.JOINTS, preserve_order=True,
                                     scale=ACTION_SCALE)
    wheels = gait.GaitWheelActionCfg(asset_name='robot', joint_names=rc.WHEELS, preserve_order=True,
                                     scale=WHEEL_SCALE)


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        base_ang_vel = ObsTerm(func=mdp.base_ang_vel, scale=0.25, noise=Unoise(n_min=-0.2, n_max=0.2))
        projected_gravity = ObsTerm(func=mdp.projected_gravity, noise=Unoise(n_min=-0.05, n_max=0.05))
        reference = ObsTerm(func=gait.gait_reference)
        track_error: ObsTerm | None = None      # SixLegGaitEnvCfg.pose
        joint_pos_rel = ObsTerm(func=mdp.joint_pos_rel, params={'asset_cfg': JOINTS},
                                noise=Unoise(n_min=-0.01, n_max=0.01))
        joint_vel_rel = ObsTerm(func=mdp.joint_vel_rel, params={'asset_cfg': VEL_JOINTS}, scale=0.05,
                                noise=Unoise(n_min=-1.5, n_max=1.5))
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
        params={'asset_cfg': SceneEntityCfg('robot', body_names='.*'), 'static_friction_range': (0.3, 1.0),
                'dynamic_friction_range': (0.3, 0.9), 'restitution_range': (0.0, 0.0), 'num_buckets': 64},
    )
    add_base_mass = EventTerm(
        func=mdp.randomize_rigid_body_mass,
        mode='startup',
        params={'asset_cfg': SceneEntityCfg('robot', body_names='base_link'),
                'mass_distribution_params': (-2.0, 3.0), 'operation': 'add'},
    )
    mixed_armature: EventTerm | None = None      # motor set 'mixed': each environment's armatures


@configclass
class RewardsCfg:
    track_joints = RewTerm(func=gait.track_joints, weight=1.0)
    track_position = RewTerm(func=gait.track_position, weight=1.0, params={'std': 0.15})
    track_height = RewTerm(func=gait.track_height, weight=0.5, params={'std': 0.05})
    track_velocity = RewTerm(func=gait.track_velocity, weight=0.5, params={'std': 0.15})
    track_heading = RewTerm(func=gait.track_heading, weight=0.3, params={'std': 0.2})
    flat_orientation_l2 = RewTerm(func=mdp.flat_orientation_l2, weight=-2.0)
    joint_torques_l2 = RewTerm(func=mdp.joint_torques_l2, weight=-1.0e-5, params={'asset_cfg': JOINTS})
    joint_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-2.5e-7, params={'asset_cfg': JOINTS})
    action_rate_l2 = RewTerm(func=mdp.action_rate_l2, weight=-0.005)
    terminated = RewTerm(func=mdp.is_terminated, weight=-20.0)


@configclass
class TerminationsCfg:
    track_end = DoneTerm(func=gait.track_ended, time_out=True)
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    base_contact = DoneTerm(func=mdp.illegal_contact,
                            params={'sensor_cfg': SceneEntityCfg('contact_forces', body_names='base_link'),
                                    'threshold': 1.0})
    bad_orientation = DoneTerm(func=mdp.bad_orientation, params={'limit_angle': 0.61})
    off_track = DoneTerm(func=gait.off_track, params={'distance': 0.4, 'height': 0.15})


@configclass
class SixLegGaitEnvCfg(ManagerBasedRLEnvCfg):
    scene: SceneCfg = SceneCfg(num_envs=4096, env_spacing=2.5)
    observations: ObservationsCfg = ObservationsCfg()
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    events: EventCfg = EventCfg()

    gait: str = 'walk_hexapod'
    motor_set: str = 'ideal'
    # The policy also sees where the track is (gait.track_error: position in the base's heading
    # frame and heading). Without it the policy can't tell it has drifted off the track: a trot
    # policy runs 20 % fast and turns 28 deg while trotting (ARCHITECTURE 12, 2026-11-25). On the
    # robot this needs a pose from the state estimate.
    pose: bool = False

    def __post_init__(self):
        self.decimation = rc.DECIMATION
        self.sim.dt = rc.DT
        self.sim.render_interval = self.decimation
        self.sim.physics_material = self.scene.terrain.physics_material
        self.sim.physx.gpu_max_rigid_patch_count = 10 * 2**15
        self.sim.physx.solver_type = 1                       # TGS
        self.sim.physx.enable_ccd = True
        self.sim.physx.enable_stabilization = True
        self.scene.robot = robot_cfg('six', motor_set=self.motor_set).replace(prim_path='{ENV_REGEX_NS}/Robot')
        self.scene.contact_forces.update_period = self.sim.dt
        self.commands.gait.gait = self.gait
        self.commands.gait.lookahead = LOOKAHEAD.get(self.gait, ())
        self.actions.wheels.scale = WHEEL_SCALES.get(self.gait, WHEEL_SCALE)
        if self.pose:
            self.observations.policy.track_error = ObsTerm(func=gait.track_error,
                                                           noise=Unoise(n_min=-0.02, n_max=0.02))
        if self.motor_set == 'mixed':
            self.events.mixed_armature = EventTerm(func=apply_mixed_armature, mode='startup',
                                                   params={'asset_cfg': SceneEntityCfg('robot')})
        self.episode_length_s = gait.load_track(self.gait)['meta']['duration'] + 1.0


def play(cfg: SixLegGaitEnvCfg) -> SixLegGaitEnvCfg:
    """Evaluation: from the track's start, no observation noise, no randomization, no early ends
    other than a fall."""
    cfg.scene.num_envs = 32
    cfg.scene.env_spacing = 3.0
    cfg.observations.policy.enable_corruption = False
    cfg.events.physics_material = None
    cfg.events.add_base_mass = None
    cfg.commands.gait.random_start = 0.0
    cfg.terminations.off_track = None
    return cfg
