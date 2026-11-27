"""Write the rule-based gaits of test_six_leg (six_leg_test/gaits.py) as reference tracks for the
gait-imitation tasks (six_leg_lab/gait.py): sim_isaaclab/gaits/<gait>.npz, sampled at the policy
rate. Pure Python and numpy; test_six_leg's modules import rclpy at the top, so they get stand-ins.

    python3 sim_isaaclab/scripts/export_gaits.py [gait ...]

Each track, at t = k / 50 s from the start of the plan (the robot standing in test04's stance):
  q          the 24 joints' targets (six_leg_lab robot_config.JOINTS order), plan.joints(t)
  dq         their rates (central difference)
  wheel      the 4 wheels' speeds (robot_config.WHEELS order), as gait_test.command_wheels makes
             them without its feedback: rolling, speed / radius with the wheel's sign; a wheel on
             the ground (or landing) turns back as much as its shank swings, so it doesn't roll;
             in the air 0
  body       the base's planned position (x, y in the start frame, z above the ground; rolling adds
             the rolled distance to x, which the plan keeps out of its body path); yaw 0
  body_vel   its planned velocity (x, y)
  load       each limb's share of the weight (0 in the air), the six limbs (lf, lr, rf, rr, arm_l, arm_r)
  swing      each limb's swing progress 0-1, -1 on the ground
  tau_ff     gait_test's feed-forward torques (gravity and the support forces), for reference
and the plan's duration, the distance it walks, its phases and the parameters it was made with.

The closed-loop parts of gait_test (foot corrections from the body's measured pose, wrists and
wheels yielding when pushed) are not in the track: the policy is there to do that.
"""
import json
import math
import os
import sys
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
TEST_SIX_LEG = os.path.normpath(os.path.join(REPO, '..', 'test_six_leg', 'six_leg_test'))
OUT_DIR = os.path.join(REPO, 'sim_isaaclab', 'gaits')
sys.path.insert(0, os.path.join(REPO, 'sim_isaaclab'))
from six_leg_lab import robot_config as rc  # noqa: E402

RATE = rc.POLICY_HZ
DIFF = 0.01                      # s, the rates' central difference (gait_test's DT)
LIMBS = ['leg_lf', 'leg_lr', 'leg_rf', 'leg_rr', 'arm_l', 'arm_r']

# The gaits and the parameters the tracks use (gaits.py's defaults unless listed). The crawl is
# shortened to two cycles (0.4 m, still about 50 s): its 1 m default is 75 s long.
GAITS = {
    'walk_hexapod': {},
    'walk_quadruped': {'distance': 0.4},
    'roll_quadruped': {},
    'trot_quadruped': {},
}


def _stub_ros():
    """test_six_leg's lift_test and gait_test import rclpy and sensor_msgs at the top."""
    class _Any:
        def __init__(self, *a, **k):
            pass

    for name, attrs in (('rclpy', {}), ('rclpy.executors', {'ExternalShutdownException': Exception}),
                        ('rclpy.node', {'Node': _Any}), ('rclpy.signals', {'SignalHandlerOptions': _Any}),
                        ('sensor_msgs', {}), ('sensor_msgs.msg', {'JointState': _Any}),
                        ('nav_msgs', {}), ('nav_msgs.msg', {'Odometry': _Any})):
        module = sys.modules.setdefault(name, types.ModuleType(name))
        for k, v in attrs.items():
            setattr(module, k, v)


def export(name, params):
    from six_leg_test import test04
    from six_leg_test.gaits import GAITS as BUILDERS

    robot = test04.Robot()
    plan = BUILDERS[name](robot, **params)
    problems, info = plan.check()
    times = np.arange(0.0, plan.duration + 1e-9, 1.0 / RATE)
    missing = [j for j in rc.JOINTS if j not in plan.joints(0.0)]
    if missing:
        raise SystemExit(f'{name}: the plan has no target for {missing}')
    q, dq, wheel, body, body_vel, load, swing, tau_ff, phase = [], [], [], [], [], [], [], [], []
    rolled = 0.0
    phase_names = [p for _, p in plan.phases]
    for t in times:
        target = plan.joints(t)
        ahead, behind = plan.joints(t + DIFF / 2), plan.joints(t - DIFF / 2)
        rate = {j: (ahead[j] - behind[j]) / DIFF for j in target}
        q.append([target[j] for j in rc.JOINTS])
        dq.append([rate[j] for j in rc.JOINTS])
        speed = plan.rolling_speed(t)
        w = []
        for g in rc.LEGS:
            limb = robot.limbs['leg_' + g]
            progress = plan.swing_progress('leg_' + g, t)
            landing = progress is not None and plan.swing_end < 1.0 and progress >= plan.swing_end
            if abs(speed) > 1e-4:
                w.append(plan.wheel_sign[limb.wheel] * speed / test04.WHEEL_RADIUS)
            elif plan.load('leg_' + g, t) > 1e-3 or landing:
                w.append(-(rate[limb.hip] + rate[limb.knee]) * plan.wheel_axis_along_leg('leg_' + g, t))
            else:
                w.append(0.0)
        wheel.append(w)
        # Rolling moves the whole robot, feet and all, which the plan doesn't keep in its body path
        # (its frame rolls along): the base's x gets the rolling speed's integral.
        rolled += speed / RATE if t > 0.0 else 0.0
        x, y, z = plan.body_position(t)
        vx, vy = plan.body_velocity(t)
        body.append((x + rolled, y, z))
        body_vel.append((vx + speed, vy))
        load.append([plan.load(n, t) for n in LIMBS])
        swing.append([(-1.0 if plan.swing_progress(n, t) is None else plan.swing_progress(n, t)) for n in LIMBS])
        ff = plan.feedforward(t, target)
        tau_ff.append([ff.get(j, 0.0) for j in rc.JOINTS])
        phase.append(phase_names.index(plan.phase_at(t)))
    start = {j: v for j, v in zip(rc.JOINTS, q[0])}
    stance = rc.STANCES['six']
    off = max(abs(start[j] - stance.get(j, 0.0)) for j in rc.JOINTS)
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f'{name}.npz')
    meta = {'gait': name, 'params': params, 'rate': RATE, 'duration': plan.duration,
            'target_distance': plan.target_distance, 'main_phases': list(plan.main_phases),
            'phases': [(t0, p) for t0, p in plan.phases], 'limbs': LIMBS, 'joints': rc.JOINTS,
            'wheels': rc.WHEELS, 'stand_height': robot.stand_height, 'problems': problems,
            'source': os.path.join(TEST_SIX_LEG, 'six_leg_test', 'gaits.py')}
    f32 = lambda a: np.asarray(a, np.float32)  # noqa: E731
    np.savez(path, t=f32(times), q=f32(q), dq=f32(dq), wheel=f32(wheel), body=f32(body),
             body_vel=f32(body_vel), load=f32(load), swing=f32(swing), tau_ff=f32(tau_ff),
             phase=np.asarray(phase, np.int16), meta=json.dumps(meta))
    qa, wa = np.asarray(q), np.asarray(wheel)
    print(f'{name}: {plan.duration:.1f} s ({len(times)} samples), walks {plan.target_distance:.2f} m, '
          f'starts {off:.3f} rad off the six stance, body z {min(b[2] for b in body):.3f}-{max(b[2] for b in body):.3f} m, '
          f'fastest joint {np.abs(np.asarray(dq)).max():.2f} rad/s, wheels up to {np.abs(wa).max():.1f} rad/s; '
          f'phases {[p for _, p in plan.phases]}; plan check: {problems or "ok"} -> {os.path.relpath(path, REPO)}')
    if not np.isfinite(qa).all():
        raise SystemExit(f'{name}: non-finite targets')


def main():
    _stub_ros()
    sys.path.insert(0, TEST_SIX_LEG)
    names = sys.argv[1:] or list(GAITS)
    for name in names:
        export(name, GAITS[name])


if __name__ == '__main__':
    main()
