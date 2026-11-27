"""Write the example command sequences next to this file (plain Python, no numpy needed).

    python3 experiments/examples/make_examples.py

stance_sway.csv   the whole robot, simulation only: stand.py's stance and gains with kp ramped in
                  over 2 s, then the leg J2s sway +-0.1 rad at 0.5 Hz for 6 s, back to the stance.
bench_slow.csv    the bench (lf J2, J3, wheel): kp ramps 0 -> 20 over 2 s at the starting pose 0,
                  then each 10010 moves +-0.2 rad at 0.25 Hz for 8 s and the wheel at 1 rad/s,
                  then back to 0. Not run on the hardware yet: check the pose and gains first.
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
RATE = 100.0     # rows per second

DIRECT, BELT, WRIST = (100.0, 5.0), (200.0, 20.0), (10.0, 0.5)   # stand.py, simulation gains


def stance():
    joints = []
    for g in ('lf', 'lr', 'rf', 'rr'):
        joints += [('base_leg_' + g, 0.0, DIRECT), (f'leg_{g}1_{g}2', -45.0, BELT),
                   (f'leg_{g}2_{g}3', -45.0, BELT), (f'leg_{g}3_{g}4', 0.0, WRIST)]
    for s in ('l', 'r'):
        joints += [('base_arm_' + s, 0.0, DIRECT), (f'arm_{s}1_{s}2', -45.0, BELT),
                   (f'arm_{s}2_{s}3', -45.0, BELT), (f'arm_{s}3_gripper_{s}', -180.0, WRIST)]
    return [(j, math.radians(q), kp, kd) for j, q, (kp, kd) in joints]


def write(name, header, rows, comment):
    path = os.path.join(HERE, name)
    with open(path, 'w') as f:
        for line in comment.strip().splitlines():
            f.write(f'# {line}\n')
        f.write(','.join(header) + '\n')
        for r in rows:
            f.write(','.join(f'{x:.6g}' for x in r) + '\n')
    print(f'{path}: {len(rows)} rows')


def stance_sway():
    joints = stance()
    wheels = [f'leg_{g}_wheel' for g in ('lf', 'lr', 'rf', 'rr')]
    header = ['t'] + [f'{j}.{f}' for j, _, _, _ in joints for f in ('q', 'kp', 'kd')] + [f'{w}.v' for w in wheels]
    rows = []
    for i in range(int(10.0 * RATE) + 1):
        t = i / RATE
        ramp = min(1.0, t / 2.0)
        sway = 0.1 * math.sin(2 * math.pi * 0.5 * (t - 2.0)) if 2.0 <= t <= 8.0 else 0.0
        row = [t]
        for j, q, kp, kd in joints:
            hip = j.startswith('leg_') and j[6] == '1'       # leg_<g>1_<g>2: the leg J2s
            row += [q + (sway if hip else 0.0), ramp * kp, kd]
        rows.append(row + [0.0] * len(wheels))
    write('stance_sway.csv', header, rows, """
Simulation only (these targets and gains are for the simulated robot): stand.py's stance, kp
ramped in over 2 s, then the leg J2s sway +-0.1 rad at 0.5 Hz until 8 s. Written by make_examples.py.""")


def bench_slow():
    header = ['t', 'leg_lf1_lf2.q', 'leg_lf1_lf2.kp', 'leg_lf1_lf2.kd',
              'leg_lf2_lf3.q', 'leg_lf2_lf3.kp', 'leg_lf2_lf3.kd', 'leg_lf_wheel.v']
    rows = []
    for i in range(int(12.0 * RATE) + 1):
        t = i / RATE
        kp = 20.0 * min(1.0, t / 2.0)
        s = math.sin(2 * math.pi * 0.25 * (t - 2.0)) if 2.0 <= t <= 10.0 else 0.0
        wheel = 1.0 if 2.0 <= t <= 10.0 else 0.0
        rows.append([t, 0.2 * s, kp, 1.0, -0.2 * s, kp, 1.0, wheel])
    write('bench_slow.csv', header, rows, """
The bench (lf J2, J3 and the lf wheel). kp ramps 0 -> 20 over 2 s with the target at 0, then
each 10010 moves +-0.2 rad at 0.25 Hz and the wheel turns at 1 rad/s until 10 s, then back to
0. Not run on the hardware yet: check that 0 is a safe pose and the gains suit the bench.
Written by make_examples.py.""")


if __name__ == '__main__':
    stance_sway()
    bench_slow()
