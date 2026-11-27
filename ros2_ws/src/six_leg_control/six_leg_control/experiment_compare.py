"""Compare the robot and its Isaac copy in recorded experiments (docs/ARCHITECTURE.md 6.4).

    ros2 run six_leg_control experiment_compare <recording> [<recording> ...] [--window 3 8]
    (ros2 run six_leg_control experiment compare [<name> ...] [--window 3 8])

A recording is a directory experiment_recorder wrote (bag + experiment.json). Give the one
recording of a single machine running both stacks, or one per machine (the same experiment id).
The joint states of the robot (/joint_states) and of the copy (/sim/joint_states) are put on one
time axis, seconds from the start time (each machine's receive times; the clocks are assumed in
sync, chrony), resampled at 1 kHz over the time both cover (or --window FROM TO, s after the
start: e.g. to leave out standing up), and compared joint by joint:

  q rms, q max   position difference, sim - robot (rad)
  dq rms         velocity difference (rad/s)
  lag            the shift of the sim's position that best matches the robot's, each with its mean
                 taken off (a sag under gravity is an offset, not a delay); ms, + = sim later;
                 'flat' when the robot's joint barely moves
Positions are unwrapped first (Isaac wraps continuous joints, the wheels, at 2 pi).

Writes compare_<id>.csv (the table) and aligned_<id>.csv (100 Hz: t, then robot and sim q of each
joint) into the first recording, and compare_<id>.png (the joints that differ most) if matplotlib
is there. Open-loop sequences compare directly; with a policy the two runs drift apart by design,
so the numbers say how far, not which model is wrong.
"""
import argparse
import csv
import json
import os

import numpy as np

ROBOT, SIM = '/joint_states', '/sim/joint_states'
GRID = 0.001          # s
MAX_LAG = 0.5         # s


def read_recording(directory):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import JointState

    with open(os.path.join(directory, 'experiment.json')) as f:
        info = json.load(f)
    t0 = float(info['start_time'])
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=directory, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[ROBOT, SIM]))
    series = {}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        msg = deserialize_message(data, JointState)
        s = series.setdefault(topic, {'t': [], 'names': list(msg.name), 'q': [], 'dq': []})
        if list(msg.name) != s['names'] or len(msg.position) != len(msg.name):
            continue
        s['t'].append(stamp * 1e-9 - t0)
        s['q'].append(msg.position)
        s['dq'].append(msg.velocity if len(msg.velocity) == len(msg.name) else [np.nan] * len(msg.name))
    for s in series.values():
        s['t'], s['dq'] = np.array(s['t']), np.array(s['dq'])
        s['q'] = np.unwrap(np.array(s['q']), axis=0)
    return info, series


def best_lag(t, a, b_t, b):
    """Shift (s) of series b that best matches a on grid t, both without their means."""
    a = a - a.mean()

    def error(d):
        x = np.interp(t + d, b_t, b)
        return np.mean((a - (x - x.mean())) ** 2)

    coarse = np.arange(-MAX_LAG, MAX_LAG + 1e-9, 0.005)
    d0 = coarse[int(np.argmin([error(d) for d in coarse]))]
    fine = np.arange(d0 - 0.005, d0 + 0.005 + 1e-9, GRID)
    return float(fine[int(np.argmin([error(d) for d in fine]))])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('recordings', nargs='+')
    ap.add_argument('--window', nargs=2, type=float, metavar=('FROM', 'TO'),
                    help='compare only this part, s after the start')
    args = ap.parse_args()

    found, ids = {}, set()
    for directory in args.recordings:
        info, series = read_recording(directory)
        ids.add(info['id'])
        for topic, s in series.items():
            if topic in found:
                print(f'note: {topic} is in more than one recording; using the first')
                continue
            found[topic] = s
        print(f'{directory}: experiment {info["id"]} on {info["host"]}, '
              + ', '.join(f'{t} {len(s["t"])} messages' for t, s in series.items()))
        for m in info.get('models', []):
            if m.get('model') == 'motors':
                print('  motor models: ' + ', '.join(
                    f'{p["name"]} ({p["kind"]}, {p["model_sha256"][:12]})' for p in m.get('packages', []))
                      + f'; policy_delay_steps {m.get("policy_delay_steps")}')
            elif m.get('model') == 'imu':
                print(f'  IMU model: every {m.get("every_steps")} steps, noise {m.get("noise")}')
    if len(ids) > 1:
        print(f'warning: different experiments: {", ".join(sorted(ids))}')
    if ROBOT not in found or SIM not in found:
        raise SystemExit(f'need both {ROBOT} and {SIM}; found {", ".join(found) or "neither"}')
    robot, sim = found[ROBOT], found[SIM]
    joints = [j for j in robot['names'] if j in sim['names']]
    start = max(0.0, robot['t'][0], sim['t'][0])
    end = min(robot['t'][-1], sim['t'][-1]) - MAX_LAG
    if args.window:
        start, end = max(start, args.window[0] - MAX_LAG), min(end, args.window[1])
    if end <= start + 0.1:
        raise SystemExit('the two hardly overlap in time')
    t = np.arange(start + MAX_LAG, end, GRID)
    rows = []
    for j in joints:
        i, k = robot['names'].index(j), sim['names'].index(j)
        qr = np.interp(t, robot['t'], robot['q'][:, i])
        qs = np.interp(t, sim['t'], sim['q'][:, k])
        dqr = np.interp(t, robot['t'], robot['dq'][:, i])
        dqs = np.interp(t, sim['t'], sim['dq'][:, k])
        d = qs - qr
        lag = best_lag(t, qr, sim['t'], sim['q'][:, k]) if np.ptp(qr) > 0.01 else float('nan')
        rows.append({'joint': j, 'q_rms': float(np.sqrt(np.mean(d ** 2))), 'q_max': float(np.max(np.abs(d))),
                     'dq_rms': float(np.sqrt(np.nanmean((dqs - dqr) ** 2))), 'lag_ms': 1000 * lag})
    rows.sort(key=lambda r: -r['q_rms'])
    exp_id = sorted(ids)[0]
    print(f'\nexperiment {exp_id}: {len(joints)} joints, {t[0]:.2f} to {t[-1]:.2f} s after the start\n')
    print(f'{"joint":22s} {"q rms":>9s} {"q max":>9s} {"dq rms":>9s} {"lag":>8s}')
    for r in rows:
        lag = 'flat' if np.isnan(r['lag_ms']) else f'{r["lag_ms"]:+.0f} ms'
        print(f'{r["joint"]:22s} {r["q_rms"]:9.4f} {r["q_max"]:9.4f} {r["dq_rms"]:9.4f} {lag:>8s}')

    out = args.recordings[0]
    with open(os.path.join(out, f'compare_{exp_id}.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    t100 = t[::10]
    with open(os.path.join(out, f'aligned_{exp_id}.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t'] + [f'{j}.{side}' for j in joints for side in ('robot', 'sim')])
        cols = []
        for j in joints:
            i, k = robot['names'].index(j), sim['names'].index(j)
            cols += [np.interp(t100, robot['t'], robot['q'][:, i]), np.interp(t100, sim['t'], sim['q'][:, k])]
        for n, tt in enumerate(t100):
            w.writerow([f'{tt:.3f}'] + [f'{c[n]:.6f}' for c in cols])
    print(f'\nwrote {out}/compare_{exp_id}.csv, aligned_{exp_id}.csv', end='')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print()
        return
    top = [r['joint'] for r in rows[:6]]
    fig, axes = plt.subplots(len(top), 1, figsize=(10, 2.2 * len(top)), sharex=True, squeeze=False)
    for ax, j in zip(axes[:, 0], top):
        i, k = robot['names'].index(j), sim['names'].index(j)
        ax.plot(robot['t'], robot['q'][:, i], label='robot')
        ax.plot(sim['t'], sim['q'][:, k], label='sim', linestyle='--')
        ax.set_ylabel(f'{j}\n(rad)', fontsize=8)
        ax.grid(alpha=0.3)
    axes[0, 0].legend(loc='upper right', fontsize=8)
    axes[-1, 0].set_xlabel('s after the start')
    fig.suptitle(f'experiment {exp_id}: the joints that differ most')
    fig.tight_layout()
    fig.savefig(os.path.join(out, f'compare_{exp_id}.png'), dpi=110)
    print(f', compare_{exp_id}.png')


if __name__ == '__main__':
    main()
