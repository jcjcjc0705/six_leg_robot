"""Numbers from bench_noload's recordings (docs/ARCHITECTURE.md 7.3).

    ros2 run six_leg_control bench_analysis <file.csv> [...]

Per file: a summary on stdout, <file>.json with the numbers and <file>.png with the run
(matplotlib, if there is one). The MIT gains are taken as the motor gets them: the protocol sends
kp in 12 bits over 0-500 and kd over 0-5, truncated, so kp 10 arrives as 9.89.

  latency    state samples (and ms) from the sample a command was made from to the first one
             whose torque has moved a quarter of the way (a 4310 starts turning at once, and its
             torque falls back before it gets near the full step).
  breakaway  torque just before each slip after the joint stood still (static friction), per
             direction; median torque while creeping; fed-back torque against the MIT torque the
             command asks while the joint stands still.
  speed      mean speed and torque in the second three quarters of each constant-speed stretch;
             fit tau = Tc*sign(v) + b*v + c.
  sine       least squares tau = J*qdd + Tc*sign(qd) + b*qd + c over the rows faster than a
             threshold, all frequencies together and each alone (qdd from the fed-back speed).
  ringdown   the least squares above over the ringing rows (the inertia), and the time between
             turning points (speed zero crossings) after each target step, without the first half
             cycle (its start is the command's latency): w = pi / half period. With that inertia
             J, J*w^2 is the stiffness the drive actually gives while ringing, against the kp
             asked. kp / w^2 is not the inertia: on the DMs that stiffness is about 0.57 kp
             (static it is kp), so kp / w^2 comes out about 1.75 times the inertia. The drive's
             current loop does not compensate the back EMF, so while the rotor accelerates it
             gives about 0.75 x the register's inertia x the acceleration less torque than asked,
             at the factory current-loop bandwidth I_BW 1000; inversely proportional to I_BW.
             The robot's DMs run at 2000: about 0.74 kp and 1.35 times the inertia
             (docs/ARCHITECTURE.md 5.6, 12, 2026-11-24).

The inertia from the fed-back torque matched the drives' own identified rotor inertia (register
0x0C times the gear ratio squared) within 5-15 % on the bench, slightly under it.
"""
import argparse
import csv
import json
import math
import os

import numpy as np

KP_STEP = 500.0 / 4095.0
KD_STEP = 5.0 / 4095.0
# Speed (rad/s) above which a joint counts as moving, below half of which as standing still.
MOVING = {'10010': 0.05, '4310': 0.1}
# Rows slower than this are left out of the least squares (the sign of the friction is unclear).
FIT_SPEED = {'10010': 0.2, '4310': 0.3}
# Ringdown: a half cycle counts while the speed in it peaks above this.
RING_SPEED = {'10010': 0.3, '4310': 0.5}
# Torque (N*m) the command must ask before its ratio to the fed-back torque counts.
STATIC_TORQUE = {'10010': 0.5, '4310': 0.05}


def gain(x, step):
    return np.floor(np.asarray(x, float) / step + 1e-6) * step


def load(path):
    with open(path) as f:
        meta = json.loads(f.readline()[1:])
        rows = list(csv.DictReader(f))
    labels = np.array([r['label'] for r in rows])
    d = {c: np.array([float(r[c]) for r in rows]) for c in rows[0] if c != 'label'}
    d['kp'] = gain(d['cmd_kp'], KP_STEP)
    d['kd'] = gain(d['cmd_kd'], KD_STEP)
    t = d['stamp']
    d['qdd'] = np.full_like(t, np.nan)
    d['qdd'][1:-1] = (d['dq'][2:] - d['dq'][:-2]) / (t[2:] - t[:-2])
    return meta, labels, d


def segments(labels):
    """(label, first row, row after the last) for each stretch of one label."""
    out, a = [], 0
    for i in range(1, len(labels) + 1):
        if i == len(labels) or labels[i] != labels[a]:
            out.append((str(labels[a]), a, i))
            a = i
    return out


def lstsq(X, y):
    sol, *_ = np.linalg.lstsq(X, y, rcond=None)
    pred = X @ sol
    ss = float(np.sum((y - np.mean(y)) ** 2))
    r2 = 1.0 - float(np.sum((y - pred) ** 2)) / ss if ss > 0 else float('nan')
    return sol, r2, float(np.sqrt(np.mean((y - pred) ** 2)))


def inertia_fit(d, mask):
    """tau = J*qdd + Tc*sign(qd) + b*qd + c over the rows in mask."""
    m = mask & np.isfinite(d['qdd'])
    if m.sum() < 20:
        return None
    X = np.column_stack([d['qdd'][m], np.sign(d['dq'][m]), d['dq'][m], np.ones(m.sum())])
    (J, Tc, b, c), r2, rms = lstsq(X, d['tau'][m])
    return dict(J=float(J), Tc=float(Tc), b=float(b), c=float(c), r2=r2, rms=rms, rows=int(m.sum()))


def fmt_fit(f):
    return (f'J {f["J"]:.5f} kg*m^2, Tc {f["Tc"]:.3f} N*m, b {f["b"]:.4f} N*m*s/rad, c {f["c"]:+.3f}; '
            f'R^2 {f["r2"]:.3f}, rms {f["rms"]:.3f} N*m, {f["rows"]} rows')


def a_latency(meta, labels, d):
    steps, ms = [], []
    for k in range(1, len(labels)):
        if not labels[k].startswith(('step', 'back')) or d['cmd_q'][k] == d['cmd_q'][k - 1]:
            continue
        expected = d['kp'][k] * (d['cmd_q'][k] - d['cmd_q'][k - 1])
        for m in range(k + 1, min(k + 8, len(labels))):
            if (d['tau'][m] - d['tau'][k]) * math.copysign(1.0, expected) >= 0.25 * abs(expected):
                steps.append(m - k)
                ms.append(1000.0 * (d['stamp'][m] - d['stamp'][k]))
                break
        else:
            steps.append(None)
    seen = [s for s in steps if s is not None]
    hist = {str(s): seen.count(s) for s in sorted(set(seen))}
    delay0 = meta.get('start', 0.0) - meta.get('stamp0', meta.get('start', 0.0))
    rx = 1000.0 * (d['t'] - d['stamp'] + delay0)
    proc = 1000.0 * (d['pub'] - d['t'])
    gaps = np.diff(d['stamp'])
    res = dict(events=len(steps), missed=steps.count(None), samples_after=hist,
               median_samples=float(np.median(seen)) if seen else None,
               median_ms=float(np.median(ms)) if ms else None,
               state_receive_ms=dict(median=float(np.median(rx)), p99=float(np.percentile(rx, 99))),
               processing_ms=dict(median=float(np.median(proc)), p99=float(np.percentile(proc, 99))),
               sample_period_ms=dict(median=float(1000 * np.median(gaps)), max=float(1000 * np.max(gaps)),
                                     over_15ms=int(np.sum(gaps > 0.015))))
    print(f'  {len(steps)} steps, {res["missed"]} not seen within 7 samples; seen after '
          + ', '.join(f'{n}x {s} samples' for s, n in hist.items())
          + (f' (median {res["median_ms"]:.0f} ms of state time)' if ms else ''))
    print(f'  joint_states reach this node {res["state_receive_ms"]["median"]:.2f} ms after their stamp '
          f'(p99 {res["state_receive_ms"]["p99"]:.2f}); command out {res["processing_ms"]["median"]:.2f} ms '
          f'after that (p99 {res["processing_ms"]["p99"]:.2f})')
    print(f'  sample period median {res["sample_period_ms"]["median"]:.2f} ms, max '
          f'{res["sample_period_ms"]["max"]:.1f}, {res["sample_period_ms"]["over_15ms"]} gaps over 15 ms')
    return res


def a_breakaway(meta, labels, d):
    motor = meta['motor']
    vth = MOVING[motor]
    events, creep = [], {1: [], -1: []}
    for lab, a, b in segments(labels):
        if not lab.startswith('creep'):
            continue
        direction = 1 if lab.endswith('+') else -1
        still = 0
        for m in range(a, b):
            v = d['dq'][m]
            if abs(v) < vth / 2:
                still += 1
                continue
            if abs(v) >= vth and still >= 15:
                s = 1 if v > 0 else -1
                window = d['tau'][max(a, m - 5):m + 1] * s
                events.append(dict(direction=s, torque=float(np.max(window)),
                                   position=float(d['q'][m] - meta['q0']), t=float(d['t'][m])))
            still = 0
            if (v > 0) == (direction > 0):
                creep[direction].append(d['tau'][m] * direction)
    res = {'events': events}
    for s, name in ((1, '+'), (-1, '-')):
        tq = [e['torque'] for e in events if e['direction'] == s]
        res[name] = dict(slips=len(tq), static_mean=float(np.mean(tq)) if tq else None,
                         static_std=float(np.std(tq)) if tq else None,
                         static_min=float(np.min(tq)) if tq else None,
                         static_max=float(np.max(tq)) if tq else None,
                         creeping_median=float(np.median(creep[s])) if creep[s] else None)
        line = f'  {name}: {len(tq)} slips'
        if tq:
            line += f', torque before the slip {np.mean(tq):.3f} +- {np.std(tq):.3f} N*m ({np.min(tq):.3f}-{np.max(tq):.3f})'
        if creep[s]:
            line += f'; while creeping, median {np.median(creep[s]):.3f} N*m'
        print(line)
    # Fed-back torque against the MIT torque asked, while the joint stands still.
    asked = d['kp'] * (d['cmd_q'] - d['q']) + d['kd'] * (d['cmd_dq'] - d['dq'])
    m = (np.abs(d['dq']) < vth / 2) & (np.abs(asked) > STATIC_TORQUE[motor]) & (np.char.startswith(labels, 'creep') | np.char.startswith(labels, 'hold'))
    if m.sum() > 10:
        (ratio, offset), r2, rms = lstsq(np.column_stack([asked[m], np.ones(m.sum())]), d['tau'][m])
        res['feedback_vs_asked'] = dict(ratio=float(ratio), offset=float(offset), r2=r2, rms=rms, rows=int(m.sum()))
        print(f'  standing still: fed-back torque = {ratio:.3f} x asked {offset:+.3f} N*m '
              f'(R^2 {r2:.3f}, {m.sum()} rows)')
    return res


def a_speed(meta, labels, d):
    rows = []
    for lab, a, b in segments(labels):
        if not lab.startswith('cruise'):
            continue
        s = slice(a + (b - a) // 4, b)
        if b - s.start < 5:
            continue
        rows.append(dict(v_cmd=float(lab.split()[1]), v=float(np.mean(d['dq'][s])), v_std=float(np.std(d['dq'][s])),
                         tau=float(np.mean(d['tau'][s])), tau_std=float(np.std(d['tau'][s])), rows=b - s.start))
    res = {'cruise': rows}
    print('    v cmd     v meas    tau mean  tau std  rows')
    for r in rows:
        print(f'  {r["v_cmd"]:+7.2f}  {r["v"]:+8.3f}  {r["tau"]:+8.3f}  {r["tau_std"]:7.3f}  {r["rows"]:4d}')
    if len(rows) >= 4:
        v = np.array([r['v'] for r in rows])
        tau = np.array([r['tau'] for r in rows])
        (Tc, b, c), r2, rms = lstsq(np.column_stack([np.sign(v), v, np.ones_like(v)]), tau)
        res['fit'] = dict(Tc=float(Tc), b=float(b), c=float(c), r2=r2, rms=rms)
        print(f'  fit tau = {Tc:.3f}*sign(v) + {b:.4f}*v {c:+.3f} N*m (R^2 {r2:.3f}, rms {rms:.3f})')
        for s, name in ((1, '+'), (-1, '-')):
            m = np.sign(v) == s
            if m.sum() >= 3:
                (c0, c1), r2s, _ = lstsq(np.column_stack([np.ones(m.sum()), v[m]]), tau[m])
                res['fit' + name] = dict(intercept=float(c0), slope=float(c1), r2=r2s)
                print(f'  {name} only: tau = {c0:+.3f} + {c1:.4f}*v (R^2 {r2s:.3f})')
        reached = [r for r in rows if abs(r['v'] - r['v_cmd']) <= 0.05 * abs(r['v_cmd'])]
        if reached:
            res['fastest_tracked'] = float(max(abs(r['v_cmd']) for r in reached))
            print(f'  fastest speed tracked within 5 %: {res["fastest_tracked"]:g} rad/s')
    return res


def a_sine(meta, labels, d):
    moving = np.abs(d['dq']) > FIT_SPEED[meta['motor']]
    sine = np.char.startswith(labels, 'sine')
    res = {'all': inertia_fit(d, moving & sine), 'per_frequency': {}}
    if res['all']:
        print('  all: ' + fmt_fit(res['all']))
    for lab, a, b in segments(labels):
        if lab.startswith('sine'):
            m = np.zeros(len(labels), bool)
            m[a:b] = True
            f = inertia_fit(d, m & moving)
            if f:
                res['per_frequency'][lab.split()[1]] = f
                print(f'  {lab:9s} ' + fmt_fit(f))
    return res


def turning_points(t, v, vmin):
    """Times where the speed crosses zero, between half cycles whose speed peaks above vmin."""
    s = np.sign(v)
    idx = [i for i in range(len(v) - 1) if s[i] != 0 and s[i + 1] != 0 and s[i] != s[i + 1]]
    times = [t[i] + (t[i + 1] - t[i]) * v[i] / (v[i] - v[i + 1]) for i in idx]
    keep = []
    for n, i in enumerate(idx):
        before = np.max(np.abs(v[(idx[n - 1] + 1 if n else 0):i + 1]))
        after = np.max(np.abs(v[i + 1:(idx[n + 1] + 1 if n + 1 < len(idx) else len(v))]))
        if before < vmin or after < vmin:
            break
        keep.append(times[n])
    return keep


def a_ringdown(meta, labels, d):
    motor = meta['motor']
    moving = np.abs(d['dq']) > FIT_SPEED[motor]
    res = {'fit': inertia_fit(d, moving & np.char.startswith(labels, 'ring')), 'events': [], 'per_kp': {}}
    if res['fit']:
        print('  least squares: ' + fmt_fit(res['fit']))
    J = res['fit']['J'] if res['fit'] else None
    for lab, a, b in segments(labels):
        if not lab.startswith('ring'):
            continue
        kp, kd = float(d['kp'][a]), float(d['kd'][a])
        tp = turning_points(d['stamp'][a:b], d['dq'][a:b], RING_SPEED[motor])
        event = dict(label=lab, kp=kp, kd=kd, half_periods=[float(h) for h in np.diff(tp)])
        if len(tp) >= 2:
            w = math.pi / float(np.mean(np.diff(tp)))
            event['w'] = w
            if J:   # stiffness the drive gives: J*(w^2 + (kd/2J)^2), the light damping lowers w a little
                event['stiffness_ratio'] = J * (w * w + (kd / (2 * J)) ** 2) / kp
        res['events'].append(event)
    for kp in sorted({e['kp'] for e in res['events']}):
        ratios = [e['stiffness_ratio'] for e in res['events'] if e['kp'] == kp and 'stiffness_ratio' in e]
        halves = sum(len(e['half_periods']) for e in res['events'] if e['kp'] == kp)
        res['per_kp'][f'{kp:.4f}'] = dict(stiffness_ratio=float(np.median(ratios)) if ratios else None,
                                          values=ratios, half_periods=halves)
        print(f'  kp {kp:.3f}: ' + (f'ringing stiffness / kp {np.median(ratios):.2f} (median of {len(ratios)} '
                                     f'steps, {halves} half cycles)' if ratios else 'no ringing seen'))
    return res


ANALYSES = dict(latency=a_latency, breakaway=a_breakaway, speed=a_speed, sine=a_sine, ringdown=a_ringdown)


def plot(path, meta, labels, d, res):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    extra = meta['experiment'] == 'speed' and res.get('cruise')
    fig, ax = plt.subplots(4 if extra else 3, 1, figsize=(14, 11 if extra else 9))
    t, q0 = d['t'], meta['q0']
    ax[0].plot(t, d['cmd_q'] - q0, label='target')
    ax[0].plot(t, d['q'] - q0, label='q')
    ax[0].set_ylabel('rad from start')
    ax[1].plot(t, d['cmd_dq'], label='dq*')
    ax[1].plot(t, d['dq'], label='dq')
    ax[1].set_ylabel('rad/s')
    asked = d['kp'] * (d['cmd_q'] - d['q']) + d['kd'] * (d['cmd_dq'] - d['dq'])
    ax[2].plot(t, asked, label='MIT torque asked', alpha=0.6)
    ax[2].plot(t, d['tau'], label='fed back')
    ax[2].set_ylabel('N*m')
    ax[2].set_xlabel('s')
    for a in ax[:3]:
        a.grid(True, alpha=0.3)
        a.legend(loc='upper right')
    if extra:
        v = [r['v'] for r in res['cruise']]
        tau = [r['tau'] for r in res['cruise']]
        ax[3].plot(v, tau, 'o')
        ax[3].set_xlabel('speed, rad/s')
        ax[3].set_ylabel('friction, N*m')
        ax[3].grid(True, alpha=0.3)
    fig.suptitle(f'{meta["experiment"]} {meta["joint"]} (DM-J{meta["motor"]}) '
                 f'{os.path.basename(path)}' + (f'  ABORTED: {meta["aborted"]}' if meta.get('aborted') else ''))
    fig.tight_layout()
    out = path[:-4] + '.png'
    fig.savefig(out, dpi=90)
    plt.close(fig)
    return out


def analyse(path):
    meta, labels, d = load(path)
    temps = d['temp'][np.isfinite(d['temp'])]
    print(f'{os.path.basename(path)}: {meta["experiment"]} on {meta["joint"]} (DM-J{meta["motor"]}), '
          f'{d["t"][-1]:.0f} s, {len(labels)} rows'
          + (f', coil {temps[0]:.0f}->{temps[-1]:.0f} C' if len(temps) else '')
          + (f'  ABORTED: {meta["aborted"]}' if meta.get('aborted') else ''))
    res = ANALYSES[meta['experiment']](meta, labels, d)
    res['meta'] = meta
    with open(path[:-4] + '.json', 'w') as f:
        json.dump(res, f, indent=1)
    png = plot(path, meta, labels, d, res)
    if png:
        print(f'  plot: {png}')
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('files', nargs='+')
    for path in ap.parse_args().files:
        analyse(path)


if __name__ == '__main__':
    main()
