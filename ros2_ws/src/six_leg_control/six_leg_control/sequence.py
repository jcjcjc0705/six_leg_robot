"""Command sequence files: MIT commands over time, the same on every stack that plays them.

CSV, lines starting with # are comments, the first other line is the header:

    t,leg_lf1_lf2.q,leg_lf1_lf2.kp,leg_lf1_lf2.kd,leg_lf2_lf3.q,...,leg_lf_wheel.v

- t: seconds from the start, first row 0, strictly increasing. Rows are held until the next one
  (zero-order hold), like the motor holding its last CAN frame.
- DM joints: <joint>.q (rad), .kp, .kd required; .dq (rad/s) and .tau (N*m) optional, 0 if
  missing. Joint-side SI units, as in mit_msgs/MitCommand.
- Wheels: <joint>.v (rad/s).
"""
import numpy as np

DM_FIELDS = ('q', 'dq', 'kp', 'kd', 'tau')
REQUIRED = ('q', 'kp', 'kd')


class Sequence:
    def __init__(self, path):
        with open(path) as f:
            lines = [ln.strip() for ln in f if ln.strip() and not ln.lstrip().startswith('#')]
        if len(lines) < 2:
            raise ValueError(f'{path}: needs a header and at least one row')
        header = [h.strip() for h in lines[0].split(',')]
        try:
            data = np.array([[float(x) for x in ln.split(',')] for ln in lines[1:]])
        except ValueError as e:
            raise ValueError(f'{path}: {e}') from None
        if data.ndim != 2 or data.shape[1] != len(header):
            raise ValueError(f'{path}: every row needs {len(header)} values, like the header')
        if not np.all(np.isfinite(data)):
            raise ValueError(f'{path}: values must be finite')
        if header[0] != 't':
            raise ValueError(f'{path}: the first column must be t')
        self.t = data[:, 0]
        if self.t[0] != 0.0 or np.any(np.diff(self.t) <= 0):
            raise ValueError(f'{path}: t must start at 0 and increase')

        self.dm = {}      # joint -> {field: column}
        self.wheel = {}   # joint -> column
        for col, name in enumerate(header[1:], start=1):
            joint, _, field = name.rpartition('.')
            if not joint or field not in DM_FIELDS + ('v',):
                raise ValueError(f'{path}: column {name!r} is not <joint>.<q|dq|kp|kd|tau|v>')
            if field == 'v':
                self.wheel[joint] = data[:, col]
            else:
                self.dm.setdefault(joint, {})[field] = data[:, col]
        for joint, fields in self.dm.items():
            missing = [f for f in REQUIRED if f not in fields]
            if missing:
                raise ValueError(f'{path}: {joint} has no {", ".join(missing)} column')
            if joint in self.wheel:
                raise ValueError(f'{path}: {joint} has both MIT and wheel columns')
            if np.any(fields['kp'] < 0) or np.any(fields['kd'] < 0):
                raise ValueError(f'{path}: {joint}: kp and kd must not be negative')
            for f in ('dq', 'tau'):
                fields.setdefault(f, np.zeros(len(self.t)))

    @property
    def duration(self):
        return float(self.t[-1])

    def bind(self, dm_joints, wheel_joints):
        """Arrays in a stack's joint order: (q, dq, kp, kd, tau) each rows x dm_joints, v rows x wheels.

        Every joint of the stack must be in the file. Joints in the file the stack doesn't have
        (a whole-robot file on the bench) are returned in `unused`.
        """
        missing = [j for j in dm_joints if j not in self.dm] + [j for j in wheel_joints if j not in self.wheel]
        if missing:
            raise ValueError(f'the file has no commands for {", ".join(missing)}, which this stack drives')
        unused = sorted(set(self.dm) - set(dm_joints)) + sorted(set(self.wheel) - set(wheel_joints))
        rows = len(self.t)
        cols = [np.stack([self.dm[j][f] for j in dm_joints], axis=1) if dm_joints else np.zeros((rows, 0))
                for f in DM_FIELDS]
        v = np.stack([self.wheel[j] for j in wheel_joints], axis=1) if wheel_joints else np.zeros((rows, 0))
        return cols, v, unused

    def index_at(self, elapsed):
        """The row in force elapsed seconds after the start."""
        return max(0, int(np.searchsorted(self.t, elapsed, side='right')) - 1)
