"""An IR's calibration, d = scale * V^-exponent (m), and the file it goes into (ir_scale, ir_exponent: A0-A5 in
order): mega_hub's config/mega_hub.yaml, which the robot's node reads, when mega_hub is beside this package;
else config/ir_calibration.yaml here. For ir_ui.py; no Qt.
"""
import math
import os
import re

NAMES = ['lf', 'lr', 'rf', 'rr', 'arm_l', 'arm_r']         # A0-A5
DISTANCES = [0.20, 0.30, 0.50, 0.80, 1.20]                  # m: the calibration's default steps
HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT_CONFIG = os.path.normpath(os.path.join(HERE, '..', '..', 'mega_hub', 'config', 'mega_hub.yaml'))
OWN_CONFIG = os.path.normpath(os.path.join(HERE, '..', 'config', 'ir_calibration.yaml'))
CONFIG = ROBOT_CONFIG if os.path.exists(ROBOT_CONFIG) else OWN_CONFIG
DEFAULT = (0.6037, 1.16)            # the data sheet's typical curve (20 cm at 2.5 V, 150 cm at about 0.45 V)
TEMPLATE = (f"# GP2Y0A02 calibration (ir_ui.py): d = ir_scale * V^-ir_exponent (m), A0-A5: {', '.join(NAMES)}\n"
            f"ir_scale: [{', '.join([str(DEFAULT[0])] * len(NAMES))}]\n"
            f"ir_exponent: [{', '.join([str(DEFAULT[1])] * len(NAMES))}]\n")


def fit(points):
    """[(distance m, volts)] -> (scale, exponent): the least-squares line ln d = ln scale - exponent * ln V.
    Needs two distances with different voltages."""
    pts = [(math.log(v), math.log(d)) for d, v in points if d > 0 and v > 0]
    if len(pts) < 2:
        raise ValueError('needs at least two distances')
    mx = sum(x for x, _ in pts) / len(pts)
    my = sum(y for _, y in pts) / len(pts)
    sxx = sum((x - mx) ** 2 for x, _ in pts)
    if sxx == 0:
        raise ValueError('every distance gave the same voltage')
    slope = sum((x - mx) * (y - my) for x, y in pts) / sxx
    return math.exp(my - slope * mx), -slope


def distance(volts, scale, exponent):
    return scale * volts ** -exponent if volts > 0 else math.inf


def _find(text, key):
    m = re.search(rf'^(\s*{key}:\s*\[)([^\]]*)(\].*)$', text, re.M)
    if not m:
        raise ValueError(f'{key} not found')
    return m


def read_config(path=CONFIG):
    """-> (scales, exponents), six each; the data sheet's curve when the file isn't there yet."""
    if not os.path.exists(path):
        return [DEFAULT[0]] * len(NAMES), [DEFAULT[1]] * len(NAMES)
    with open(path) as f:
        text = f.read()
    out = []
    for key in ('ir_scale', 'ir_exponent'):
        values = [float(v) for v in _find(text, key).group(2).split(',')]
        if len(values) != len(NAMES):
            raise ValueError(f'{key} has {len(values)} values, not {len(NAMES)}')
        out.append(values)
    return out[0], out[1]


def write_config(path, index, scale, exponent):
    """Set sensor `index`'s scale and exponent in the file, leaving the rest of it as it is (made first when
    it isn't there)."""
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w') as f:
            f.write(TEMPLATE)
    with open(path) as f:
        text = f.read()
    for key, value in (('ir_scale', f'{scale:.4f}'), ('ir_exponent', f'{exponent:.3f}')):
        m = _find(text, key)
        values = [v.strip() for v in m.group(2).split(',')]
        values[index] = value
        text = text[:m.start()] + m.group(1) + ', '.join(values) + m.group(3) + text[m.end():]
    with open(path, 'w') as f:
        f.write(text)
