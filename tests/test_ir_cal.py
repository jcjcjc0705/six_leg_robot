"""robot_image/hardware/sensors/gp2y0a02_ir/tools/ir_cal.py: fitting an IR's d = scale * V^-exponent, the distance as Range wants it, and writing the
calibration into a board's parameters."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware',
                                'sensors', 'gp2y0a02_ir', 'tools'))
import ir_cal  # noqa: E402


def test_fit_recovers_the_curve():
    points = [(d, (0.55 / d) ** (1 / 1.2)) for d in ir_cal.DISTANCES]    # d = 0.55 * V^-1.2
    a, b = ir_cal.fit(points)
    assert math.isclose(a, 0.55, rel_tol=1e-9) and math.isclose(b, 1.2, rel_tol=1e-9)
    assert math.isclose(ir_cal.distance(points[2][1], a, b), 0.50)
    with pytest.raises(ValueError):
        ir_cal.fit(points[:1])
    with pytest.raises(ValueError):
        ir_cal.fit([(0.2, 1.0), (0.5, 1.0)])


def test_the_default_file_reads():
    scales, exponents = ir_cal.as_many(ir_cal.read_config(), 5)
    assert len(scales) == len(exponents) == 5



def test_range_reading():
    s, e = ir_cal.DEFAULT
    assert math.isclose(ir_cal.range_reading(2.5, s, e), s * 2.5 ** -e)
    assert 0.20 < ir_cal.range_reading(2.5, s, e) < 0.22                   # the data sheet: 20 cm at 2.5 V
    assert ir_cal.range_reading(0.2, s, e) == math.inf                      # past 150 cm: nothing there
    assert ir_cal.range_reading(0.0, s, e) == math.inf
    assert ir_cal.range_reading(4.0, s, e) == -math.inf                     # under 20 cm


BOARD = """/**:
  ros__parameters:
    devices: [gps, ir]
    gps:
      plugin: ublox_max_m10s/hub_gps.py
      uart: 1
      baud: 38400
    ir:
      plugin: gp2y0a02_ir/hub_ir.py
      analog: [0, 1, 2, 3, 4, 5]
      # each one's d = scale * V^-exponent
      scale: [0.6037, 0.61, 0.62, 0.63, 0.64, 0.65]
      exponent: [1.16, 1.17, 1.18, 1.19, 1.2, 1.21]   # A0-A5
      min_range: 0.2
"""


def test_write_changes_one_sensor_and_keeps_the_rest(tmp_path):
    """In a board's parameters: the IR device's scale and exponent lines only, comments kept."""
    path = tmp_path / 'board.yaml'
    path.write_text(BOARD)
    before = path.read_text()
    old_scales, old_exponents = ir_cal.read_config(str(path))
    ir_cal.write_config(str(path), 3, 0.512345, 1.23456)
    scales, exponents = ir_cal.read_config(str(path))
    assert scales[3] == 0.5123 and exponents[3] == 1.235
    assert scales[:3] + scales[4:] == old_scales[:3] + old_scales[4:]
    assert exponents[:3] + exponents[4:] == old_exponents[:3] + old_exponents[4:]
    after = path.read_text()
    assert [line for line in before.splitlines() if 'scale:' not in line and 'exponent:' not in line] == \
           [line for line in after.splitlines() if 'scale:' not in line and 'exponent:' not in line]
