"""robot_image/hardware/sensors/gp2y0a02_ir/tools/ir_cal.py: fitting an IR's d = scale * V^-exponent and
writing it into mega_hub.yaml."""
import math
import os
import shutil
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'sensors', 'gp2y0a02_ir',
                                'tools'))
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


def test_the_repo_config_reads():
    scales, exponents = ir_cal.read_config()
    assert len(scales) == len(exponents) == 6


def test_write_changes_one_sensor_and_keeps_the_rest(tmp_path):
    path = tmp_path / 'mega_hub.yaml'
    shutil.copy(ir_cal.CONFIG, path)
    before = path.read_text()
    ir_cal.write_config(str(path), 3, 0.512345, 1.23456)
    scales, exponents = ir_cal.read_config(str(path))
    old_scales, old_exponents = ir_cal.read_config()
    assert scales[3] == 0.5123 and exponents[3] == 1.235
    assert scales[:3] + scales[4:] == old_scales[:3] + old_scales[4:]
    assert exponents[:3] + exponents[4:] == old_exponents[:3] + old_exponents[4:]
    after = path.read_text()
    assert [line for line in before.splitlines() if 'ir_scale' not in line and 'ir_exponent' not in line] == \
           [line for line in after.splitlines() if 'ir_scale' not in line and 'ir_exponent' not in line]
