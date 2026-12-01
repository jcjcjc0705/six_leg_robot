"""robot_image/hardware/sensors/gp2y0a02_ir/tools/ir_source.py: a board's printed numbers as voltages."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware',
                                'sensors', 'gp2y0a02_ir', 'tools'))
import ir_cal  # noqa: E402
import ir_source  # noqa: E402


def test_parse_line_units():
    assert ir_source.parse_line('0.25 2.4 1.30\r\n', 'V') == [0.25, 2.4, 1.3]
    assert ir_source.parse_line('250,2400', 'mV') == [0.25, 2.4]
    assert ir_source.parse_line('A1023 0 512', '1023@5V') == pytest.approx([5.0, 0.0, 512 * 5 / 1023])
    assert ir_source.parse_line('4095\t2048', '4095@3.3V') == pytest.approx([3.3, 2048 * 3.3 / 4095])
    assert ir_source.parse_line('1 2 3 4 5 6 7 8', 'V') == [1, 2, 3, 4, 5, 6, 7, 8]    # as many as it prints
    assert len(ir_source.parse_line(' '.join(['1'] * 20), 'V')) == 16                  # up to a board's 16
    assert ir_source.parse_line('ready\n', 'V') is None


def test_calibration_file_of_its_own(tmp_path):
    path = str(tmp_path / 'config' / 'ir_calibration.yaml')
    assert ir_cal.read_config(path) == ([], [])                                 # not there yet
    assert ir_cal.as_many(ir_cal.read_config(path), 7) == ([ir_cal.DEFAULT[0]] * 7, [ir_cal.DEFAULT[1]] * 7)
    ir_cal.write_config(path, 0, 0.5, 1.2)
    assert ir_cal.read_config(path) == ([0.5], [1.2])                           # as many as calibrated
    ir_cal.write_config(path, 6, 0.7, 1.1)                                      # the 7th: those before it filled in
    scales, exponents = ir_cal.read_config(path)
    assert len(scales) == 7 and scales[0] == 0.5 and scales[1:6] == [ir_cal.DEFAULT[0]] * 5 and exponents[6] == 1.1
    assert ir_cal.as_many((scales, exponents), 5) == (scales[:5], exponents[:5])


def test_ir_on_a_board_reads_its_pins_in_order():
    hub = ir_source.hub_module()
    assert hub is not None
    src = ir_source.HubIr(hub, [8, 3])
    assert src.channels == 2 and src.link.analog_pins == [8, 3]
    for fn in src.link._analog_fns:             # as the reader thread hands it out
        fn({3: 0.5, 8: 2.0}, 1000, 7.0)
    assert src.readings(0) == [(7.0, [2.0, 0.5])]
