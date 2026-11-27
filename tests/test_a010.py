"""robot_image/hardware/sensors/sen0581_tof/tools/a010.py without a ToF: frames, AT answers, distances."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'sensors',
                                'sen0581_tof', 'tools'))
import a010 as t  # noqa: E402

# the header of a frame captured from a SEN0581 (2026-11-28): 00 FF, length 10016, the 16 info bytes
CAPTURED_HEAD = bytes.fromhex('00ff2027ff005356320901000000646458 0d2300'.replace(' ', ''))


def test_captured_header():
    pixels = bytes((i * 7) % 256 for i in range(100 * 100))
    body = CAPTURED_HEAD + pixels
    frame = body + bytes([sum(body) & 0xFF, 0xDD])
    (f,) = t.FrameParser().feed(frame)
    assert (f.rows, f.cols, f.frame_id, f.sensor_temp, f.driver_temp) == (100, 100, 0x0D58, 0x53, 0x56)
    assert f.exposure == 0x00010932 and f.pixels == pixels


def test_frames_text_and_damage():
    a = t.frame_bytes(1, 100, 100, bytes([50] * 10000))
    b = t.frame_bytes(2, 50, 50, bytes(range(250)) * 10)
    bad = bytearray(t.frame_bytes(3, 100, 100, bytes([9] * 10000)))
    bad[500] ^= 0xFF
    p = t.FrameParser()
    got = p.feed(b'+DISP=3\r\nOK\r\n' + a[:4000]) + p.feed(a[4000:] + bytes(bad) + b)
    assert [(f.frame_id, f.rows) for f in got] == [(1, 100), (2, 50)]
    assert p.checksum_errors == 1 and b'+DISP=3' in p.text
    assert t.answer_value(p.text.decode(), 'DISP') == 3
    assert t.answer_value('+UNIT= 0\r\nOK\r\n', 'UNIT') == 0          # it answers with a space
    assert t.answer_value('+ANTIMMI=-1\r\nOK', 'ANTIMMI') == -1
    assert t.answer_value('OK', 'FPS') is None


def test_distances():
    assert t.to_mm(0, 0) is None and t.to_mm(255, 0) is None
    assert t.to_mm(51, 0) == pytest.approx(100.0)                 # (51 / 5.1)^2
    assert t.to_mm(100, 5) == 500.0
    m = t.lut(0)
    assert m[0] is None and m[255] is None and m[102] == pytest.approx(0.4)
    assert all(a < b for a, b in zip(m[1:254], m[2:255]))          # farther with the value


def test_intrinsics():
    fx, fy, cx, cy = t.intrinsics(100, 100)
    assert fx == pytest.approx(50 / math.tan(math.radians(35)))
    assert fy == pytest.approx(50 / math.tan(math.radians(30)))
    assert (cx, cy) == (49.5, 49.5)
