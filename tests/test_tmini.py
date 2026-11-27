"""robot_image/hardware/sensors/ydlidar_tmini_plus/tools/tmini.py without a LiDAR: answers, scan packets
(two captured from a T-mini Plus, and made-up ones), angles, the calibrations and the config file."""
import math
import os
import shutil
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'sensors',
                                'ydlidar_tmini_plus', 'tools'))
import tmini as t  # noqa: E402

# lidar_down, 2026-11-27: the scan command's answer, then a turn's first packet and the next one
SCAN_ANSWER = bytes.fromhex('a55a0500004081')
START = bytes.fromhex('aa55b901970097002551023405')
NEXT = bytes.fromhex(
    'aa55002801013d11217b07640501f40400000000000001000023a8063c100747b806478c0641c0063418073710072e7806'
    '0b9006150000089c050848050300000c00001500001d48052a500537440542e8044394042800001dcc042c28051f240516'
    '34051158050e78052264053454053f60051000002a00002a681129741129a011')


def test_answers():
    p = t.AnswerParser()
    got = p.feed(SCAN_ANSWER[:4]) + p.feed(SCAN_ANSWER[4:] + b'\x00' * 5)
    assert got == [(t.ANS_SCAN, b'\x00' * 5)]            # size 5 under the 2 subtype bits
    info = bytes([151, 2, 1, 1]) + bytes([2, 0, 2, 6, 0, 0, 0, 8, 0, 0, 0, 7, 0, 1, 7, 5])
    kind, payload = t.AnswerParser().feed(b'\x12\xaa' + t.answer(t.ANS_INFO, info))[0]
    d = t.parse_info(payload)
    assert (kind, d.model_name, d.firmware, d.hardware, d.serial) == \
        (t.ANS_INFO, 'T-mini Plus', '1.2', 1, '2026000800070175')
    assert t.parse_health(bytes([0, 0, 0])) == (0, 0)
    assert t.parse_frequency((1000).to_bytes(4, 'little')) == 10.0
    with pytest.raises(t.LidarError):
        t.parse_info(b'\x97')


def test_captured_packets():
    p = t.ScanParser()
    assert p.feed(b'\x07\x55' + START + NEXT[:50]) == [] and p.feed(NEXT[50:]) == []
    assert (p.packets, p.checksum_errors) == (2, 0)
    turn = p.turn
    assert len(turn) == 41 and turn.freq == 9.2
    assert turn.angles[0] == pytest.approx(75 / 64)                 # FSA 0x0097
    assert turn.angles[1] == pytest.approx(2.0)                     # FSA 0x0101
    assert turn.angles[-1] == pytest.approx(2206 / 64)              # LSA 0x113D
    assert (turn.intens[1], turn.dists[1], turn.flags[1]) == (7, 0x0564 / 4000, 0)     # 07 64 05 (after CS 21 7B)
    assert all(0 <= d < 12 for d in turn.dists) and turn.valid > 20


def made_turn(freq, points, first=0.5, packets=8):     # up to 80 points a packet
    """A turn of made-up packets: points (distance, intensity, flag) evenly over 360 deg."""
    per = len(points) // packets
    out = b''
    for k in range(packets):
        chunk = points[k * per:(k + 1) * per]
        a0 = first + 360.0 * k / packets
        a1 = a0 + 360.0 / packets * (len(chunk) - 1) / len(chunk)
        out += t.packet(False, 0, a0 % 360, a1 % 360, chunk)
    return t.packet(True, freq, first, first, [(0, 0, 0)]) + out


def test_made_up_turns_and_bad_bytes():
    pts = [(1.0 + i / 1000, i % 256, t.FLAG_GLASS if i == 5 else 0) for i in range(400)]
    data = made_turn(10.0, pts) + b'\xaa\x55\x00junk' + made_turn(10.0, pts) + made_turn(9.9, pts)
    bad = bytearray(made_turn(10.0, pts))
    bad[40] ^= 0xFF                                     # a damaged packet is dropped, not misread
    p = t.ScanParser()
    turns = p.feed(data) + p.feed(bytes(bad))
    assert len(turns) == 3 and p.checksum_errors == 1
    assert [len(x) for x in turns] == [401, 401, 401] and turns[2].freq == 9.9
    assert turns[0].dists[1] == pytest.approx(1.0, abs=3e-4) and turns[0].flags.count(t.FLAG_GLASS) == 1
    assert turns[0].intens[1:4] == [0, 1, 2]
    assert all(b >= a for a, b in zip(turns[0].angles[1:], turns[0].angles[2:]))


def test_angles():
    assert [t.ros_angle(a) for a in (0, 90, 180, 270, 359)] == [180, 90, 0, -90, -179]
    for a in (-179.5, -90, 0, 45, 180):
        assert t.ros_angle(t.raw_angle(a)) == pytest.approx(a)
    assert t.wrap180(190) == -170 and t.wrap180(-190) == 170
    assert abs(t.circular_mean([179, -179])) == pytest.approx(180)


def turn_with_near(ros_ranges, n=720, near=0.08):
    turn = t.Turn(t=0.0, freq=10.0)
    for i in range(n):
        raw = 360.0 * i / n
        ros = t.ros_angle(raw)
        close = any(a <= ros <= b for a, b in ros_ranges)
        turn.angles.append(raw)
        turn.dists.append(near if close else 2.0)
        turn.intens.append(100)
        turn.flags.append(0)
    return turn


def test_blocked_ranges():
    turns = [turn_with_near([(30, 34.9), (-60, -55)]) for _ in range(9)] + [turn_with_near([])]
    r = t.blocked_ranges(turns, near=0.2, share=0.8, margin=1.0)
    assert r == [(-61.0, -53.0), (29.0, 36.0)]          # whole 1-deg bins: -55 is in -55..-54
    assert t.ignore_string(r) == '-61,-53,29,36'
    assert t.parse_ignore('-61,-53, 29,36') == r
    assert t.blocked_ranges(turns, share=0.95) == []                 # in 9 of 10 turns only
    # across +-180: two ranges; neighbours made to overlap by the margin: one
    r = t.blocked_ranges([turn_with_near([(175, 180), (-180, -176), (100, 104), (106.2, 110)])] * 3, margin=1.5)
    assert r == [(-180.0, -173.5), (98.5, 112.5), (173.5, 180.0)]
    with pytest.raises(ValueError):
        t.parse_ignore('1,2,3')


def test_mounting():
    # upright, the front at +30 deg in its scan: yaw -30 deg; left then at +120 (+90)
    assert t.mount_rpy('lidar_up', 30.0) == f'0 0 {math.radians(-30):.4f}'
    assert t.turn_check('lidar_up', 30.0, 120.0)[2]
    assert not t.turn_check('lidar_up', 30.0, -60.0)[2]                 # mirrored
    # turned over (rpy pi 0 yaw): the front at +30 needs yaw +30; left at -60 (-90)
    assert t.mount_rpy('lidar_down', 30.0) == f'3.14159265 0 {math.radians(30):.4f}'
    assert t.turn_check('lidar_down', 30.0, -60.0) == (-90.0, -90.0, True)


def test_config_file(tmp_path):
    src = os.path.join(t.CONFIG_DIR, 'lidar_up.yaml')
    path = str(tmp_path / 'lidar_up.yaml')
    shutil.copy(src, path)
    assert t.read_config(path) == {'frequency': 10.0, 'ignore_array': ''}
    t.write_config(path, frequency=8.5)
    t.write_config(path, ignore='-61,-54,29,36')
    assert t.read_config(path) == {'frequency': 8.5, 'ignore_array': '-61,-54,29,36'}
    with open(src) as a, open(path) as b:              # only the two values changed: comments kept
        changed = [(x, y) for x, y in zip(a.read().split('\n'), b.read().split('\n')) if x != y]
    assert len(changed) == 2 and all('#' in y for _, y in changed)
    assert t.config_path('lidar_down').endswith(os.path.join('config', 'lidar_down.yaml'))
