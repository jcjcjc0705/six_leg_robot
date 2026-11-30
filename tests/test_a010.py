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


# AT+COEFF? as a SEN0581 answered it (2026-11-30, tof_down_left)
COEFF = ('+COEFF=1\r\nOK\r\n{\r\n"mode": 0\r\n,"fx": 19660800\r\n,"fy": 19660800\r\n,"u0": 13015449\r\n,'
         '"v0": 13500416\r\n,"k1": 0\r\n,"k2": 0\r\n,"k3": 0\r\n,"k4_p1": 0\r\n,"k5_p2": 0\r\n,"skew": 0\r\n}')


def test_lens():
    lens = t.parse_coeff(COEFF)
    assert (lens.fx, lens.fy, lens.cy) == (75.0, 75.0, 51.5) and lens.cx == pytest.approx(49.65, abs=1e-4)
    assert lens.raw['k1'] == 0 and t.parse_coeff('+COEFF=1\r\nOK\r\n{') is None
    assert t.intrinsics(100, 100, lens) == pytest.approx((75.0, 75.0, lens.cx, 51.5))
    fx, fy, cx, cy = t.intrinsics(50, 50, lens)                       # 2x2 binning: half the pixels
    assert (fx, fy) == (37.5, 37.5) and cy == pytest.approx((51.5 + 0.5) / 2 - 0.5)


def test_colours_and_counts():
    rgb = t.colour_lut(t.lut(0), 0.2, 2.5)
    assert rgb[0] == rgb[255] == (0, 0, 0)                            # no distance: black
    near, far = rgb[t.lut(0).index(next(m for m in t.lut(0) if m and m > 0.2))], rgb[254]
    assert near[0] > near[2] and far[2] > far[0]                     # near red, far blue
    assert t.lost_frames([4094, 4095, 0, 3, 3, 4]) == 2               # wraps at 4096; a repeat loses none
    assert t.max_fps(1) == pytest.approx(14.97, abs=0.01) and t.max_fps(4) > 19


def test_config(tmp_path):
    src = os.path.join(os.path.dirname(t.CONFIG_PATH), 'a010.yaml')
    path = str(tmp_path / 'a010.yaml')
    with open(src) as f:
        text = f.read()
    with open(path, 'w') as f:
        f.write(text)
    assert t.read_config(path) == {'binn': 1, 'fps': 10, 'unit': 0, 'lcd': False, 'point_cloud': True,
                                   'color_range': [0.2, 2.5]}
    t.write_config(path, fps=8, lcd=True, color_range=[0.3, 2.0])
    cfg = t.read_config(path)
    assert (cfg['fps'], cfg['lcd'], cfg['color_range']) == (8, True, [0.3, 2.0])
    with open(path) as f:
        after = f.read()
    assert after.count('#') == text.count('#')                        # the comments stay
    with pytest.raises(t.ToFError):
        t.write_config(path, binning=2)


def test_wall_fit():
    np = pytest.importorskip('numpy')
    lens = t.parse_coeff(COEFF)
    fx, fy, cx, cy = t.intrinsics(100, 100, lens)
    v, u = np.mgrid[0:100, 0:100]
    rx, ry = (u - cx) / fx, (v - cy) / fy
    # a wall 1 m away, tilted 10 deg about y: n . p = 1 with n = (sin 10, 0, cos 10)
    n = np.array([np.sin(np.radians(10)), 0.0, np.cos(np.radians(10))])
    z = 1.0 / (n[0] * rx + n[2])
    rng = np.random.default_rng(0)
    z_depth = z + rng.normal(0, 0.002, z.shape)
    z_depth[:5] = np.nan                                              # no distance
    z_depth[50, 50] = 3.0                                             # one off the wall: dropped
    fit = t.wall_fit(z_depth, lens, 'z')
    assert fit.rms_mm == pytest.approx(2.0, abs=0.3) and fit.distance_m == pytest.approx(1.0, abs=0.002)
    assert fit.tilt_deg == pytest.approx(10.0, abs=0.2) and fit.points < 95 * 100
    assert t.wall_fit(z_depth, lens, 'ray').rms_mm > 5 * fit.rms_mm   # the wrong reading bends the wall
    ray = z * np.sqrt(1 + rx ** 2 + ry ** 2)                         # a module that gives the distance along the ray
    assert t.wall_fit(ray, lens, 'ray').rms_mm < 0.01 < t.wall_fit(ray, lens, 'z').rms_mm
    assert t.wall_fit(np.full((10, 10), np.nan), lens) is None


def test_median_depth():
    pytest.importorskip('numpy')
    frames = [t.FrameParser().feed(t.frame_bytes(i, 2, 2, bytes(px)))[0]
              for i, px in enumerate(([51, 0, 102, 9], [51, 0, 102, 0], [102, 0, 102, 0]))]
    depth, n = t.median_depth(frames, 0)
    assert n == 3 and depth[0, 0] == pytest.approx(0.1) and depth[1, 0] == pytest.approx(0.4)
    assert all(x != x for x in (depth[0, 1], depth[1, 1]))            # in fewer than half the frames: none


def test_new_frames():
    # sent as the module does at FPS 10: about 15 a second, the latest again when there's no new one
    sent = [t.FrameParser().feed(t.frame_bytes(i, 2, 2, bytes([50, 60, 70, k])))[0]
            for k, i in enumerate([44, 44, 45, 46, 46, 47, 48, 48])]
    assert [f.frame_id for f in t.new_frames(sent)] == [44, 45, 46, 47, 48]
    assert [f.frame_id for f in t.new_frames(sent[2:], last_id=44)] == [45, 46, 47, 48]
    assert t.new_frames(sent[1:2], last_id=44) == []
    tof = t.A010()
    now = t.time.monotonic()
    for k, f in enumerate(sent):
        f.t = now - 0.5 + k * 0.0667
        tof.frames.append(f)
    assert tof.rate(new_only=False) == pytest.approx(15.0, rel=0.01)
    assert tof.rate() == pytest.approx(4 / (0.0667 * 6), rel=0.01)       # 44 at 0, 48 at the 7th


class FakePort:
    """A module mid-stream: what it answers comes after the tail of a frame the port opened in."""

    def __init__(self, answers, before=b''):
        self.answers, self.before, self.out, self.is_open = answers, before, bytearray(), True
        self.lock = t.threading.Lock()

    @property
    def in_waiting(self):
        return len(self.out)

    def write(self, data):
        with self.lock:
            self.out += self.before + self.answers[data.decode().strip()]
            self.before = b''

    def read(self, n):
        t.time.sleep(0.005)
        with self.lock:
            chunk, self.out[:] = bytes(self.out[:n]), self.out[n:]
        return chunk

    def close(self):
        self.is_open = False


def test_answers_among_pixels():
    tail = bytes(range(40, 120)) * 3 + b'xOKy' + bytes([200, 13, 9])     # printable pixels, an "OK" in them
    port = FakePort({'AT+DISP?': b'+DISP=3\r\nOK\r\n', 'AT+DISP=1': b'OK\r\n', 'AT+COEFF?': COEFF.encode() + b'\r\n'},
                    before=tail)
    tof = t.A010()
    tof.ser = port
    tof._thread = t.threading.Thread(target=tof._reader, daemon=True)
    tof._thread.start()
    try:
        assert tof.get('DISP') == 3                                  # not the "OK" among the pixels
        port.answers['AT+DISP?'] = b'+DISP=1\r\nOK\r\n'
        assert tof.usb_output(False) == 1
        assert tof.lens().cx == pytest.approx(49.65, abs=1e-4)
        port.answers['AT+DISP?'] = b'OK\r\n'                         # no value: an error, not 0
        with pytest.raises(t.ToFError):
            tof.get('DISP')
    finally:
        tof.close()


def test_the_modules_own_messages():
    # as tof_up_left answered on 2026-11-30 while sending frames: its own lines are not answers
    head = b'ERROR: Head[00 00] is missmatch\r\n'
    port = FakePort({'AT+DISP=2': b'Dragonfly ISP start tranfer\r\nDragonfly start data monitor\r\n' + head + b'OK\r\n',
                     'AT+DISP?': head + b'+DISP=2\r\n' + head + b'OK\r\n', 'AT+FPS=99': head + b'ERROR\r\n'})
    tof = t.A010()
    tof.ser = port
    tof._thread = t.threading.Thread(target=tof._reader, daemon=True)
    tof._thread.start()
    try:
        assert tof.set('DISP', 2) == 2
        with pytest.raises(t.ToFError):
            tof.set('FPS', 99)                                       # a real ERROR still is one
    finally:
        tof.close()
