"""robot_image/hardware/sensors/cmp10a_imu_hardware/tools/cmp10a.py without the module: decoding bytes
captured from it, the command bytes, and register / baud handling against a fake port."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'sensors',
                                'cmp10a_imu_hardware', 'tools'))
import cmp10a as c  # noqa: E402

# Two output sets from the CMP10A (2026-11-27, still, 230400 baud, RSW 0x020E), as in test_protocol.cpp.
CAPTURE = bytes.fromhex(
    '5551020003000308ef09ae55520000000000000100a855537700dbffd50e08472b5559e17d0600e8ff2b173b'
    '5551030000000508ee09ad55520000000000000100a855537700dbffd50e08472b5559e17d0600e8ff2b173b')


def test_frames_and_decode():
    buf, errors = bytearray(CAPTURE), [0]
    got = c.frames(buf, errors)
    assert [k for k, _ in got] == [0x51, 0x52, 0x53, 0x59] * 2
    assert not buf and errors == [0]
    acc = c.decode(*got[0])
    assert acc[2] == pytest.approx(2051 / 2048 * c.G) and acc[3] == pytest.approx(25.43)
    w, x, y, z = c.decode(*got[3])
    assert w == pytest.approx(0.98343, abs=1e-4) and z == pytest.approx(0.18100, abs=1e-4)
    assert c.decode(0x53, got[2][1])[2] == pytest.approx(3797 * 180 / 32768)


def test_frames_split_and_noise():
    data = bytearray(b'\x00\x55\x12' + CAPTURE)
    data[3 + 11 + 5] ^= 0xFF                      # corrupt the first gyro packet
    buf, errors, kinds = bytearray(), [0], []
    for i in range(0, len(data), 7):
        buf += data[i:i + 7]
        kinds += [k for k, _ in c.frames(buf, errors)]
    assert kinds == [0x51, 0x53, 0x59, 0x51, 0x52, 0x53, 0x59]
    assert errors[0] >= 1


def test_commands():
    assert c.command(0x27, 0x24) == bytes.fromhex('ffaa272400')
    assert c.command(0x02, 0x020E) == bytes.fromhex('ffaa020e02')
    assert c.command(0x05, -3) == bytes.fromhex('ffaa05fdff')
    assert c.UNLOCK == bytes.fromhex('ffaa6988b5')


def test_register_table():
    addrs = [r.addr for r in c.REGISTERS]
    assert len(addrs) == len(set(addrs))
    writable = {r.name for r in c.REGISTERS if r.rw == 'RW'}
    assert {'RSW', 'RRATE', 'BAUD', 'BANDWIDTH', 'AXIS6', 'GYROCALITHR'} <= writable
    assert 'VERSION' not in writable and 'GYRORANGE' not in writable
    assert c.REG[0x02].show(0x020E) == 'acceleration, angular velocity, angle, quaternion'
    assert c.REG[0x03].show(0x0B) == '200 Hz' and c.REG[0x04].show(7) == '230400'
    assert c.REG[0x40].show(2542) == '25.42 °C'
    assert ''.join(c.REG[0x7F + i].show(v) for i, v in
                   enumerate([0x5457, 0x3134, 0x3030, 0x3132, 0x3932, 0x3930])) == 'WT4100212909'
    for reg, value in c.ROBOT_SETTINGS.items():
        assert c.REG[reg].rw == 'RW' and c.REG[reg].show(value) != '?'


class FakePort:
    """Records writes; answers register reads from a table; delivers frames while the caller waits,
    if its baud rate is one the module talks at."""

    def __init__(self, imu, regs, alive_at=(230400,)):
        self.imu, self.regs, self.alive_at = imu, regs, alive_at
        self.written, self.is_open, self._baud = [], True, 230400

    def write(self, data):
        self.written.append(bytes(data))
        if data[:3] == b'\xff\xaa\x27':
            self.imu._replies.put(tuple(self.regs.get(data[3] + i, 0) for i in range(4)))

    def flush(self):
        pass

    @property
    def baudrate(self):
        return self._baud

    @baudrate.setter
    def baudrate(self, value):
        self._baud = value

    def wait(self, seconds):
        if self._baud in self.alive_at:
            self.imu.frames_total += int(seconds * 800)


@pytest.fixture
def imu(monkeypatch):
    m = c.Cmp10a()
    monkeypatch.setattr(c.time, 'sleep', lambda s: m.ser.wait(s) if isinstance(m.ser, FakePort) else None)
    m.port, m.baud = '/dev/fake', 9600
    return m


def test_read_write_save(imu):
    imu.ser = FakePort(imu, {0x02: 0x020E, 0x03: 0x0B, 0x04: 0x07, 0x05: 0xFFFD, 0x24: 1})
    assert imu.read([0x02, 0x03, 0x05, 0x24]) == {0x02: 0x020E, 0x03: 0x0B, 0x05: 0xFFFD, 0x24: 1}
    assert imu.ser.written == [c.command(0x27, 0x02), c.command(0x27, 0x24)]   # two blocks of four
    imu.ser.written.clear()
    imu.write(0x1F, 0x01)
    imu.save()
    assert imu.ser.written == [c.UNLOCK, bytes.fromhex('ffaa1f0100'), c.UNLOCK, bytes.fromhex('ffaa000000')]
    with pytest.raises(c.ImuError):
        imu.write(c.REG_BAUD, 0x07)


def test_set_baud(imu):
    imu.ser = FakePort(imu, {}, alive_at=(230400,))
    imu.set_baud(230400)
    assert imu.baud == 230400 and imu.ser.baudrate == 230400
    assert imu.ser.written == [c.UNLOCK, bytes.fromhex('ffaa040700')]
    imu.ser = FakePort(imu, {}, alive_at=())     # nothing at the new rate: back to the old one
    imu.ser._baud = imu.baud = 230400
    with pytest.raises(c.ImuError):
        imu.set_baud(460800)
    assert imu.baud == 230400 and imu.ser.baudrate == 230400


def test_calibrate_sequence(imu):
    imu.ser = FakePort(imu, {})
    imu.calibrate(c.CAL_ACCEL, 3.0)
    assert imu.ser.written == [c.UNLOCK, bytes.fromhex('ffaa010100'), c.UNLOCK, bytes.fromhex('ffaa010000')]


def test_stats(imu):
    for i in range(200):
        imu.history[0x52].append((100.0 + i * 0.005, (0.0, 0.0, 0.0)))
        imu.history[0x51].append((100.0 + i * 0.005, (0.1 * (i % 2), 0.0, 9.8, 25.0)))
    s = imu.stats(0x52, 0.5)
    assert s.n == 101 and s.zero == 1.0
    a = imu.stats(0x51, 0.995)
    assert a.mean[2] == pytest.approx(9.8) and a.std[0] == pytest.approx(0.05)
    assert c.tilt_deg([0.0, 0.0, 9.8]) == 0.0
    assert c.tilt_deg([9.8, 0.0, 9.8]) == pytest.approx(45.0)
