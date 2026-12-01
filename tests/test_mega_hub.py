"""robot_image/hardware/sensors/mega_hub/tools/hub.py: the Arduino Mega's packets, and the helpers
mega_hub_node.py uses (IR distance, the Mega's clock on the host's, NavSatFix's fields)."""
import math
import os
import random
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware', 'sensors', 'mega_hub',
                                'tools'))
import hub  # noqa: E402

SCALE, EXPONENT = 0.6037, 1.16      # mega_hub.yaml's data-sheet curve


def packet(ptype, source, seq, t_us, payload):
    body = struct.pack('<BBHQH', ptype, source, seq, t_us, len(payload)) + payload
    return hub.SYNC + body + struct.pack('<H', hub.crc16(body))


def test_crc16_is_ccitt_false():
    assert hub.crc16(b'123456789') == 0x29B1        # the CRC-16/CCITT-FALSE check value, as the firmware's


def test_reader_skips_noise_and_bad_crc_across_reads():
    good = packet(hub.IR, hub.IR_SOURCE, 7, 123456, struct.pack('<B6H', 3, 0, 1, 250, 2400, 4999, 5000))
    bad = bytearray(good)
    bad[-1] ^= 0xFF
    r = hub.Reader()
    out = r.feed(b'\x00\xaa' + bytes(bad) + good[:10]) + r.feed(good[10:])
    assert len(out) == 1 and r.crc_errors == 1
    p = out[0]
    assert (p.type, p.source, p.seq, p.t_us) == (hub.IR, hub.IR_SOURCE, 7, 123456)
    assert hub.ir(p.payload) == {'seq': 3, 'volts': [0.0, 0.001, 0.25, 2.4, 4.999, 5.0]}      # sent in mV


def test_command():
    c = hub.command(hub.CMD_VERSION, hub.BOARD)
    assert c[:6] == hub.SYNC + bytes([0x81, 0xFF, 0, 0])
    assert struct.unpack('<H', c[6:])[0] == hub.crc16(c[2:6])


def test_ir_range():
    assert math.isclose(hub.ir_range(2.5, SCALE, EXPONENT, 0.2, 1.5), SCALE * 2.5 ** -EXPONENT)
    assert 0.20 < hub.ir_range(2.5, SCALE, EXPONENT, 0.2, 1.5) < 0.22         # the data sheet: 20 cm at 2.5 V
    assert hub.ir_range(0.2, SCALE, EXPONENT, 0.2, 1.5) == math.inf           # past 150 cm: nothing there
    assert hub.ir_range(0.0, SCALE, EXPONENT, 0.2, 1.5) == math.inf
    assert hub.ir_range(4.0, SCALE, EXPONENT, 0.2, 1.5) == -math.inf          # under 20 cm


def test_clock_offset_follows_drift_and_ignores_late_gps():
    rng = random.Random(1)
    c = hub.ClockOffset()
    ahead, drift = 1000 * 10**9, 0.0065         # the host 1000 s ahead; the board 0.65 % slow (PN54's Mega)

    def host(board_us):
        return ahead + int(board_us * 1000 * (1 + drift))
    for k in range(4000):                       # 40 s of IR packets at 100 Hz, 1-4 ms on the way
        board_us = 1_000_000 + 10_000 * k
        c.add(host(board_us) + rng.randint(1_000_000, 4_000_000), board_us)
        if k % 20 == 0:                         # a GPS packet every 0.2 s, stamped with its first byte, 28 ms back
            c.add(host(board_us) + 2_000_000, board_us - 28_000)
    t = 1_000_000 + 10_000 * 3999
    for board_us in (t, t - 28_000):            # within 0.3 ms of the least delay
        assert abs(c.host_ns(board_us) - (host(board_us) + 1_000_000)) < 300_000


def test_clock_offset_starts_over_when_the_board_restarts():
    c = hub.ClockOffset()
    for k in range(300):
        c.add(10**12 + k * 10**7, 5_000_000 + k * 10_000)
    c.add(7 * 10**9, 1000)                      # its time back by 8 s: it restarted
    assert c.host_ns(1000) == 7 * 10**9


def nav_pvt_frame(fix_type=3, flags=0x01, lat=250000000, lon=1215000000, height=50000, h_acc=2000, v_acc=3000):
    payload = struct.pack('<IHBBBBBBIiBBBBiiiiIIiiiiiIIH', 1000, 2026, 12, 1, 12, 0, 0, 0x07, 50, 0, fix_type, flags,
                          0, 9, lon, lat, height, 30000, h_acc, v_acc, 0, 0, 0, 0, 0, 100, 0, 150)
    return hub.ubx(0x01, 0x07, payload.ljust(92, b'\0'))


def test_nav_pvt_to_navsat():
    pvt = hub.nav_pvt(nav_pvt_frame())
    assert pvt['num_sv'] == 9 and pvt['fix_ok']
    f = hub.navsat(pvt)
    assert f['status'] == 0 and f['position_covariance_type'] == 2
    assert math.isclose(f['latitude'], 25.0) and math.isclose(f['longitude'], 121.5) and math.isclose(f['altitude'], 50.0)
    assert [round(v, 6) for v in f['position_covariance']] == [4.0, 0, 0, 0, 4.0, 0, 0, 0, 9.0]
    assert math.isnan(hub.navsat(hub.nav_pvt(nav_pvt_frame(fix_type=2)))['altitude'])     # 2D: no height
    for frame in (nav_pvt_frame(flags=0), nav_pvt_frame(fix_type=0), nav_pvt_frame(fix_type=5)):
        f = hub.navsat(hub.nav_pvt(frame))
        assert f['status'] == -1 and math.isnan(f['latitude'])
    assert hub.nav_pvt(hub.ubx(0x0A, 0x04, b'')) is None          # not NAV-PVT

