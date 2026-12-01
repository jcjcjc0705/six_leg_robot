"""robot_image/hardware/sensors/ublox_max_m10s/tools/ublox.py: UBX and NMEA from a GPS's UART."""
import math
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'robot_image', 'hardware',
                                'sensors', 'ublox_max_m10s', 'tools'))
import ublox  # noqa: E402

GGA = '$GNGGA,,,,,,0,00,99.99,,,,,,*56'


def nmea(body):
    x = 0
    for ch in body:
        x ^= ord(ch)
    return f'${body}*{x:02X}'


def nav_pvt_frame(fix_type=3, flags=0x01):
    payload = struct.pack('<IHBBBBBBIiBBBBiiiiIIiiiiiIIH', 1000, 2026, 12, 1, 12, 0, 0, 0x07, 50, 0, fix_type, flags,
                          0, 9, 1215000000, 250000000, 50000, 30000, 2000, 3000, 0, 0, 0, 0, 0, 100, 0, 150)
    return ublox.ubx(0x01, 0x07, payload.ljust(92, b'\0'))


def test_parser_splits_ubx_and_nmea_and_counts_bad_ones():
    line = nmea('GNRMC,,V,,,,,,,,,,N') + '\r\n'
    bad_line = line.replace('V', 'A', 1)
    frame = nav_pvt_frame()
    broken = bytearray(frame)
    broken[-1] ^= 0xFF
    data = b'\x00junk' + line.encode() + frame + bytes(broken) + bad_line.encode() + line.encode()
    p = ublox.Parser()
    out = p.feed(data[:37]) + p.feed(data[37:])
    assert [k for k, _, _ in out] == ['nmea', 'ubx', 'nmea']
    assert out[1][1] == frame and p.ubx_bad == 1 and p.nmea_bad == 1
    assert [t for _, _, t in out] == [None] * 3                     # no times given


def test_parser_times_each_item_by_its_first_byte():
    frame, line = nav_pvt_frame(), (nmea('GNRMC,,V,,,,,,,,,,N') + '\r\n').encode()
    p = ublox.Parser()
    # 5 junk bytes, the frame split over two packets of a board (100 us a byte), then a gap, then a line
    a, b = b'junk!' + frame[:40], frame[40:]
    out = p.feed(a, 10_000, 100) + p.feed(b, 10_000 + 100 * len(a), 100) + p.feed(line, 50_000, 100)
    assert [(k, t) for k, _, t in out] == [('ubx', 10_500), ('nmea', 50_000)]
    assert len(p.buf) == 0 and not p.segs


def test_nav_pvt_nav_sat_mon_ver():
    pvt = ublox.nav_pvt(nav_pvt_frame())
    assert pvt['num_sv'] == 9 and pvt['fix_ok'] and math.isclose(pvt['lat'], 25.0)
    sats = [(0, 5, 41, 60, 120, 0, 0x0F), (2, 11, 0, -5, 300, 0, 0x01)]
    payload = struct.pack('<IBBH', 1000, 1, len(sats), 0) + b''.join(struct.pack('<BBBbhhI', *s) for s in sats)
    out = ublox.nav_sat(ublox.ubx(0x01, 0x35, payload))
    assert [(s['gnss'], s['sv'], s['cno'], s['used']) for s in out] == [('GPS', 5, 41, True), ('Galileo', 11, 0, False)]
    ver = ublox.ubx(0x0A, 0x04, b'ROM SPG 5.10 (7b202e)'.ljust(30, b'\0') + b'000A0000'.ljust(10, b'\0') +
                    b'PROTVER=34.10'.ljust(30, b'\0'))
    assert ublox.mon_ver(ver) == 'ROM SPG 5.10 (7b202e), hw 000A0000, PROTVER=34.10'
    assert ublox.nav_pvt(ver) is None and ublox.nav_sat(ver) is None and ublox.mon_ver(nav_pvt_frame()) is None


def test_restart_and_nmea_checksum():
    cold = ublox.gps_restart('cold')
    assert cold[2:4] == b'\x06\x04' and cold[6:10] == bytes([0xFF, 0xFF, 0x02, 0x00])     # GNSS only
    assert ublox.nmea_ok(GGA) and not ublox.nmea_ok(GGA.replace('99', '98', 1)) and not ublox.nmea_ok('$GN*0')


def test_config_frame_is_the_set_up_the_board_used_to_send():
    f = ublox.config_frame(200)
    assert f[:6] == b'\xb5\x62\x06\x8a' + struct.pack('<H', 4 + 5 + 5 + 5 + 6 + 6)
    keys = [(0x10740001, 1, 1), (0x10740002, 0, 1), (0x20910007, 1, 1), (0x30210001, 200, 2), (0x30210002, 1, 2)]
    assert f[6:-2] == bytes([0, 1, 0, 0]) + b''.join(struct.pack('<I', k) + v.to_bytes(n, 'little') for k, v, n in keys)
    assert ublox.ubx(f[2], f[3], f[6:-2]) == f                       # its checksum


def test_nav_pvt_to_navsat():
    f = ublox.navsat(ublox.nav_pvt(nav_pvt_frame()))
    assert f['status'] == 0 and f['position_covariance_type'] == 2
    assert math.isclose(f['latitude'], 25.0) and math.isclose(f['longitude'], 121.5)
    assert math.isclose(f['altitude'], 50.0)
    assert [round(v, 6) for v in f['position_covariance']] == [4.0, 0, 0, 0, 4.0, 0, 0, 0, 9.0]
    assert math.isnan(ublox.navsat(ublox.nav_pvt(nav_pvt_frame(fix_type=2)))['altitude'])     # 2D: no height
    for frame in (nav_pvt_frame(flags=0), nav_pvt_frame(fix_type=0), nav_pvt_frame(fix_type=5)):
        f = ublox.navsat(ublox.nav_pvt(frame))
        assert f['status'] == -1 and math.isnan(f['latitude'])


def test_a_gps_on_a_board_gets_its_uarts_bytes_and_writes_to_it():
    hub = ublox.hub_module()
    assert hub is not None and hub.PROTOCOL == 3                     # boards/mega_hub beside sensors/

    class Port:
        written = b''

        def write(self, data):
            Port.written += data
    link = hub.Link()
    link._serial = Port()
    gps = ublox.HubGps(link, 3, 9600)
    assert link.uarts == {3: 9600} and Port.written == hub.uart_set(3, 9600)
    frame = nav_pvt_frame()
    for fn in link._uart_fns[3]:                # as the reader thread hands it out, in two packets
        fn(frame[:30], 0, 5.0)
        fn(frame[30:], 0, 5.0)
    assert gps.pvt()[0] == 5.0 and gps.pvt()[1]['num_sv'] == 9
    gps.send(ublox.ubx(*ublox.MON_VER))
    assert Port.written.endswith(hub.command(hub.CMD_UART_WRITE, 3, ublox.ubx(*ublox.MON_VER)))
    gps.close()
    assert not link._uart_fns[3]
