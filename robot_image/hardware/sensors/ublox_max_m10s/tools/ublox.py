"""u-blox MAX-M10S over its UART (UBX and NMEA), for gps_ui.py: its frames, and the two ways to reach a GPS.

  DirectGps   its UART on any 3.3 V USB serial adapter (CP2102, CH340, FTDI, or a board that only passes the
              bytes through); the baud is found by listening (38400 from the factory). It sends NMEA from the
              factory, so NAV-PVT is asked for (polled) while it doesn't come by itself: nothing is set on it.
  HubGps      one GPS on a sensor hub board: mega_hub's protocol, which the Arduino Mega's firmware speaks (or
              another board's). Needs mega_hub/tools/hub.py beside this package (hub_module()); one hub.Link
              serves both of its GPS.
Both: is_open, error, send(UBX frame), pvt() -> (host time, nav_pvt()), latest((class, id)) -> (host time,
frame), pvt_rate(), nmea_rate(). No Qt.
"""
import collections
import glob
import importlib.util
import os
import struct
import threading
import time
from typing import Optional

FIX_TYPES = ['no fix', 'dead reckoning', '2D', '3D', 'GNSS + dead reckoning', 'time only']
GNSS = {0: 'GPS', 1: 'SBAS', 2: 'Galileo', 3: 'BeiDou', 5: 'QZSS', 6: 'GLONASS'}
NAV_PVT, NAV_SAT, MON_VER = (0x01, 0x07), (0x01, 0x35), (0x0A, 0x04)
STARTS = {'hot': 0x0000, 'warm': 0x0001, 'cold': 0xFFFF}   # UBX-CFG-RST navBbrMask: what it forgets
BAUDS = [38400, 9600, 115200, 230400]                       # tried in this order
LISTEN = 1.5            # s at each baud
POLL_PVT = 0.5          # s between NAV-PVT polls while it doesn't send them by itself
UBX_MAX = 2048


def ubx(cls: int, msg_id: int, payload: bytes = b'') -> bytes:
    body = bytes([cls, msg_id]) + struct.pack('<H', len(payload)) + payload
    a = b = 0
    for x in body:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b'\xb5\x62' + body + bytes([a, b])


def gps_restart(kind: str) -> bytes:
    """UBX-CFG-RST: a hot, warm or cold start, GNSS only (its settings in RAM stay)."""
    return ubx(0x06, 0x04, struct.pack('<HBB', STARTS[kind], 0x02, 0))


def nav_pvt(frame: bytes) -> Optional[dict]:
    """A UBX frame -> NAV-PVT's main fields, or None for another message."""
    if len(frame) < 8 + 92 or tuple(frame[2:4]) != NAV_PVT:
        return None
    (itow, year, month, day, hour, minute, sec, valid, t_acc, nano, fix_type, flags, _flags2, num_sv,
     lon, lat, height, h_msl, h_acc, v_acc, vel_n, vel_e, vel_d, g_speed, head_mot, s_acc, _head_acc,
     p_dop) = struct.unpack_from('<IHBBBBBBIiBBBBiiiiIIiiiiiIIH', frame, 6)
    return dict(itow_ms=itow, utc=(year, month, day, hour, minute, sec), valid=valid, fix_type=fix_type,
                fix_ok=bool(flags & 1), num_sv=num_sv, lat=lat * 1e-7, lon=lon * 1e-7, height_m=height / 1e3,
                h_msl_m=h_msl / 1e3, h_acc_m=h_acc / 1e3, v_acc_m=v_acc / 1e3,
                vel_ned=(vel_n / 1e3, vel_e / 1e3, vel_d / 1e3), ground_speed=g_speed / 1e3,
                head_mot_deg=head_mot * 1e-5, speed_acc=s_acc / 1e3, p_dop=p_dop * 0.01)


def nav_sat(frame: bytes) -> Optional[list]:
    """A UBX frame -> NAV-SAT's satellites [dict(gnss, sv, cno dBHz, elev deg, azim deg, used, quality)], or None."""
    if len(frame) < 16 or tuple(frame[2:4]) != NAV_SAT:
        return None
    out = []
    for i in range(frame[6 + 5]):
        o = 6 + 8 + 12 * i
        if o + 12 > len(frame) - 2:
            break
        gnss, sv, cno, elev, azim, _residual, flags = struct.unpack_from('<BBBbhhI', frame, o)
        out.append(dict(gnss=GNSS.get(gnss, str(gnss)), sv=sv, cno=cno, elev=elev, azim=azim,
                        used=bool(flags & 0x08), quality=flags & 0x07))
    return out


def mon_ver(frame: bytes) -> Optional[str]:
    """A UBX frame -> MON-VER's software version, hardware version and extensions in one line, or None."""
    if len(frame) < 8 + 40 or tuple(frame[2:4]) != MON_VER:
        return None
    text = lambda b: b.split(bytes(1))[0].decode(errors='replace')
    parts = [text(frame[6:36]), 'hw ' + text(frame[36:46])]
    parts += [text(frame[46 + 30 * i:76 + 30 * i]) for i in range((len(frame) - 48) // 30)]
    return ', '.join(p for p in parts if p)


class Parser:
    """Bytes in -> ('ubx', frame) and ('nmea', sentence) out, each with a good checksum; bad ones are counted."""

    def __init__(self):
        self.buf = bytearray()
        self.ubx_bad = self.nmea_bad = 0

    def feed(self, data: bytes) -> list:
        self.buf += data
        out = []
        while True:
            starts = [i for i in (self.buf.find(b'\xb5\x62'), self.buf.find(b'$')) if i >= 0]
            if not starts:
                del self.buf[:max(0, len(self.buf) - 1)]        # keep a last 0xB5
                return out
            del self.buf[:min(starts)]
            if self.buf[0] == 0xB5:
                if len(self.buf) < 6:
                    return out
                n = self.buf[4] | self.buf[5] << 8
                if n > UBX_MAX:
                    self.ubx_bad += 1
                    del self.buf[:1]
                    continue
                if len(self.buf) < 8 + n:
                    return out
                frame = bytes(self.buf[:8 + n])
                if ubx(frame[2], frame[3], frame[6:6 + n]) == frame:
                    out.append(('ubx', frame))
                    del self.buf[:8 + n]
                else:
                    self.ubx_bad += 1
                    del self.buf[:1]
            else:
                j = self.buf.find(b'\n')
                if j < 0:
                    if len(self.buf) > 200:                     # no line end: not a sentence
                        del self.buf[:1]
                        continue
                    return out
                line = bytes(self.buf[:j]).rstrip(b'\r').decode(errors='replace')
                del self.buf[:j + 1]
                if nmea_ok(line):
                    out.append(('nmea', line))
                else:
                    self.nmea_bad += 1


def nmea_ok(line: str) -> bool:
    star = line.rfind('*')
    if not line.startswith('$') or star < 6 or len(line) < star + 3:
        return False
    x = 0
    for ch in line[1:star]:
        x ^= ord(ch)
    try:
        return x == int(line[star + 1:star + 3], 16)
    except ValueError:
        return False


class DirectGps:
    """A GPS on its own serial port."""

    name = 'direct'

    def __init__(self):
        self.port, self.baud, self.error = '', 0, ''
        self.lock = threading.Lock()
        self._serial = None
        self._thread = None
        self._stop = threading.Event()
        self._reset()

    def _reset(self):
        self.parser = Parser()
        self.frames = {}                    # (class, id) -> (host time, frame): the latest of each
        self._pvt = None                    # (host time, nav_pvt())
        self.times = collections.defaultdict(lambda: collections.deque(maxlen=600))   # (class, id) / 'nmea'
        self.bytes_in = 0

    @property
    def is_open(self) -> bool:
        return self._serial is not None

    def open(self, port: str, baud: int = 0) -> int:
        """Open it at `baud`, or at the first of BAUDS where a good UBX frame or NMEA sentence comes. -> the baud."""
        import serial
        self.close()
        for b in [baud] if baud else BAUDS:
            s = serial.Serial(port, b, timeout=0.1, exclusive=True)
            if baud or self._listens(s):
                break
            s.close()
        else:
            raise IOError(f'{port}: nothing from a GPS at {", ".join(str(b) for b in BAUDS)} baud')
        with self.lock:
            self._reset()
        self.port, self.baud, self.error, self._serial = port, b, '', s
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return b

    @staticmethod
    def _listens(s) -> bool:
        p = Parser()
        s.reset_input_buffer()
        s.write(ubx(*MON_VER))                  # in case it sends nothing by itself
        end = time.monotonic() + LISTEN
        while time.monotonic() < end:
            if p.feed(s.read(256)):
                return True
        return False

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

    def send(self, frame: bytes):
        if self._serial is not None:
            self._serial.write(frame)

    def pvt(self):
        with self.lock:
            return self._pvt

    def latest(self, key):
        with self.lock:
            return self.frames.get(key)

    def pvt_rate(self, window: float = 2.0) -> float:
        return self._rate(NAV_PVT, window)

    def nmea_rate(self, window: float = 2.0) -> float:
        return self._rate('nmea', window)

    def _rate(self, key, window):
        now = time.monotonic()
        with self.lock:
            return sum(1 for t in self.times[key] if t > now - window) / window

    def _run(self):
        s, polled = self._serial, 0.0
        while not self._stop.is_set():
            try:
                data = s.read(s.in_waiting or 1)
                now = time.monotonic()
                with self.lock:
                    quiet = self._pvt is None or now - self._pvt[0] > POLL_PVT
                if quiet and now - polled > POLL_PVT:   # it doesn't send NAV-PVT by itself: ask
                    s.write(ubx(*NAV_PVT))
                    polled = now
            except Exception as e:      # unplugged
                self.error = str(e)
                return
            if not data:
                continue
            with self.lock:
                self.bytes_in += len(data)
                for kind, item in self.parser.feed(data):
                    if kind == 'nmea':
                        self.times['nmea'].append(now)
                        continue
                    key = (item[2], item[3])
                    self.times[key].append(now)
                    self.frames[key] = (now, item)
                    if key == NAV_PVT:
                        self._pvt = (now, nav_pvt(item))


def hub_module():
    """mega_hub's hub.py when it is beside this package (robot_image/hardware/sensors), else None."""
    path = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'mega_hub',
                                         'tools', 'hub.py'))
    if not os.path.exists(path):
        return None
    spec = importlib.util.spec_from_file_location('hub', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class HubGps:
    """One GPS (0 up, 1 down) on a sensor hub board, through a hub.Link the caller opens."""

    name = 'hub'

    def __init__(self, link, which: int):
        self.link, self.which = link, which

    @property
    def is_open(self) -> bool:
        return self.link.is_open

    @property
    def error(self) -> str:
        return self.link.error

    def send(self, frame: bytes):
        self.link.to_gps(self.which, frame)

    def pvt(self):
        with self.link.lock:
            return self.link.pvt[self.which]

    def latest(self, key):
        with self.link.lock:
            return self.link.frames.get((self.which, *key))

    def pvt_rate(self, window: float = 2.0) -> float:
        return self.link.rate('pvt', self.which, window)

    def nmea_rate(self, window: float = 2.0) -> float:
        return 0.0                  # the board passes UBX only


def serial_ports():
    """Named ports first, then every USB serial port."""
    names = sorted(glob.glob('/dev/six_leg/*'))
    seen = {os.path.realpath(p) for p in names}
    return names + [p for p in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
                    if os.path.realpath(p) not in seen]
