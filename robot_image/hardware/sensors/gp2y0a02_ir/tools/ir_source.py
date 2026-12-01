"""Where ir_ui.py gets the IR voltages from (no Qt):

  HubIr    a sensor hub board: mega_hub's protocol (version 2: IR in millivolts), which the Arduino Mega's firmware
           speaks, or another board's. Needs mega_hub/tools/hub.py beside this package (hub_module()).
  TextIr   any board that prints a line of numbers for each reading on a serial port (an Arduino, ESP32, Pico, ...):
           up to six, in A0-A5 order, separated by spaces or commas, as volts, millivolts, or ADC counts of a
           given full scale (1023 at 5 V for a 10-bit 5 V board, 4095 at 3.3 V for a 12-bit 3.3 V one).

Both: open(...), close(), is_open, error, port, readings(since) -> [(host time, [volts])], rate(), channels.
The GP2Y0A02 itself only gives a voltage (up to about 2.8 V): something has to read it.
"""
import collections
import importlib.util
import os
import re
import threading
import time
from typing import List, Optional

UNITS = ['V', 'mV', '1023@5V', '4095@3.3V']                # what a TextIr line's numbers are
FULL_SCALE = {'1023@5V': (1023, 5.0), '4095@3.3V': (4095, 3.3)}
NUMBER = re.compile(r'[-+]?\d+(?:\.\d+)?')
KEEP = 3000             # readings kept (30 s at 100 a second)


def to_volts(values: List[float], unit: str) -> List[float]:
    if unit == 'V':
        return list(values)
    if unit == 'mV':
        return [v / 1000.0 for v in values]
    full, ref = FULL_SCALE[unit]
    return [v * ref / full for v in values]


def parse_line(line: str, unit: str) -> Optional[List[float]]:
    """A printed line -> up to six voltages, or None when it has no number."""
    numbers = NUMBER.findall(line)
    return to_volts([float(n) for n in numbers[:6]], unit) if numbers else None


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


class HubIr:
    """The six IR of a sensor hub board."""

    def __init__(self, hub):
        self.hub = hub
        self.link = hub.Link()

    @property
    def is_open(self) -> bool:
        return self.link.is_open

    @property
    def error(self) -> str:
        return self.link.error

    @property
    def port(self) -> str:
        return self.link.port

    @property
    def version(self):
        return self.link.version

    channels = 6

    def open(self, port: str):
        self.link.open(port)

    def ask_version(self):
        self.link.send(self.hub.CMD_VERSION, self.hub.BOARD)

    @property
    def opened_at(self) -> float:
        return self.link.opened_at

    def close(self):
        self.link.close()

    def readings(self, since: float):
        with self.link.lock:
            return [(t, v) for t, v in self.link.ir if t >= since]

    def rate(self, window: float = 2.0) -> float:
        return self.link.rate(self.hub.IR, self.hub.IR_SOURCE, window)


class TextIr:
    """A board printing a line of numbers for each reading."""

    def __init__(self):
        self.port, self.error, self.unit, self.channels = '', '', 'V', 0
        self.version = None
        self.lock = threading.Lock()
        self.ir = collections.deque(maxlen=KEEP)
        self._serial = None
        self._thread = None
        self._stop = threading.Event()

    @property
    def is_open(self) -> bool:
        return self._serial is not None

    def open(self, port: str, baud: int = 115200, unit: str = 'V'):
        import serial
        self.close()
        if unit not in UNITS:
            raise ValueError(f'unit {unit}: one of {", ".join(UNITS)}')
        self._serial = serial.Serial(port, baud, timeout=0.1, exclusive=True)
        self.port, self.unit, self.error, self.channels = port, unit, '', 0
        with self.lock:
            self.ir.clear()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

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

    def readings(self, since: float):
        with self.lock:
            return [(t, v) for t, v in self.ir if t >= since]

    def rate(self, window: float = 2.0) -> float:
        now = time.monotonic()
        with self.lock:
            return sum(1 for t, _ in self.ir if t > now - window) / window

    def _run(self):
        s = self._serial
        while not self._stop.is_set():
            try:
                line = s.readline()
            except Exception as e:      # unplugged
                self.error = str(e)
                return
            volts = parse_line(line.decode(errors='replace'), self.unit) if line.endswith(b'\n') else None
            if volts:
                with self.lock:
                    self.ir.append((time.monotonic(), volts))
                    self.channels = max(self.channels, len(volts))
