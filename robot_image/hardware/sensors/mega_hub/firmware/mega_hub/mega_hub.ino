// Arduino Mega 2560 as the robot's sensor hub (mega_hub README): both GPS and the six IR in, packets to the
// AIPC over the Mega's own USB serial port (its CH340), 500000 baud.
//
//   GPS up    Serial2: RX2 D17 <- its T; TX2 D16 -> 1.5 k / 2.2 k divider -> its R    38400 baud
//   GPS down  Serial1: RX1 D19 <- its T; TX1 D18 -> 1.5 k / 2.2 k divider -> its R    38400 baud
//   IR x 6    A0-A5 <- each GP2Y0A02YK0F's Vo
//
// Packets (protocol 2, the sensor hub protocol: another board that speaks it works with the same AIPC node and
// tools):
//
//   AA 55 | type u8 | source u8 | seq u16 | t_us u64 | len u16 | payload | crc u16
//
// all little-endian; t_us: the Mega's time (us since it started) of the data's first byte; crc: CRC-16/CCITT
// (poly 0x1021, init 0xFFFF) over type..payload.
//
//   type 1  version  source 255   protocol u8, then "mega_hub <version> <build time>"
//   type 2  status   source 255   once a second (Status below)
//   type 16 GPS      source 0, 1  one whole UBX frame, checksum checked (0 up, 1 down)
//   type 32 IR       source 2     seq u8, then 6 x u16 millivolts (A0-A5): a board's own ADC (resolution,
//                                 reference) stays in its firmware
//
// Commands from the AIPC: AA 55 | cmd u8 | target u8 | len u16 | payload | crc u16 (crc over cmd..payload,
// len up to 256): 0x80 to GPS 0 or 1 sends the payload out on that GPS's UART as it is; 0x81 asks for the
// version.
//
// A GPS byte is timed when the loop reads it, less the bytes still waiting behind it (260 us each at
// 38400 baud). The IR inputs are read every 5 ms; each value sent is the median of its last 3 reads, which
// drops the one read taken while a sensor's output was changing, in mV, and goes out every 10 ms.
//
// The GPS are set up in their RAM (UBX only, NAV-PVT every 200 ms) 1 s after the start, and again every 3 s
// while one sends no NAV-PVT: unplugged, restarted, or its RX still off. While the Mega restarts its TX pins
// float, the divider holds the GPS's RX low, and after 100 framing errors the GPS turns its RX off for a
// moment.
//
// Opening the USB port restarts the Mega (the CH340's DTR drives RESET): packets start about 2 s later,
// with a version packet.
#include <util/crc16.h>

#define FW_VERSION "0.2.0"
const uint8_t PROTOCOL = 2;
const unsigned long USB_BAUD = 500000;
const unsigned long GPS_BAUD = 38400;
const uint32_t BYTE_US = 10000000UL / GPS_BAUD;      // one byte on the GPS UART: 10 bits
const uint16_t GPS_PERIOD_MS = 200;                  // NAV-PVT at 5 Hz
const uint32_t GPS_FIRST_CONFIG_US = 1000000;
const uint32_t GPS_SILENT_US = 3000000;              // no NAV-PVT for this long: set the GPS up again
const uint32_t SAMPLE_US = 5000;                     // IR reads: 200 a second
const uint32_t IR_FRAME_US = 10000;                  // IR packets: 100 a second
const uint16_t UBX_MAX = 512;
const uint32_t ADC_MV = 5000;                        // the ADC's reference: the Mega's 5 V supply (mV), 1023 at it                        // the longest UBX frame kept (NAV-PVT 100, MON-VER ~230)

enum { SRC_GPS_UP = 0, SRC_GPS_DOWN = 1, SRC_IR = 2, N_SRC = 3, SRC_BOARD = 255 };
enum { PKT_VERSION = 1, PKT_STATUS = 2, PKT_GPS = 16, PKT_IR = 32 };
enum { CMD_TO_GPS = 0x80, CMD_VERSION = 0x81 };

// ---------------------------------------------------------------- types (before any function: the
// Arduino build puts its generated prototypes there)
// B5 62 | class | id | length u16 | payload | CK_A CK_B (8-bit Fletcher over class..payload)
enum { WAIT_SYNC1, WAIT_SYNC2, CLASS, ID, LEN1, LEN2, PAYLOAD, CK_A, CK_B };

struct Ubx {
  uint8_t state, ck_a, ck_b;
  uint16_t len, n;            // payload length; bytes in buf
  uint64_t t_us;              // when the frame's first byte came in
  uint8_t buf[UBX_MAX];
  uint32_t ok, bad;           // frames with a good / bad checksum or length
};

struct Gps {
  HardwareSerial *port;
  Ubx ubx;
  uint32_t bytes;                 // bytes read
  uint32_t full;                  // times its 64-byte input buffer was found full: bytes were lost
  uint64_t last_pvt, next_config;
  uint8_t out[300];               // waiting to go out on its UART (commands, its set-up)
  uint16_t out_pos, out_len;
};

Gps gps[2];

// micros() as 64 bits (it wraps every 71 minutes); called every loop
static uint64_t now_us() {
  static uint32_t last, high;
  uint32_t t = micros();
  if (t < last) high++;
  last = t;
  return ((uint64_t)high << 32) | t;
}

// ---------------------------------------------------------------- packets out
static uint16_t seq;

static uint16_t crc_add(uint16_t crc, const uint8_t *p, uint16_t n) {
  while (n--) crc = _crc_xmodem_update(crc, *p++);      // poly 0x1021, MSB first
  return crc;
}

static void send_packet(uint8_t type, uint8_t source, uint64_t t_us, const uint8_t *payload, uint16_t len) {
  uint8_t head[16] = {0xAA, 0x55, type, source, (uint8_t)seq, (uint8_t)(seq >> 8)};
  for (uint8_t i = 0; i < 8; i++) head[6 + i] = (uint8_t)(t_us >> (8 * i));
  head[14] = (uint8_t)len;
  head[15] = (uint8_t)(len >> 8);
  uint16_t crc = crc_add(crc_add(0xFFFF, head + 2, 14), payload, len);
  uint8_t tail[2] = {(uint8_t)crc, (uint8_t)(crc >> 8)};
  Serial.write(head, sizeof head);
  Serial.write(payload, len);
  Serial.write(tail, sizeof tail);
  seq++;
}

static void send_version() {
  char text[64];
  text[0] = PROTOCOL;
  int n = snprintf(text + 1, sizeof text - 1, "mega_hub %s %s %s", FW_VERSION, __DATE__, __TIME__);
  send_packet(PKT_VERSION, SRC_BOARD, now_us(), (const uint8_t *)text, (uint16_t)(n + 1));
}

// ---------------------------------------------------------------- UBX frames
// One byte in. True when buf holds a whole frame with a good checksum (8 + len bytes).
static bool ubx_feed(Ubx &p, uint8_t b, uint64_t t_us) {
  switch (p.state) {
    case WAIT_SYNC1:
      if (b == 0xB5) {
        p.t_us = t_us;
        p.buf[0] = b;
        p.state = WAIT_SYNC2;
      }
      return false;
    case WAIT_SYNC2:
      if (b == 0x62) {
        p.buf[1] = b;
        p.n = 2;
        p.ck_a = p.ck_b = 0;
        p.state = CLASS;
      } else if (b == 0xB5) {
        p.t_us = t_us;          // a new start
      } else {
        p.state = WAIT_SYNC1;
      }
      return false;
    case CLASS:
    case ID:
    case LEN1:
      p.buf[p.n++] = b;
      p.ck_a += b;
      p.ck_b += p.ck_a;
      p.state++;
      return false;
    case LEN2:
      p.buf[p.n++] = b;
      p.ck_a += b;
      p.ck_b += p.ck_a;
      p.len = (uint16_t)(p.buf[4] | (b << 8));
      if (p.len > UBX_MAX - 8u) {
        p.bad++;
        p.state = WAIT_SYNC1;
      } else {
        p.state = p.len ? PAYLOAD : CK_A;
      }
      return false;
    case PAYLOAD:
      p.buf[p.n++] = b;
      p.ck_a += b;
      p.ck_b += p.ck_a;
      if (p.n == 6u + p.len) p.state = CK_A;
      return false;
    case CK_A:
      p.buf[p.n++] = b;
      p.state = CK_B;
      return false;
    default:
      p.buf[p.n++] = b;
      p.state = WAIT_SYNC1;
      if (p.buf[p.n - 2] == p.ck_a && b == p.ck_b) {
        p.ok++;
        return true;
      }
      p.bad++;
      return false;
  }
}

static uint16_t ubx_build(uint8_t *out, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
  out[0] = 0xB5;
  out[1] = 0x62;
  out[2] = cls;
  out[3] = id;
  out[4] = (uint8_t)len;
  out[5] = (uint8_t)(len >> 8);
  memcpy(out + 6, payload, len);
  uint8_t a = 0, b = 0;
  for (uint16_t i = 2; i < 6u + len; i++) {
    a += out[i];
    b += a;
  }
  out[6 + len] = a;
  out[7 + len] = b;
  return 8u + len;
}

static uint8_t put_key(uint8_t *p, uint32_t key, uint32_t value, uint8_t size) {
  for (uint8_t i = 0; i < 4; i++) p[i] = (uint8_t)(key >> (8 * i));
  for (uint8_t i = 0; i < size; i++) p[4 + i] = (uint8_t)(value >> (8 * i));
  return 4 + size;
}

// UBX-CFG-VALSET, RAM layer only (the defaults come back when the GPS loses power): UBX on and NMEA off on
// its UART, NAV-PVT every solution, a solution every GPS_PERIOD_MS. -> the frame's length.
static uint16_t gps_config(uint8_t *out) {
  uint8_t p[40];
  uint8_t n = 0;
  p[n++] = 0x00;          // version 0: applied at once
  p[n++] = 0x01;          // layers: RAM
  p[n++] = 0;
  p[n++] = 0;
  n += put_key(p + n, 0x10740001UL, 1, 1);              // CFG-UART1OUTPROT-UBX: on
  n += put_key(p + n, 0x10740002UL, 0, 1);              // CFG-UART1OUTPROT-NMEA: off
  n += put_key(p + n, 0x20910007UL, 1, 1);              // CFG-MSGOUT-UBX_NAV_PVT_UART1: every solution
  n += put_key(p + n, 0x30210001UL, GPS_PERIOD_MS, 2);  // CFG-RATE-MEAS (ms)
  n += put_key(p + n, 0x30210002UL, 1, 2);              // CFG-RATE-NAV: a solution every measurement
  return ubx_build(out, 0x06, 0x8A, p, n);
}

// ---------------------------------------------------------------- the GPS
static bool gps_queue(Gps &g, const uint8_t *p, uint16_t n) {
  if (g.out_len + n > sizeof g.out) return false;
  memcpy(g.out + g.out_len, p, n);
  g.out_len += n;
  return true;
}

static void gps_poll(uint8_t which) {
  Gps &g = gps[which];
  int waiting = g.port->available();
  if (waiting >= SERIAL_RX_BUFFER_SIZE - 1) g.full++;
  while (waiting > 0) {
    uint8_t b = g.port->read();
    waiting = g.port->available();
    g.bytes++;
    // b came in before the bytes still waiting behind it
    uint64_t t = now_us() - (uint32_t)waiting * BYTE_US - BYTE_US / 2;
    if (ubx_feed(g.ubx, b, t)) {
      send_packet(PKT_GPS, which, g.ubx.t_us, g.ubx.buf, 8 + g.ubx.len);
      if (g.ubx.buf[2] == 0x01 && g.ubx.buf[3] == 0x07) g.last_pvt = now_us();      // NAV-PVT
    }
  }
  uint64_t now = now_us();
  if (now >= g.next_config && (!g.last_pvt || now - g.last_pvt > GPS_SILENT_US)) {
    uint8_t frame[48];
    gps_queue(g, frame, gps_config(frame));
    g.next_config = now + GPS_SILENT_US;
  }
  // out without blocking: only what fits in the UART's output buffer now
  int room = g.port->availableForWrite();
  while (room-- > 0 && g.out_pos < g.out_len) g.port->write(g.out[g.out_pos++]);
  if (g.out_pos == g.out_len) g.out_pos = g.out_len = 0;
}

// ---------------------------------------------------------------- the IR
const uint8_t IR_PINS[6] = {A0, A1, A2, A3, A4, A5};
uint16_t ir_reads[6][3];
uint8_t ir_slot, ir_seq;
uint64_t ir_t, ir_last;           // the newest read; the last packet
uint32_t ir_frames;

static uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
  if (a > b) { uint16_t t = a; a = b; b = t; }
  if (b > c) b = c;
  return a > b ? a : b;
}

static void ir_sample(uint64_t now) {
  for (uint8_t i = 0; i < 6; i++) ir_reads[i][ir_slot] = analogRead(IR_PINS[i]);
  ir_slot = (ir_slot + 1) % 3;
  ir_t = now;
}

static void ir_send(uint64_t now) {
  uint8_t p[13];
  p[0] = ir_seq++;
  for (uint8_t i = 0; i < 6; i++) {
    uint16_t v = median3(ir_reads[i][0], ir_reads[i][1], ir_reads[i][2]);
    uint16_t mv = (uint16_t)((uint32_t)v * ADC_MV / 1023);
    p[1 + 2 * i] = (uint8_t)mv;
    p[2 + 2 * i] = (uint8_t)(mv >> 8);
  }
  send_packet(PKT_IR, SRC_IR, ir_t, p, sizeof p);
  ir_frames++;
  ir_last = now;
}

// ---------------------------------------------------------------- commands from the AIPC
struct {
  uint8_t buf[6 + 256 + 2];
  uint16_t n, len;
} cmd;
uint32_t cmds_ok, cmds_bad;

static void cmd_poll() {
  while (Serial.available()) {
    uint8_t b = Serial.read();
    if ((cmd.n == 0 && b != 0xAA) || (cmd.n == 1 && b != 0x55)) {
      cmd.n = (b == 0xAA);
      if (cmd.n) cmd.buf[0] = b;
      continue;
    }
    cmd.buf[cmd.n++] = b;
    if (cmd.n == 6) {
      cmd.len = (uint16_t)(cmd.buf[4] | (cmd.buf[5] << 8));
      if (cmd.len > 256) {
        cmds_bad++;
        cmd.n = 0;
      }
      continue;
    }
    if (cmd.n < 6 || cmd.n < 8u + cmd.len) continue;
    cmd.n = 0;
    uint16_t crc = (uint16_t)(cmd.buf[6 + cmd.len] | (cmd.buf[7 + cmd.len] << 8));
    if (crc != crc_add(0xFFFF, cmd.buf + 2, 4 + cmd.len)) {
      cmds_bad++;
      continue;
    }
    uint8_t type = cmd.buf[2], target = cmd.buf[3];
    bool done = false;
    if (type == CMD_TO_GPS && (target == SRC_GPS_UP || target == SRC_GPS_DOWN)) {
      done = gps_queue(gps[target], cmd.buf + 6, cmd.len);
    } else if (type == CMD_VERSION) {
      send_version();
      done = true;
    }
    if (done) cmds_ok++; else cmds_bad++;
  }
}

// ---------------------------------------------------------------- status, once a second
struct SrcStatus {
  uint32_t bytes;           // bytes read from the UART (IR: 0)
  uint32_t frames;          // good frames (IR: packets sent)
  uint32_t bad;             // frames with a bad checksum or length
  uint32_t dropped;         // times the UART's input buffer was found full: bytes lost
  uint32_t line_errors;     // not counted on the Mega: 0
  uint32_t since_ms;        // since the last good frame (GPS: NAV-PVT); 0xFFFFFFFF: none yet
} __attribute__((packed));

struct Status {
  uint8_t protocol;
  uint32_t uptime_ms;
  SrcStatus src[N_SRC];
  uint32_t cmds_ok, cmds_bad;
} __attribute__((packed));

static uint32_t since_ms(uint64_t now, uint64_t last) {
  return last ? (uint32_t)((now - last) / 1000) : 0xFFFFFFFFUL;
}

static void send_status(uint64_t now) {
  Status s = {};
  s.protocol = PROTOCOL;
  s.uptime_ms = (uint32_t)(now / 1000);
  for (uint8_t i = 0; i < 2; i++) {
    s.src[i].bytes = gps[i].bytes;
    s.src[i].frames = gps[i].ubx.ok;
    s.src[i].bad = gps[i].ubx.bad;
    s.src[i].dropped = gps[i].full;
    s.src[i].since_ms = since_ms(now, gps[i].last_pvt);
  }
  s.src[SRC_IR].frames = ir_frames;
  s.src[SRC_IR].since_ms = since_ms(now, ir_last);
  s.cmds_ok = cmds_ok;
  s.cmds_bad = cmds_bad;
  send_packet(PKT_STATUS, SRC_BOARD, now, (const uint8_t *)&s, sizeof s);
}

// ---------------------------------------------------------------- main
uint64_t next_sample, next_ir, next_status;

void setup() {
  Serial.begin(USB_BAUD);
  gps[SRC_GPS_UP].port = &Serial2;
  gps[SRC_GPS_DOWN].port = &Serial1;
  Serial2.begin(GPS_BAUD);
  Serial1.begin(GPS_BAUD);
  uint64_t now = now_us();
  for (Gps &g : gps) g.next_config = now + GPS_FIRST_CONFIG_US;
  for (uint8_t k = 0; k < 3; k++) ir_sample(now);
  next_sample = now + SAMPLE_US;
  next_ir = now + IR_FRAME_US;
  next_status = now + 1000000;
  send_version();
}

void loop() {
  gps_poll(SRC_GPS_UP);
  gps_poll(SRC_GPS_DOWN);
  cmd_poll();
  uint64_t now = now_us();
  if (now >= next_sample) {
    next_sample += SAMPLE_US;
    ir_sample(now);
  }
  if (now >= next_ir) {
    next_ir += IR_FRAME_US;
    ir_send(now);
  }
  if (now >= next_status) {
    next_status += 1000000;
    send_status(now);
  }
}
