// The MANGO X4 board as the robot's sensor hub: both GPS and the Arduino Mega in, packets to the AIPC over
// the board's own USB serial port (mango_x4_hub README: wiring, protocol).
//
//   GPS up    GP40 TX, GP41 RX   hardware UART1, 38400 baud
//   GPS down  GP42 TX, GP43 RX   PIO UARTs, 38400 baud
//   Mega      GP44 RX            PIO UART, 115200 baud (its TX1 through a 5 V -> 3.3 V divider)
//
// Each byte goes into a ring from an interrupt with the time it came in, so a frame's time is when it
// arrived and nothing is lost while the USB is slow. The main loop takes UBX frames (checksum checked)
// and the Mega's frames apart and sends each as one packet:
//
//   AA 55 | type u8 | source u8 | seq u16 | t_us u64 | len u16 | payload | crc u16
//
// all little-endian; t_us: the board's time (us since boot) of the data's first byte; crc: CRC-16/CCITT
// (poly 0x1021, init 0xFFFF) over type..payload. The GPS are set up in their RAM (NMEA off, NAV-PVT at
// GPS_PERIOD_MS) at start, and again every 3 s while one sends no NAV-PVT (unplugged, restarted).
// The AIPC can send AA 55 | cmd u8 | target u8 | len u16 | payload | crc u16 (crc over cmd..payload).
#include <stdio.h>
#include <string.h>

#include "hardware/irq.h"
#include "hardware/pio.h"
#include "hardware/uart.h"
#include "pico/stdio/driver.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "ring.h"
#include "uart_rx.pio.h"
#include "uart_tx.pio.h"
#include "ubx.h"

#define FW_VERSION "0.1.0"
#define PROTOCOL 1

#define GPS_UP_UART uart1
#define GPS_UP_TX 40
#define GPS_UP_RX 41
#define GPS_DOWN_TX 42
#define GPS_DOWN_RX 43
#define MEGA_RX 44
#define GPS_BAUD 38400
#define MEGA_BAUD 115200
#define GPS_PERIOD_MS 200       // NAV-PVT at 5 Hz
#define GPS_SILENT_US 3000000   // no NAV-PVT for this long: set the GPS up again

enum { SRC_GPS_UP = 0, SRC_GPS_DOWN = 1, SRC_MEGA = 2, N_SRC = 3, SRC_BOARD = 255 };
enum { PKT_VERSION = 1, PKT_STATUS = 2, PKT_GPS = 16, PKT_IR = 32 };
enum { CMD_TO_GPS = 0x80, CMD_VERSION = 0x81 };

// The Mega's frame (gp2y0a02_ir README): A5 5A | seq u8 | 6 x u16 raw ADC | CK_A CK_B (8-bit Fletcher
// over bytes 2..14, as in UBX). A frame is good when the checksum matches and every value is 0-1023.
#define MEGA_FRAME 17

static ring_t rings[N_SRC];
static volatile uint32_t uart_errors;           // UART1 framing, parity, break, overrun
static PIO tx_pio, rx_pio;
static uint tx_sm, rx_sm[N_SRC];                // rx_sm[SRC_GPS_DOWN], rx_sm[SRC_MEGA]
static uint32_t framing[N_SRC];

// ---------------------------------------------------------------- input interrupts
static void uart1_isr(void) {
    uart_hw_t *hw = uart_get_hw(GPS_UP_UART);
    while (uart_is_readable(GPS_UP_UART)) {
        uint32_t dr = hw->dr;
        if (dr & 0xF00u) {
            uart_errors++;
        }
        ring_put(&rings[SRC_GPS_UP], (uint8_t)dr, time_us_64());
    }
}

static void pio_rx_isr(void) {
    uint64_t now = time_us_64();
    for (int src = SRC_GPS_DOWN; src <= SRC_MEGA; src++) {
        while (!pio_sm_is_rx_fifo_empty(rx_pio, rx_sm[src])) {
            ring_put(&rings[src], (uint8_t)(pio_sm_get(rx_pio, rx_sm[src]) >> 24), now);
        }
    }
}

// ---------------------------------------------------------------- packets out
static uint16_t crc16(const uint8_t *p, size_t n) {
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*p++ << 8);
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint16_t seq;

static void send_packet(uint8_t type, uint8_t source, uint64_t t_us, const uint8_t *payload, uint16_t len) {
    static uint8_t out[18 + UBX_MAX];
    if (len > UBX_MAX) {
        return;
    }
    out[0] = 0xAA;
    out[1] = 0x55;
    out[2] = type;
    out[3] = source;
    out[4] = (uint8_t)seq;
    out[5] = (uint8_t)(seq >> 8);
    for (int i = 0; i < 8; i++) {
        out[6 + i] = (uint8_t)(t_us >> (8 * i));
    }
    out[14] = (uint8_t)len;
    out[15] = (uint8_t)(len >> 8);
    memcpy(out + 16, payload, len);
    uint16_t crc = crc16(out + 2, 14u + len);
    out[16 + len] = (uint8_t)crc;
    out[17 + len] = (uint8_t)(crc >> 8);
    seq++;
    stdio_usb.out_chars((const char *)out, 18 + len);     // raw: no CR/LF translation
}

static void send_version(void) {
    char text[96];
    int n = snprintf(text + 1, sizeof text - 1, "mango_x4_hub %s %s %s", FW_VERSION, __DATE__, __TIME__);
    text[0] = PROTOCOL;
    send_packet(PKT_VERSION, SRC_BOARD, time_us_64(), (const uint8_t *)text, (uint16_t)(n + 1));
}

// ---------------------------------------------------------------- the GPS
static ubx_parser_t gps[2];
static uint64_t last_pvt[2], next_config[2];

static void gps_write(int which, const uint8_t *p, size_t n) {
    if (which == SRC_GPS_UP) {
        uart_write_blocking(GPS_UP_UART, p, n);
    } else {
        for (size_t i = 0; i < n; i++) {
            uart_tx_program_putc(tx_pio, tx_sm, (char)p[i]);
        }
    }
}

static void gps_poll(int which, uint64_t now) {
    uint8_t b;
    uint64_t t;
    while (ring_get(&rings[which], &b, &t)) {
        if (ubx_feed(&gps[which], b, t)) {
            send_packet(PKT_GPS, (uint8_t)which, gps[which].t_us, gps[which].buf, ubx_size(&gps[which]));
            if (ubx_class(&gps[which]) == 0x01 && ubx_id(&gps[which]) == 0x07) {
                last_pvt[which] = now;
            }
        }
    }
    if (now >= next_config[which] && now - last_pvt[which] > GPS_SILENT_US) {
        uint8_t frame[64];
        gps_write(which, frame, ubx_gps_config(frame, GPS_PERIOD_MS));
        next_config[which] = now + GPS_SILENT_US;
    }
}

// ---------------------------------------------------------------- the Mega
static struct {
    uint8_t buf[MEGA_FRAME];
    uint8_t n;
    uint64_t t_us;
    uint32_t ok, bad;
    uint64_t last;
} mega;

static void mega_poll(uint64_t now) {
    uint8_t b;
    uint64_t t;
    while (ring_get(&rings[SRC_MEGA], &b, &t)) {
        if (mega.n == 0 && b != 0xA5) {
            continue;
        }
        if (mega.n == 1 && b != 0x5A) {
            mega.n = (b == 0xA5);
            mega.t_us = t;
            continue;
        }
        if (mega.n == 0) {
            mega.t_us = t;
        }
        mega.buf[mega.n++] = b;
        if (mega.n < MEGA_FRAME) {
            continue;
        }
        mega.n = 0;
        uint8_t ck_a = 0, ck_b = 0;
        for (int i = 2; i < MEGA_FRAME - 2; i++) {
            ck_a += mega.buf[i];
            ck_b += ck_a;
        }
        bool good = ck_a == mega.buf[MEGA_FRAME - 2] && ck_b == mega.buf[MEGA_FRAME - 1];
        for (int i = 4; i < MEGA_FRAME - 2; i += 2) {
            good = good && mega.buf[i] <= 3;            // the high byte of a 10-bit value
        }
        if (good) {
            mega.ok++;
            mega.last = now;
            send_packet(PKT_IR, SRC_MEGA, mega.t_us, mega.buf + 2, MEGA_FRAME - 4);
        } else {
            mega.bad++;
        }
    }
}

// ---------------------------------------------------------------- commands from the AIPC
static struct {
    uint8_t buf[6 + 256 + 2];
    uint16_t n, len;
} cmd;
static uint32_t cmds_ok, cmds_bad;

static void cmd_poll(void) {
    char in[64];
    int got = stdio_usb.in_chars(in, sizeof in);
    for (int i = 0; i < got; i++) {
        uint8_t b = (uint8_t)in[i];
        if ((cmd.n == 0 && b != 0xAA) || (cmd.n == 1 && b != 0x55)) {
            cmd.n = (b == 0xAA);
            if (cmd.n) {
                cmd.buf[0] = b;
            }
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
        if (cmd.n < 6 || cmd.n < 8u + cmd.len) {
            continue;
        }
        cmd.n = 0;
        uint16_t crc = (uint16_t)(cmd.buf[6 + cmd.len] | (cmd.buf[7 + cmd.len] << 8));
        if (crc != crc16(cmd.buf + 2, 4u + cmd.len)) {
            cmds_bad++;
            continue;
        }
        cmds_ok++;
        uint8_t type = cmd.buf[2], target = cmd.buf[3];
        if (type == CMD_TO_GPS && (target == SRC_GPS_UP || target == SRC_GPS_DOWN)) {
            gps_write(target, cmd.buf + 6, cmd.len);
        } else if (type == CMD_VERSION) {
            send_version();
        }
    }
}

// ---------------------------------------------------------------- status, once a second
typedef struct __attribute__((packed)) {
    uint32_t bytes;          // bytes taken from the UART
    uint32_t frames;         // good frames
    uint32_t bad;            // frames with a bad checksum, length or value
    uint32_t dropped;        // bytes lost: the ring was full
    uint32_t line_errors;    // UART framing errors (PIO) / framing, parity, break, overrun (UART1)
    uint32_t since_ms;       // since the last good frame (GPS: NAV-PVT); 0xFFFFFFFF: none yet
} src_status_t;

typedef struct __attribute__((packed)) {
    uint8_t protocol;
    uint32_t uptime_ms;
    src_status_t src[N_SRC];
    uint32_t cmds_ok, cmds_bad;
} status_t;

static void send_status(uint64_t now) {
    status_t s = {.protocol = PROTOCOL, .uptime_ms = (uint32_t)(now / 1000), .cmds_ok = cmds_ok, .cmds_bad = cmds_bad};
    for (int i = 0; i < N_SRC; i++) {
        s.src[i].bytes = rings[i].head;
        s.src[i].dropped = rings[i].dropped;
        s.src[i].line_errors = i == SRC_GPS_UP ? uart_errors : framing[i];
        uint64_t last = i == SRC_MEGA ? mega.last : last_pvt[i];
        s.src[i].since_ms = last ? (uint32_t)((now - last) / 1000) : 0xFFFFFFFFu;
        s.src[i].frames = i == SRC_MEGA ? mega.ok : gps[i].ok;
        s.src[i].bad = i == SRC_MEGA ? mega.bad : gps[i].bad;
    }
    send_packet(PKT_STATUS, SRC_BOARD, now, (const uint8_t *)&s, sizeof s);
}

// ---------------------------------------------------------------- setup
static void setup_inputs(void) {
    uart_init(GPS_UP_UART, GPS_BAUD);
    gpio_set_function(GPS_UP_TX, UART_FUNCSEL_NUM(GPS_UP_UART, GPS_UP_TX));
    gpio_set_function(GPS_UP_RX, UART_FUNCSEL_NUM(GPS_UP_UART, GPS_UP_RX));
    uart_set_fifo_enabled(GPS_UP_UART, true);
    irq_set_exclusive_handler(UART1_IRQ, uart1_isr);
    irq_set_enabled(UART1_IRQ, true);
    uart_set_irq_enables(GPS_UP_UART, true, false);

    // Both PIO receivers on one PIO (one interrupt): the second takes another state machine and the
    // program already loaded. GP42-44 are past 31: the helper moves the PIO's GPIO window to 16-47.
    uint rx_offset, tx_offset;
    hard_assert(pio_claim_free_sm_and_add_program_for_gpio_range(&uart_rx_program, &rx_pio, &rx_sm[SRC_GPS_DOWN],
                                                                 &rx_offset, GPS_DOWN_RX, 2, true));
    rx_sm[SRC_MEGA] = (uint)pio_claim_unused_sm(rx_pio, true);
    uart_rx_program_init(rx_pio, rx_sm[SRC_GPS_DOWN], rx_offset, GPS_DOWN_RX, GPS_BAUD);
    uart_rx_program_init(rx_pio, rx_sm[SRC_MEGA], rx_offset, MEGA_RX, MEGA_BAUD);
    hard_assert(pio_claim_free_sm_and_add_program_for_gpio_range(&uart_tx_program, &tx_pio, &tx_sm, &tx_offset,
                                                                 GPS_DOWN_TX, 1, true));
    uart_tx_program_init(tx_pio, tx_sm, tx_offset, GPS_DOWN_TX, GPS_BAUD);

    uint irq = pio_get_irq_num(rx_pio, 0);
    irq_set_exclusive_handler(irq, pio_rx_isr);
    pio_set_irq0_source_enabled(rx_pio, pio_get_rx_fifo_not_empty_interrupt_source(rx_sm[SRC_GPS_DOWN]), true);
    pio_set_irq0_source_enabled(rx_pio, pio_get_rx_fifo_not_empty_interrupt_source(rx_sm[SRC_MEGA]), true);
    irq_set_enabled(irq, true);
}

static void count_framing_errors(void) {
    // uart_rx.pio raises PIO flag 4 + sm (irq 4 rel) on a framing error or break.
    for (int src = SRC_GPS_DOWN; src <= SRC_MEGA; src++) {
        uint flag = 4 + rx_sm[src];
        if (pio_interrupt_get(rx_pio, flag)) {
            framing[src]++;
            pio_interrupt_clear(rx_pio, flag);
        }
    }
}

int main(void) {
    stdio_init_all();
    setup_inputs();
    uint64_t now = time_us_64();
    next_config[SRC_GPS_UP] = next_config[SRC_GPS_DOWN] = now + 500000;     // the GPS start with the board
    uint64_t next_status = now + 1000000;
    bool was_connected = false;
    while (true) {
        now = time_us_64();
        gps_poll(SRC_GPS_UP, now);
        gps_poll(SRC_GPS_DOWN, now);
        mega_poll(now);
        cmd_poll();
        count_framing_errors();
        bool connected = stdio_usb_connected();
        if (connected && !was_connected) {
            send_version();
        }
        was_connected = connected;
        if (now >= next_status) {
            send_status(now);
            next_status += 1000000;
        }
    }
}
