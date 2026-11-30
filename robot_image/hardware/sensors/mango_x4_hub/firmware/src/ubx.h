// u-blox UBX frames (u-blox M10 SPG 5.10 interface description, screamlab/sensor/GPS/MAX-M10S/通訊協定.pdf):
// B5 62 | class | id | length (u16 LE) | payload | CK_A CK_B (8-bit Fletcher over class..payload).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UBX_MAX 512u        // the longest frame kept (NAV-PVT is 100 bytes, MON-VER about 200)

typedef struct {
    uint8_t state;
    uint16_t len;           // payload length
    uint16_t n;             // bytes in buf
    uint8_t ck_a, ck_b;
    uint64_t t_us;          // when the frame's first byte arrived
    uint8_t buf[UBX_MAX];
    uint32_t ok, bad;       // frames with a good / bad checksum or length
} ubx_parser_t;

// One byte in. True when buf holds a whole frame with a good checksum (ubx_size bytes, from t_us).
bool ubx_feed(ubx_parser_t *p, uint8_t b, uint64_t t_us);

static inline uint16_t ubx_size(const ubx_parser_t *p) { return (uint16_t)(8u + p->len); }
static inline uint8_t ubx_class(const ubx_parser_t *p) { return p->buf[2]; }
static inline uint8_t ubx_id(const ubx_parser_t *p) { return p->buf[3]; }

// A whole frame into out (len + 8 bytes): header and checksum added.
size_t ubx_build(uint8_t *out, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len);

// UBX-CFG-VALSET in the RAM layer only (back to the defaults when the GPS loses power): UBX on and NMEA
// off on its UART, NAV-PVT every solution, a solution every period_ms. -> the frame's length.
size_t ubx_gps_config(uint8_t *out, uint16_t period_ms);
