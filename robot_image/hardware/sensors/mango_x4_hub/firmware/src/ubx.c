#include "ubx.h"

#include <string.h>

enum { WAIT_SYNC1, WAIT_SYNC2, CLASS, ID, LEN1, LEN2, PAYLOAD, CK_A, CK_B };

static void add_ck(ubx_parser_t *p, uint8_t b) {
    p->ck_a += b;
    p->ck_b += p->ck_a;
}

bool ubx_feed(ubx_parser_t *p, uint8_t b, uint64_t t_us) {
    switch (p->state) {
    case WAIT_SYNC1:
        if (b == 0xB5) {
            p->t_us = t_us;
            p->buf[0] = b;
            p->state = WAIT_SYNC2;
        }
        return false;
    case WAIT_SYNC2:
        if (b == 0x62) {
            p->buf[1] = b;
            p->n = 2;
            p->ck_a = p->ck_b = 0;
            p->state = CLASS;
        } else if (b == 0xB5) {
            p->t_us = t_us;      // a new start
        } else {
            p->state = WAIT_SYNC1;
        }
        return false;
    case CLASS:
    case ID:
    case LEN1:
        p->buf[p->n++] = b;
        add_ck(p, b);
        p->state++;
        return false;
    case LEN2:
        p->buf[p->n++] = b;
        add_ck(p, b);
        p->len = (uint16_t)(p->buf[4] | (b << 8));
        if (p->len > UBX_MAX - 8u) {
            p->bad++;
            p->state = WAIT_SYNC1;
        } else {
            p->state = p->len ? PAYLOAD : CK_A;
        }
        return false;
    case PAYLOAD:
        p->buf[p->n++] = b;
        add_ck(p, b);
        if (p->n == 6u + p->len) {
            p->state = CK_A;
        }
        return false;
    case CK_A:
        p->buf[p->n++] = b;
        p->state = CK_B;
        return false;
    case CK_B:
    default:
        p->buf[p->n++] = b;
        p->state = WAIT_SYNC1;
        if (p->buf[p->n - 2] == p->ck_a && b == p->ck_b) {
            p->ok++;
            return true;
        }
        p->bad++;
        return false;
    }
}

size_t ubx_build(uint8_t *out, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len) {
    out[0] = 0xB5;
    out[1] = 0x62;
    out[2] = cls;
    out[3] = id;
    out[4] = (uint8_t)len;
    out[5] = (uint8_t)(len >> 8);
    memcpy(out + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < 6u + len; i++) {
        a += out[i];
        b += a;
    }
    out[6 + len] = a;
    out[7 + len] = b;
    return 8u + len;
}

static size_t put_key(uint8_t *p, uint32_t key, uint32_t value, int size) {
    for (int i = 0; i < 4; i++) {
        p[i] = (uint8_t)(key >> (8 * i));
    }
    for (int i = 0; i < size; i++) {
        p[4 + i] = (uint8_t)(value >> (8 * i));
    }
    return 4u + (size_t)size;
}

size_t ubx_gps_config(uint8_t *out, uint16_t period_ms) {
    uint8_t p[48];
    size_t n = 0;
    p[n++] = 0x00;          // version 0: applied at once
    p[n++] = 0x01;          // layers: RAM only
    p[n++] = 0;             // reserved
    p[n++] = 0;
    n += put_key(p + n, 0x10740001u, 1, 1);           // CFG-UART1OUTPROT-UBX: on
    n += put_key(p + n, 0x10740002u, 0, 1);           // CFG-UART1OUTPROT-NMEA: off
    n += put_key(p + n, 0x20910007u, 1, 1);           // CFG-MSGOUT-UBX_NAV_PVT_UART1: every solution
    n += put_key(p + n, 0x30210001u, period_ms, 2);   // CFG-RATE-MEAS (ms)
    n += put_key(p + n, 0x30210002u, 1, 2);           // CFG-RATE-NAV: a solution every measurement
    return ubx_build(out, 0x06, 0x8A, p, (uint16_t)n);
}
