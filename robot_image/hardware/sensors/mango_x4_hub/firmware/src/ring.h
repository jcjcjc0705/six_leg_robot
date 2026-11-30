// A byte ring filled by an interrupt and emptied by the main loop, with the time each byte was taken
// from its UART (so a frame's time is when it arrived, not when the main loop got to it).
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "hardware/sync.h"

#define RING_SIZE 1024u     // a power of two: about 0.27 s at 38400 baud, 0.6 s of the Mega's frames

typedef struct {
    volatile uint32_t head;      // written by the interrupt
    volatile uint32_t tail;      // written by the main loop
    volatile uint32_t dropped;   // bytes lost because the ring was full
    uint8_t byte[RING_SIZE];
    uint64_t t_us[RING_SIZE];
} ring_t;

static inline void ring_put(ring_t *r, uint8_t b, uint64_t t_us) {
    uint32_t h = r->head;
    if (h - r->tail >= RING_SIZE) {
        r->dropped++;
        return;
    }
    r->byte[h & (RING_SIZE - 1)] = b;
    r->t_us[h & (RING_SIZE - 1)] = t_us;
    __dmb();                     // the data before the index that publishes it
    r->head = h + 1;
}

static inline bool ring_get(ring_t *r, uint8_t *b, uint64_t *t_us) {
    uint32_t t = r->tail;
    if (t == r->head) {
        return false;
    }
    __dmb();
    *b = r->byte[t & (RING_SIZE - 1)];
    *t_us = r->t_us[t & (RING_SIZE - 1)];
    r->tail = t + 1;
    return true;
}
