#pragma once
/* Single writer, any number of readers. Readers retry a fixed number of times. */
#include <stdint.h>
#include "core/telemetry.h"
#include "hal/hal.h"

#define SNAPSHOT_MAX_RETRIES 3u

typedef struct {
    volatile uint32_t seq;     /* odd when a write is in progress */
    telem_sample_t    data;
} snapshot_t;

static inline void snapshot_write(snapshot_t *s, const telem_sample_t *v)
{
    s->seq++;
    hal_memory_barrier();
    s->data = *v;
    hal_memory_barrier();
    s->seq++;
}

/* Returns 1 on a consistent copy, 0 otherwise (*out untouched). */
static inline int snapshot_read(const snapshot_t *s, telem_sample_t *out)
{
    for (uint32_t i = 0u; i < SNAPSHOT_MAX_RETRIES; i++) {
        uint32_t a = s->seq;
        hal_memory_barrier();
        if ((a & 1u) != 0u) {
            continue;
        }
        telem_sample_t tmp = s->data;
        hal_memory_barrier();
        if (s->seq == a) {
            *out = tmp;
            return 1;
        }
    }
    return 0;
}
