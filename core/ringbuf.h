#pragma once
/* Fixed-size history ring, structure-of-arrays, no heap.
 * One context pushes (overwriting the oldest entry when full) and one context pops. */
#include <stdint.h>
#include "core/telemetry.h"

#define TELEM_RING_CAP  256u   /* power of two */
#define TELEM_RING_MASK (TELEM_RING_CAP - 1u)

typedef struct {
    uint32_t t_us[TELEM_RING_CAP];
    int16_t  ax[TELEM_RING_CAP];
    int16_t  ay[TELEM_RING_CAP];
    int16_t  az[TELEM_RING_CAP];
    int16_t  peak_az[TELEM_RING_CAP];
    uint32_t press_pa[TELEM_RING_CAP];
    int16_t  temp_c100[TELEM_RING_CAP];
    int32_t  alt_cm[TELEM_RING_CAP];
    uint32_t flags[TELEM_RING_CAP];
    uint32_t head;       /* free-running */
    uint32_t tail;       /* free-running */
    uint32_t overwritten;
} telem_ring_t;

static inline uint32_t telem_ring_count(const telem_ring_t *r)
{
    return r->head - r->tail;
}

static inline void telem_ring_push(telem_ring_t *r, const telem_sample_t *s)
{
    if (telem_ring_count(r) >= TELEM_RING_CAP) {
        r->tail++;
        r->overwritten++;
    }
    uint32_t i = r->head & TELEM_RING_MASK;
    r->t_us[i] = s->t_us;
    r->ax[i] = s->ax_mg;
    r->ay[i] = s->ay_mg;
    r->az[i] = s->az_mg;
    r->peak_az[i] = s->peak_az_mg;
    r->press_pa[i] = s->press_pa;
    r->temp_c100[i] = s->temp_c100;
    r->alt_cm[i] = s->rel_alt_cm;
    r->flags[i] = s->flags;
    r->head++;
}

/* Returns 1 and fills *s, or 0 when empty. */
static inline int telem_ring_pop(telem_ring_t *r, telem_sample_t *s)
{
    if (telem_ring_count(r) == 0u) {
        return 0;
    }
    uint32_t i = r->tail & TELEM_RING_MASK;
    s->t_us = r->t_us[i];
    s->ax_mg = r->ax[i];
    s->ay_mg = r->ay[i];
    s->az_mg = r->az[i];
    s->peak_az_mg = r->peak_az[i];
    s->press_pa = r->press_pa[i];
    s->temp_c100 = r->temp_c100[i];
    s->rel_alt_cm = r->alt_cm[i];
    s->flags = r->flags[i];
    r->tail++;
    return 1;
}
