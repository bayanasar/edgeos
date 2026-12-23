/* SPDX-License-Identifier: BSD-3-Clause */
#include "watch.h"

#include "counter.h"

static volatile const uint32_t *const buffer = (volatile const uint32_t *)WATCH_BUFFER_VA;

/* The device writes upwards, so its position is the first word still empty. */
static seL4_Word follow(seL4_Word at)
{
    while (at < WATCH_BYTES / 4 && buffer[at] != WATCH_EMPTY) {
        at++;
    }
    return at;
}

rdc_error_t watch_close(seL4_Word handle, seL4_Word from, seL4_Word delay, seL4_Word watch)
{
    uint64_t limit = counter() + COUNTER_HZ;
    while (from >= WATCH_BYTES / 4 || buffer[from] == WATCH_EMPTY) {
        if (counter() > limit) {
            return RDC_E_RANGE;
        }
    }
    uint64_t until = counter() + delay;
    seL4_Word at = from;
    do {
        at = follow(at);
    } while (counter() < until);
    seL4_Word far = at;

    uint64_t before = counter();
    rdc_error_t error = handle == WATCH_KEEP_OPEN ? RDC_OK : rdc_close(handle);
    uint64_t closed = counter();
    at = follow(at);
    uint64_t now = counter(), looked = now, latest = closed;
    seL4_Word first = at;
    while (now < closed + watch) {
        seL4_Word next = follow(at);
        now = counter();
        if (next != at) {
            at = next;
            latest = now;
        }
    }
    seL4_SetMR(WATCH_FAR, far);
    seL4_SetMR(WATCH_FIRST, first);
    seL4_SetMR(WATCH_LAST, at);
    seL4_SetMR(WATCH_CLOSING, closed - before);
    seL4_SetMR(WATCH_LOOK, looked - closed);
    seL4_SetMR(WATCH_LATEST, latest - closed);
    return error;
}
