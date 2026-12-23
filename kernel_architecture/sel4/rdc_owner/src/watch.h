/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Measuring what a transfer in progress does when its buffer closes. Built
 * only into the measuring image: the owner has the buffer mapped, uncached and
 * read-only, so that it can look at memory right before and right after its
 * own write to the RDC, with no kernel entry in between.
 */
#pragma once

#include <sel4/sel4.h>

#include "rdc.h"

#define WATCH_BUFFER_VA 0x2000400000ul
#define WATCH_BYTES     0x10000ul
#define WATCH_EMPTY     0x5A5AA5A5u /* what a word holds until the device writes it */
#define WATCH_KEEP_OPEN 0xFFul      /* instead of a handle: do all but the closing */

/* What it answers. Times are in ticks of the counter, positions in words. */
enum {
    WATCH_FAR = 0,     /* the device's position just before the close */
    WATCH_FIRST = 1,   /* and at the first look after it */
    WATCH_LAST = 2,    /* and at the end of the watch */
    WATCH_CLOSING = 3, /* time from before the RDC write to after its read-back */
    WATCH_LOOK = 4,    /* time from there to the end of the first look */
    WATCH_LATEST = 5,  /* time from there to the last write that was seen later, or 0 */
    WATCH_WORDS = 6,
};

/* Waits until the device has written word `from`, follows it for `delay` ticks,
 * closes the buffer, and watches the next word for `watch` ticks. */
rdc_error_t watch_close(seL4_Word handle, seL4_Word from, seL4_Word delay, seL4_Word watch);
