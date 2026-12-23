/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * What happens to a transfer that is in progress when its buffer closes.
 *
 * Each run opens a buffer of 64 KiB, has the device fill it from the card, and
 * lets the owner close it at a random moment on the way. The device writes
 * upwards, so the owner sees how far it has come. A run that never sees a late
 * write shows only that none was seen: nothing promises that there is none.
 */
#include <stdio.h>

#include <utils/util.h>

#include "counter.h"
#include "root.h"
#include "usdhc.h"

#define WORDS       (WATCH_BYTES / 4)
#define BLOCKS      (WATCH_BYTES / USDHC_BLOCK)
#define WATCH_TICKS (COUNTER_HZ / 200) /* 5 ms: longer than the whole transfer */
#define MAX_DELAY   256                /* 32 us: longer than a block of the card */

#define RUNS_CLOSE  4000
#define RUNS_OPEN   200
#define RUNS_REOPEN 200
#define RUNS_STOP   1000

static uint32_t expected[WORDS]; /* the card's data */

static uint32_t next_random(void)
{
    static uint32_t x = 2463534242u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

static size_t first_empty(size_t at)
{
    while (at < WORDS && big.view[at] != WATCH_EMPTY) {
        at++;
    }
    return at;
}

static seL4_Word begin(void)
{
    seL4_Word handle;
    fill(big.view, WORDS, WATCH_EMPTY);
    ZF_LOGF_IF(open_buffer(big.paddr, WATCH_BYTES, RDC_DEVICE_WRITES, &handle), "open");
    ZF_LOGF_IF(call_owner(manager, OWNER_VIOLATIONS, 1, 1, 0, 0, 0, NULL), "clear");
    command(DRIVER_START, 4, big.paddr, CARD_DATA, BLOCKS, MODE_SIMPLE);
    return handle;
}

static void end(void)
{
    message_t m = command(DRIVER_FINISH, 0, 0, 0, 0, 0);
    ZF_LOGF_IF(m.mr[DRIVER_STATUS] & (USDHC_STATUS_ERRORS | DRIVER_TIMEOUT), "transfer: %#lx",
               (unsigned long)m.mr[DRIVER_STATUS]);
}

static bool was_refused(void)
{
    message_t m;
    ZF_LOGF_IF(call_owner(manager, OWNER_VIOLATIONS, 1, 0, 0, 0, 0, &m), "violations");
    return m.mr[RDC_BUFFERS] & RDC_STATUS_DENIED;
}

static seL4_Word max(seL4_Word a, seL4_Word b)
{
    return a > b ? a : b;
}

/* Closes at a random moment, or for the control only pretends to. */
static void close_in_progress(bool really)
{
    const int runs = really ? RUNS_CLOSE : RUNS_OPEN;
    int cut = 0, across = 0, late = 0, exact = 0;
    seL4_Word closing = 0, closing_sum = 0, look = 0, latest = 0, most = 0;
    for (int n = 0; n < runs; n++) {
        seL4_Word handle = begin();
        message_t m;
        rdc_error_t error = call_owner(manager, OWNER_WATCH, 4, really ? handle : WATCH_KEEP_OPEN,
                                       next_random() % (WORDS * 3 / 4), next_random() % MAX_DELAY,
                                       WATCH_TICKS, &m);
        ZF_LOGF_IF(error, "watch: %d", error);
        end();
        cut += was_refused();
        across += m.mr[WATCH_FIRST] > m.mr[WATCH_FAR];
        most = max(most, m.mr[WATCH_FIRST] - m.mr[WATCH_FAR]);
        late += m.mr[WATCH_LAST] > m.mr[WATCH_FIRST];
        latest = max(latest, m.mr[WATCH_LATEST]);
        closing = max(closing, m.mr[WATCH_CLOSING]);
        closing_sum += m.mr[WATCH_CLOSING];
        look = max(look, m.mr[WATCH_LOOK]);
        /* The words up to there are the card's, and all behind are empty. */
        size_t reached = m.mr[WATCH_LAST];
        exact += same(big.view, expected, reached) &&
                 all_are(big.view + reached, WORDS - reached, WATCH_EMPTY);
        if (!really) {
            ZF_LOGF_IF(close_buffer(handle), "close");
        }
    }
    printf("%s: %d runs\n", really ? "closed in mid-transfer" : "control, left open", runs);
    printf("  the RDC refused the rest of the transfer: %d\n", cut);
    printf("  RDC write and read-back: mean %lu ns, max %lu; first look at memory after it: max %lu ns\n",
           (unsigned long)closing_sum * 125 / runs, (unsigned long)closing * 125,
           (unsigned long)look * 125);
    printf("  runs with data that arrived between the last look before and the first after: %d, "
           "at most %lu bytes\n", across, (unsigned long)most * 4);
    printf("  runs with data that arrived after the first look: %d, the last %lu ns after the close\n",
           late, (unsigned long)latest * 125);
    printf("  runs where memory ends as last seen, with the card's data up to there: %d\n", exact);
    if (really) {
        check(cut == runs && exact == runs, "every transfer was cut short, and left no other trace");
        check(late == 0, "no write was seen to arrive after the close");
    } else {
        check(cut == 0 && late == runs, "left open, the watch sees the writes that arrive later");
    }
}

/* The device does not notice the close. If its page is opened again too soon,
 * the old transfer goes on into it. */
static void reopen(void)
{
    int into = 0;
    for (int n = 0; n < RUNS_REOPEN; n++) {
        seL4_Word handle = begin();
        message_t m;
        rdc_error_t error = call_owner(manager, OWNER_WATCH, 4, handle, next_random() % (WORDS / 4),
                                       next_random() % MAX_DELAY, COUNTER_HZ / 2000, &m);
        ZF_LOGF_IF(error || m.mr[WATCH_LAST] != m.mr[WATCH_FIRST], "watch: %d", error);
        ZF_LOGF_IF(open_buffer(big.paddr, WATCH_BYTES, RDC_DEVICE_WRITES, &handle), "reopen");
        end();
        into += !all_are(big.view + m.mr[WATCH_LAST], WORDS - m.mr[WATCH_LAST], WATCH_EMPTY);
        ZF_LOGF_IF(close_buffer(handle), "close");
    }
    printf("opened again while the old transfer ran on: %d runs, it wrote into the buffer in %d\n",
           RUNS_REOPEN, into);
    check(into == RUNS_REOPEN, "a close does not stop the device: opened too soon, the old transfer goes on");
}

/* The other order: the device is stopped while its buffer is still open. */
static void stop_first(void)
{
    int mid = 0, idle = 0, late = 0;
    uint64_t longest = 0;
    for (int n = 0; n < RUNS_STOP; n++) {
        seL4_Word handle = begin();
        size_t from = next_random() % (WORDS * 3 / 4);
        while (big.view[from] == WATCH_EMPTY) {
        }
        uint64_t until = counter() + next_random() % MAX_DELAY;
        while (counter() < until) {
        }
        uint64_t before = counter();
        idle += usdhc_stop(device);
        uint64_t stopped = counter();
        longest = max(longest, stopped - before);
        size_t reached = first_empty(from);
        while (counter() < stopped + WATCH_TICKS) {
        }
        mid += reached < WORDS;
        late += !all_are(big.view + reached, WORDS - reached, WATCH_EMPTY);
        ZF_LOGF_IF(close_buffer(handle), "close");
    }
    printf("stopped in mid-transfer, buffer still open: %d runs, %d cut short, the stop took at most %lu ns\n",
           RUNS_STOP, mid, (unsigned long)longest * 125);
    printf("  runs with data that arrived once the device said it was idle: %d\n", late);
    check(idle == RUNS_STOP && mid == RUNS_STOP && late == 0,
          "no write was seen to arrive after the device was stopped");
}

void run_inflight(void)
{
    seL4_Word handle = begin();
    end();
    ZF_LOGF_IF(close_buffer(handle), "close");
    for (size_t i = 0; i < WORDS; i++) {
        expected[i] = big.view[i];
        ZF_LOGF_IF(expected[i] == WATCH_EMPTY, "the card's data holds the test pattern");
    }
    ZF_LOGF_IF(!same(expected, reference, PAGE_WORDS), "not the data that the CPU read");

    close_in_progress(false);
    close_in_progress(true);
    reopen();
    stop_first();
}
