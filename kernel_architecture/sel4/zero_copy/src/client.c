/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * A client of the buffer manager, in its own address space. It holds no
 * capability to any buffer: the manager maps a buffer in, names it in a
 * command, and takes it away again.
 *
 * argv[0] is the endpoint slot in this process's CSpace.
 */
#include <stdlib.h>

#include <sel4/sel4.h>

#include "protocol.h"

#ifdef ZC_TAKE_BACK
/*
 * Uses the buffer in a loop, and answers only with a sign. `laps`, on a page of
 * its own that the client keeps, tells the manager how far the loop has come.
 */
static uint32_t keep_using(seL4_Word cmd, volatile uint8_t *buf, size_t len,
                           volatile uint64_t *laps)
{
    for (uint64_t lap = 1;; lap++) {
        for (size_t i = 0; i < len; i += ZC_PAGE_BYTES) {
            struct zc_page *page = (struct zc_page *)(uintptr_t)(buf + i);
            if (cmd == CMD_KEEP_WRITING) {
                page->written = lap;
            } else if (cmd == CMD_KEEP_CALLING) {
                seL4_Yield();
            }
            uint32_t sign = page->sign;
            if (sign != 0) {
                return sign;
            }
        }
        *laps = lap;
    }
}
#endif

int main(int argc, char **argv)
{
    seL4_CPtr ep = (seL4_CPtr)strtoul(argv[0], NULL, 10);
    seL4_MessageInfo_t info = seL4_Call(ep, seL4_MessageInfo_new(OP_READY, 0, 0, 0));

    for (;;) {
        seL4_Word cmd = seL4_MessageInfo_get_label(info);
        volatile uint8_t *buf = (volatile uint8_t *)seL4_GetMR(0);
        size_t len = seL4_GetMR(1);
        uint32_t seq = seL4_GetMR(2);
        uint32_t sum = ZC_FNV1A_INIT;

        switch (cmd) {
        case CMD_FILL:
            for (size_t i = 0; i < len; i++) {
                buf[i] = zc_pattern(seq, i);
            }
            /* fall through: report what is now there */
        case CMD_CHECK:
            for (size_t i = 0; i < len; i++) {
                sum = zc_fnv1a_step(sum, buf[i]);
            }
            break;
        case CMD_PROBE_WRITE:
            buf[0] = 0x5a;
            break;
        case CMD_PROBE_READ:
            sum = buf[0];
            break;
        case CMD_HOLD: {
            /* A client that does not give the buffer back while it still sees the data. */
            uint8_t first = buf[0], now;
            while ((now = buf[0]) == first) {
            }
            sum = now;
            break;
        }
#ifdef ZC_TAKE_BACK
        case CMD_TOUCH:
            for (size_t i = 0; i < len; i += ZC_PAGE_BYTES) {
                sum += buf[i];
            }
            break;
        case CMD_KEEP_READING:
        case CMD_KEEP_WRITING:
        case CMD_KEEP_CALLING:
            sum = keep_using(cmd, buf, len, (volatile uint64_t *)seL4_GetMR(3));
            break;
#endif
        default:
            break;
        }
        seL4_SetMR(0, seq);
        seL4_SetMR(1, sum);
        info = seL4_Call(ep, seL4_MessageInfo_new(OP_DONE, 0, 0, 2));
    }
    return 0;
}
