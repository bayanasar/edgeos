/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * The untrusted driver of the SD controller, reading only. It holds the
 * controller's register page, its own memory, an endpoint to the root task and
 * a badged one to the RDC's owner. It can make the controller write to any bus
 * address below 4 GiB; only the RDC decides what those transfers reach.
 *
 * argv[0]: endpoint slot; argv[1]: slot of the owner's endpoint; argv[2]:
 * physical address of its descriptor table.
 */
#include <stdbool.h>
#include <stdlib.h>

#include <sel4/sel4.h>

#include "counter.h"
#include "driver_protocol.h"
#include "usdhc.h"

static volatile uint32_t *const sd = (volatile uint32_t *)DRIVER_DEVICE_VA;
static volatile uint32_t *const table = (volatile uint32_t *)DRIVER_TABLE_VA;
static uint32_t table_address;

/* Waits until all of these status bits are set, or an error is; true if in time. */
static bool wait_status(uint32_t all)
{
    uint64_t limit = counter() + COUNTER_HZ;
    uint32_t status;
    do {
        status = sd[USDHC_STATUS];
        if ((status & all) == all || status & USDHC_STATUS_ERRORS) {
            return true;
        }
    } while (counter() < limit);
    return false;
}

/* Waits until these state bits are all set, or all clear; true if in time. */
static bool wait_state(uint32_t bits, bool set)
{
    uint64_t limit = counter() + COUNTER_HZ;
    while ((sd[USDHC_STATE] & bits) != (set ? bits : 0)) {
        if (counter() >= limit) {
            return false;
        }
    }
    return true;
}

static void start(uint32_t address, uint32_t card_block, uint32_t blocks, uint32_t mix)
{
    wait_state(USDHC_STATE_BUSY, false);
    sd[USDHC_STATUS] = ~0u;
    sd[USDHC_STATUS_ENABLE] = USDHC_STATUS_ALL;
    sd[USDHC_SIGNAL_ENABLE] = 0;
    sd[USDHC_ADDRESS] = address;
    sd[USDHC_BLOCKS] = blocks << 16 | USDHC_BLOCK;
    sd[USDHC_ARGUMENT] = card_block;
    mix |= USDHC_MIX_READ;
    if (blocks > 1) {
        mix |= USDHC_MIX_COUNT | USDHC_MIX_MULTI | USDHC_MIX_AUTO_STOP;
    }
    sd[USDHC_MIX] = mix;
    sd[USDHC_COMMAND] = blocks > 1 ? USDHC_READ_MANY : USDHC_READ_ONE;
}

static void start_dma(uint32_t address, uint32_t card_block, uint32_t blocks, seL4_Word mode)
{
    uint32_t protocol = sd[USDHC_PROTOCOL] & ~USDHC_PROTOCOL_DMA;
    if (mode == MODE_ADMA2) {
        table[0] = blocks * USDHC_BLOCK << 16 | ADMA2_LAST_TRANSFER;
        table[1] = address;
        protocol |= USDHC_PROTOCOL_ADMA2;
        sd[USDHC_ADMA_TABLE] = table_address;
    }
    sd[USDHC_PROTOCOL] = protocol;
    start(address, card_block, blocks, USDHC_MIX_DMA);
}

static seL4_Word report(bool in_time, uint64_t since)
{
    uint32_t status = sd[USDHC_STATUS] | (in_time ? 0 : DRIVER_TIMEOUT);
    seL4_SetMR(DRIVER_STATUS, status);
    seL4_SetMR(DRIVER_ADMA_ERROR, sd[USDHC_ADMA_ERROR]);
    seL4_SetMR(DRIVER_TICKS, counter() - since);
    if (status & (USDHC_STATUS_ERRORS | DRIVER_TIMEOUT)) {
        usdhc_stop(sd);
    }
    return DRIVER_READ_WORDS;
}

static seL4_Word finish(uint64_t since)
{
    return report(wait_status(USDHC_STATUS_TRANSFER | USDHC_STATUS_DMA), since);
}

/* Without DMA: the CPU takes each word from the controller's data port. */
static seL4_Word read_pio(uint32_t card_block, uint32_t blocks)
{
    volatile uint32_t *to = (volatile uint32_t *)DRIVER_BUFFER_VA;
    uint32_t at_once = sd[USDHC_WATERMARK] & 0xFF;
    uint64_t since = counter();
    bool in_time = at_once != 0 && blocks * USDHC_BLOCK <= 4096;
    if (in_time) {
        start(0, card_block, blocks, 0);
        for (uint32_t left = blocks * USDHC_BLOCK / 4; left > 0 && in_time; left -= at_once) {
            in_time = wait_state(USDHC_STATE_READABLE, true);
            for (uint32_t i = 0; i < at_once && in_time; i++) {
                *to++ = sd[USDHC_DATA];
            }
        }
        in_time = in_time && wait_status(USDHC_STATUS_TRANSFER);
    }
    return report(in_time, since);
}

int main(int argc, char **argv)
{
    seL4_CPtr ep = strtoul(argv[0], NULL, 10);
    seL4_CPtr owner = strtoul(argv[1], NULL, 10);
    table_address = strtoul(argv[2], NULL, 10);
    uint64_t since = 0;

    seL4_MessageInfo_t info = seL4_Call(ep, seL4_MessageInfo_new(DRIVER_READY, 0, 0, 0));
    for (;;) {
        seL4_Word a = seL4_GetMR(0), b = seL4_GetMR(1), c = seL4_GetMR(2), d = seL4_GetMR(3);
        seL4_Word words = 0;
        switch (seL4_MessageInfo_get_label(info)) {
        case DRIVER_READ:
            since = counter();
            start_dma(a, b, c, d);
            words = finish(since);
            break;
        case DRIVER_START:
            since = counter();
            start_dma(a, b, c, d);
            break;
        case DRIVER_FINISH:
            words = finish(since);
            break;
        case DRIVER_PIO:
            words = read_pio(a, b);
            break;
        case DRIVER_PEEK:
            a = *(volatile uint32_t *)a;
            seL4_SetMR(0, a);
            words = 1;
            break;
        case DRIVER_FRAME: {
            seL4_ARM_Page_GetAddress_t frame = seL4_ARM_Page_GetAddress(a);
            seL4_SetMR(0, frame.error);
            seL4_SetMR(1, frame.paddr);
            words = 2;
            break;
        }
        case DRIVER_LISTEN:
            seL4_NBRecv(owner, NULL);
            break;
        case DRIVER_OWNER: {
            seL4_Word args[4] = { c, d, seL4_GetMR(4), seL4_GetMR(5) };
            for (int i = 0; i < 4; i++) {
                seL4_SetMR(i, args[i]);
            }
            info = seL4_Call(owner, seL4_MessageInfo_new(a, 0, 0, b));
            /* What the owner answered goes on as it is, behind its error. */
            words = seL4_MessageInfo_get_length(info);
            for (seL4_Word i = words; i > 0; i--) {
                seL4_SetMR(i, seL4_GetMR(i - 1));
            }
            seL4_SetMR(0, seL4_MessageInfo_get_label(info));
            words++;
            break;
        }
        }
        info = seL4_Call(ep, seL4_MessageInfo_new(DRIVER_DONE, 0, 0, words));
    }
}
