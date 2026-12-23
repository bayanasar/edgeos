/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * The registers of the i.MX 8M Plus's SD controller (uSDHC) that reading a
 * card takes. The card and the controller are used as U-Boot left them, with
 * the card selected; nothing here can bring them up.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "counter.h"

#define USDHC2_PADDR 0x30B50000ul

enum {
    USDHC_ADDRESS = 0x00 / 4,       /* where simple DMA writes to */
    USDHC_BLOCKS = 0x04 / 4,        /* count << 16 | size */
    USDHC_ARGUMENT = 0x08 / 4,
    USDHC_COMMAND = 0x0C / 4,
    USDHC_DATA = 0x20 / 4,
    USDHC_STATE = 0x24 / 4,
    USDHC_PROTOCOL = 0x28 / 4,
    USDHC_SYSTEM = 0x2C / 4,
    USDHC_STATUS = 0x30 / 4,        /* write 1 to clear */
    USDHC_STATUS_ENABLE = 0x34 / 4,
    USDHC_SIGNAL_ENABLE = 0x38 / 4,
    USDHC_WATERMARK = 0x44 / 4,
    USDHC_MIX = 0x48 / 4,
    USDHC_ADMA_ERROR = 0x54 / 4,
    USDHC_ADMA_TABLE = 0x58 / 4,
};

#define USDHC_STATE_COMMAND  0x001u /* a command is on its way */
#define USDHC_STATE_DATA     0x002u
#define USDHC_STATE_LINE     0x004u /* the data lines are busy */
#define USDHC_STATE_WRITING  0x100u
#define USDHC_STATE_READING  0x200u
#define USDHC_STATE_READABLE 0x800u /* a watermark of words waits in the data port */
#define USDHC_STATE_BUSY     (USDHC_STATE_COMMAND | USDHC_STATE_DATA | USDHC_STATE_LINE | \
                              USDHC_STATE_WRITING | USDHC_STATE_READING)

#define USDHC_PROTOCOL_ADMA2 0x00000200u /* of the 2 bits that select the kind of DMA */
#define USDHC_PROTOCOL_DMA   0x00000300u

#define USDHC_SYSTEM_RESET_COMMAND 0x02000000u
#define USDHC_SYSTEM_RESET_DATA    0x04000000u

#define USDHC_STATUS_COMMAND  0x00000001u
#define USDHC_STATUS_TRANSFER 0x00000002u
#define USDHC_STATUS_DMA      0x00000008u
#define USDHC_STATUS_ERRORS   0x117F0000u
#define USDHC_STATUS_DMA_ERROR 0x10000000u
#define USDHC_STATUS_ALL      (USDHC_STATUS_ERRORS | 0x0Bu)

#define USDHC_MIX_DMA       0x01u
#define USDHC_MIX_COUNT     0x02u
#define USDHC_MIX_AUTO_STOP 0x04u
#define USDHC_MIX_READ      0x10u
#define USDHC_MIX_MULTI     0x20u

/* The only commands: read one block, read several, stop. */
#define USDHC_READ_ONE  0x113A0000u
#define USDHC_READ_MANY 0x123A0000u
#define USDHC_STOP      0x0CDB0000u

#define USDHC_BLOCK 512u

/* An ADMA2 descriptor: length << 16 | attributes, then the address. This is a
 * transfer, the last one, that also raises USDHC_STATUS_DMA when it is done. */
#define ADMA2_LAST_TRANSFER 0x27u

/*
 * Stops the controller in whatever it is doing, and the card with it: resets
 * the state machines for commands and data, sends the card a stop, and resets
 * once more, since a card that had finished does not answer. True if the
 * controller then says that it is idle. The untrusted driver uses it after an
 * error, and the root task to take the device away.
 */
static inline bool usdhc_stop(volatile uint32_t *sd)
{
    const uint32_t reset = USDHC_SYSTEM_RESET_COMMAND | USDHC_SYSTEM_RESET_DATA;
    uint64_t limit = counter() + COUNTER_HZ / 10;
    for (int round = 0; round < 2; round++) {
        sd[USDHC_SYSTEM] |= reset;
        while (sd[USDHC_SYSTEM] & reset && counter() < limit) {
        }
        sd[USDHC_STATUS] = ~0u;
        if (round == 0) {
            sd[USDHC_ARGUMENT] = 0;
            sd[USDHC_COMMAND] = USDHC_STOP;
            while (!(sd[USDHC_STATUS] & (USDHC_STATUS_COMMAND | USDHC_STATUS_ERRORS)) &&
                   counter() < limit) {
            }
        }
    }
    return !(sd[USDHC_STATE] & USDHC_STATE_BUSY) && counter() < limit;
}
