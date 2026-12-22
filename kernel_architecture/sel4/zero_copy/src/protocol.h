/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Messages between the buffer manager (root task) and a client.
 *
 * The client calls the manager; the manager's reply is the next command.
 * Commands carry the buffer's address and length in the client's address
 * space and a sequence number; the client answers with OP_DONE carrying the
 * sequence number and a checksum of what it read back. A client access that
 * faults never answers: the kernel sends the fault to the same endpoint.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

enum {
    OP_READY = 1,
    OP_DONE = 2,

    CMD_FILL = 10,        /* write the pattern for seq, then checksum */
    CMD_CHECK = 11,       /* checksum what is there */
    CMD_PROBE_WRITE = 12, /* write one byte at the address */
    CMD_PROBE_READ = 13,  /* read one byte at the address */
    CMD_HOLD = 14,        /* keep reading the first byte; answer only once it changes */

    /* Step 5 only: use every 4 KiB page of the buffer, as struct zc_page says. */
    CMD_TOUCH = 15,        /* read each page once */
    CMD_KEEP_READING = 16, /* read the pages in a loop */
    CMD_KEEP_WRITING = 17, /* write them in a loop */
    CMD_KEEP_CALLING = 18, /* read them in a loop, with a system call before every read */
};

/*
 * The start of each 4 KiB page of a step 5 buffer. A client that keeps using a
 * buffer answers only when it reads a sign other than 0, and answers with that
 * sign. The two words are in different cache lines.
 */
struct zc_page {
    volatile uint64_t written; /* the writer's lap count */
    uint64_t pad[15];
    volatile uint64_t sign;
};

#define ZC_PAGE_BYTES 4096u
/* The manager writes this once a revoke has returned: nobody else may read it. */
#define ZC_REVOKED 0x5245564fu
/* On the page that a faulted client goes on with. */
#define ZC_STOP 0x53544f50u

/* The pattern a producer writes for a sequence number. */
static inline uint8_t zc_pattern(uint32_t seq, size_t i)
{
    return (uint8_t)(seq * 31u + i * 7u);
}

/* FNV-1a, 32 bit. */
static inline uint32_t zc_fnv1a_step(uint32_t h, uint8_t b)
{
    return (h ^ b) * 16777619u;
}

#define ZC_FNV1A_INIT 2166136261u
