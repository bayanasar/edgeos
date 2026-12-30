/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Messages between the root task, which runs the tests, and the untrusted
 * driver. The driver calls; the answer is its next command, and it calls again
 * with DRIVER_DONE and the result. The commands are what a hostile driver could
 * do with what it holds: aim its device anywhere, call the owner, and try
 * addresses and capability slots.
 */
#pragma once

/* Where the driver finds what it is given, in its own address space. */
#define DRIVER_DEVICE_VA 0x2000000000ul /* the SD controller's registers */
#define DRIVER_BUFFER_VA 0x2000001000ul /* its buffer, one page */
#define DRIVER_TABLE_VA  0x2000002000ul /* the page of its descriptor table */
#define DRIVER_NOTHING_VA 0x2000003000ul

enum {
    DRIVER_READY = 1,
    DRIVER_DONE = 2,

    DRIVER_READ = 10,   /* MR0 address, MR1 card block, MR2 blocks, MR3 mode */
    DRIVER_START = 11,  /* the same, without waiting for the end */
    DRIVER_FINISH = 12, /* wait for the end of that one */
    DRIVER_PIO = 13,    /* MR0 card block, MR1 blocks: into its buffer, by the CPU */
    DRIVER_PEEK = 14,   /* MR0 address in its own address space; answers the word there */
    DRIVER_FRAME = 15,  /* MR0 slot; answers error and address of the frame it names */
    DRIVER_OWNER = 16,  /* MR0 call, MR1 length, MR2 on: arguments; answers the owner's error */
    DRIVER_LISTEN = 17, /* try to take a call that is meant for the owner */
};

/* What DRIVER_READ, DRIVER_FINISH and DRIVER_PIO answer. */
enum {
    DRIVER_STATUS = 0,     /* the controller's status register, or DRIVER_TIMEOUT */
    DRIVER_ADMA_ERROR = 1,
    DRIVER_TICKS = 2,
    DRIVER_READ_WORDS = 3,
};
#define DRIVER_TIMEOUT 0x80000000u

enum {
    MODE_SIMPLE = 0, /* the controller is given the buffer's address */
    MODE_ADMA2 = 1,  /* the controller fetches it from the driver's table */
};
