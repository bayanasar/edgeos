/* SPDX-License-Identifier: BSD-3-Clause */
/* What the root task's parts share: main.c builds the system, checks.c and
 * inflight.c use it. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <sel4/sel4.h>
#include <sel4utils/process.h>
#include <vka/vka.h>
#include <vspace/vspace.h>

#include "driver_protocol.h"
#include "owner_protocol.h"
#include "watch.h"

#define DEVICE_DOMAIN 2ul

/* What a caller of the owner gets: to send, and to be answered. With the right
 * to receive it could take another's call and answer it in the owner's name. */
#define CALL_ONLY seL4_CapRights_new(1, 0, 0, 1)

#define PAGE_WORDS    1024

/* Blocks of the card: file data, and a block of zeros. */
#define CARD_DATA  0xF500u
#define CARD_ZEROS 0x12000u

/* The memory that may be given to devices: one 2 MiB frame, then small ones. */
#define POOL_BITS  22
#define SMALL      16
enum { PAGE_BUFFER = 0, PAGE_NEIGHBOUR = 1, PAGE_TABLE = 2, PAGE_OTHER = 3 };

typedef struct {
    seL4_CPtr cap;
    uintptr_t paddr;
    volatile uint32_t *view; /* the root task's own mapping, uncached */
} frame_t;

typedef struct {
    sel4utils_process_t proc;
    seL4_CPtr ep;       /* its fault endpoint; the driver also calls on it */
    cspacepath_t reply; /* the driver's last call */
} process_t;

/* A message, copied out of the message registers. */
typedef struct {
    seL4_Word label;
    seL4_Word length;
    seL4_Word mr[32];
} message_t;

typedef struct {
    uint32_t status; /* the controller's, or DRIVER_TIMEOUT */
    uint32_t adma_error;
    uint64_t ticks;
} transfer_t;

extern vka_t vka;
extern vspace_t vspace;
extern process_t owner, driver;
extern cspacepath_t owner_ep;      /* the owner's endpoint, unbadged */
extern seL4_CPtr manager;          /* the same with the manager's badge */
extern seL4_CPtr driver_device;    /* the slot of the device's page in the driver */
extern seL4_CPtr driver_owner;     /* the slot of the owner's endpoint in the driver */
extern cspacepath_t device_cap;    /* the original of the device's page */
extern volatile uint32_t *device;  /* the device's registers, for stopping it */
extern frame_t big, small[SMALL];
extern uintptr_t pool_start, pool_end;
extern uint32_t reference[PAGE_WORDS]; /* CARD_DATA as the CPU read it */

void check(bool ok, const char *what);
void finish(void);

/* Takes a page out of the boot untypeds and leaves no untyped that covers it. */
seL4_CPtr take_device_page(uintptr_t paddr);
volatile uint32_t *map_uncached(seL4_CPtr cap, seL4_Word bits);
frame_t alias_of(vspace_t *space, void *va);
void map_into(process_t *p, seL4_CPtr frame, seL4_Word va, seL4_CapRights_t rights);

/* Calls the owner as `as`, one of the capabilities above. */
rdc_error_t call_owner(seL4_CPtr as, seL4_Word call, seL4_Word length, seL4_Word a, seL4_Word b,
                       seL4_Word c, seL4_Word d, message_t *answer);
rdc_error_t open_buffer(uintptr_t paddr, seL4_Word bytes, seL4_Word rights, seL4_Word *handle);
rdc_error_t close_buffer(seL4_Word handle);

message_t command(seL4_Word cmd, seL4_Word length, seL4_Word a, seL4_Word b, seL4_Word c,
                  seL4_Word d);
transfer_t device_read(uintptr_t paddr, uint32_t card_block, uint32_t blocks, seL4_Word mode);
bool transfer_ok(transfer_t t);

void fill(volatile uint32_t *p, size_t words, uint32_t value);
bool all_are(volatile const uint32_t *p, size_t words, uint32_t value);
bool same(volatile const uint32_t *p, const uint32_t *q, size_t words);

void run_checks(void);
void run_inflight(void);
