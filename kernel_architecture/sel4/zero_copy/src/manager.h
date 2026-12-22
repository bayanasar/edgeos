/* SPDX-License-Identifier: BSD-3-Clause */
/* What the parts of the buffer manager share: manager.c has the code. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <sel4/sel4.h>
#include <sel4utils/process.h>
#include <vka/vka.h>
#include <vspace/vspace.h>

/* A 1 GiB page-table entry (Sv39 top level, AArch64 level 1) that nothing else uses. */
#define BUF_VADDR  0x2000000000ul

/* From step 3 on, the next two 2 MiB regions; clients reserve all three and one more. */
#define COST_VADDR  (BUF_VADDR + BIT(21))      /* buffers of 4 KiB frames */
#define LARGE_VADDR (BUF_VADDR + 2 * BIT(21))  /* a buffer of one 2 MiB frame */
#define CLIENT_RESERVED BIT(23)
#define MAX_FRAMES 16

#if defined(CONFIG_BENCHMARK_TRACK_KERNEL_ENTRIES)
#define COUNT_ENTRIES 1
#define COST_HANDOFFS 8
#elif defined(CONFIG_EXPORT_VCNT_USER)
#define TIME_HANDOFFS 1
#define COST_HANDOFFS 64
#else
#error "step 3 needs KernelBenchmarks track_kernel_entries or KernelArmExportVCNTUser"
#endif

/* The manager runs on core 0. With more cores, no client shares one with it. */
#define CORES CONFIG_MAX_NUM_NODES
#if CORES > 1
#define PRODUCER_CORE 1
#define CONSUMER_CORE (CORES > 2 ? 2 : 1)
#else
#define PRODUCER_CORE 0
#define CONSUMER_CORE 0
#endif

typedef struct {
    sel4utils_process_t proc;
    seL4_CPtr ep;        /* its fault endpoint, also the one it calls */
    cspacepath_t reply;  /* saved reply capability for its last call or fault */
} client_t;

typedef struct {
    vka_object_t frame;
    cspacepath_t cap;  /* the manager's original; grants are copies of it */
} frame_t;

typedef struct {
    bool fault;
    seL4_Word fault_addr;
    seL4_Word label;
    seL4_Word seq;
    uint32_t sum;
} answer_t;

typedef struct {
    int frames;
    seL4_Word bits;
    frame_t f[MAX_FRAMES];
} buffer_t;

typedef enum { ENFORCED, COPIER, SHARED, SCHEMES } scheme_t;

typedef struct {
    seL4_Word ipc;     /* calls and receives on endpoints, sends on reply caps */
    seL4_Word save;    /* CNode_SaveCaller */
    seL4_Word copy;    /* CNode_Copy */
    seL4_Word map;     /* Page_Map */
    seL4_Word revoke;  /* CNode_Revoke */
    seL4_Word other;   /* any other system call */
    seL4_Word reset;   /* benchmark and debug calls: only the reset that opens the window */
    seL4_Word irq;     /* unlabelled entries: interrupts (see tally_entry) */
    size_t copied;     /* bytes the manager copied */
    /* Counter ticks in the window, timing builds only. */
    uint64_t t_total;  /* the whole window */
    uint64_t t_grant;  /* enforced: the grants (copy and map per frame), both sides */
    uint64_t t_revoke; /* enforced: the revokes, both sides */
    uint64_t t_copy;   /* copier: the copy */
} tally_t;

/* The buffer sizes that steps 3 and 5 measure. */
extern const struct size {
    int frames;
    seL4_Word bits;
} sizes[];
#define SIZES 3

extern vka_t vka;
extern vspace_t vspace;

void check(bool ok, const char *what);
frame_t new_frame(seL4_Word bits);
void spawn(client_t *c, seL4_Word core);

cspacepath_t grant(frame_t *f, client_t *c, seL4_Word va, seL4_CapRights_t rights);
int revoke(frame_t *f);

answer_t wait_for(client_t *c);
void send_command(client_t *c, seL4_Word cmd, seL4_Word va, size_t len, seL4_Word seq);
answer_t command_len(client_t *c, seL4_Word cmd, seL4_Word va, size_t len, seL4_Word seq);
answer_t resume_on(frame_t *f, client_t *c, seL4_Word va);

size_t buffer_len(const buffer_t *b);
buffer_t new_buffer(int frames, seL4_Word bits);
void free_buffer(buffer_t *b);
void grant_buffer(buffer_t *b, client_t *c, seL4_Word va, seL4_CapRights_t rights,
                  cspacepath_t g[]);
void alloc_paths(int n, cspacepath_t g[]);
void free_paths(int n, cspacepath_t g[]);

tally_t run(scheme_t s, client_t *p, client_t *c, int frames, seL4_Word bits, size_t len,
            bool *intact);

#ifdef TIME_HANDOFFS
/* The generic timer's virtual counter; the isb keeps it after the work before it. */
static inline uint64_t stamp(void)
{
    uint64_t t;
    asm volatile("isb; mrs %0, cntvct_el0" : "=r"(t) : : "memory");
    return t;
}

static inline uint64_t counter_hz(void)
{
    uint64_t f;
    asm volatile("mrs %0, cntfrq_el0" : "=r"(f));
    return f;
}
#else
/* Counting builds take no timestamps. */
static inline uint64_t stamp(void)
{
    return 0;
}
#endif

/* Step 5, in cross_core.c. */
void cross_core(client_t *producer, client_t *consumer);
