/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Step 5: taking a buffer back from a client on another core.
 *
 * Unmapping a page is not enough there: the client's core may still hold the
 * translation in its TLB, and only that core can drop it. The kernel has to
 * reach the other cores and wait for them before a revoke returns.
 *
 * Is the buffer really back? The manager maps the buffer for itself through its
 * original capability, which a revoke leaves alone, and writes a sign into every
 * page the moment the revoke has returned, with no system call in between that
 * could flush a TLB on the way. A client that uses the buffer all the while must
 * fault. If instead it answers with the sign, or the manager finds its own words
 * overwritten, the client's core used a stale translation after the revoke.
 *
 * What does it cost? The same revokes are timed, with the client's core in each
 * state that it can be in, and then lending is set against copying for payloads
 * around the size at which the two cost the same.
 */
#include <stdio.h>
#include <stdlib.h>

#include <utils/util.h>
#include <vka/capops.h>

#include "manager.h"
#include "protocol.h"

#ifdef TIME_HANDOFFS
#define SAMPLES 64
#else
#define SAMPLES 16  /* MAX_FRAMES, so that every frame goes last once */
#endif
/* The clients of this step, one on each other core. A one-core build has one, on the only core. */
#define USERS (CORES > 1 ? CORES - 1 : 1)

/* The client is known to be in its loop, on its own core, after this many laps. */
#define LAPS 3

/*
 * How often the manager looks for those laps before it goes on without them, a fraction of a
 * second. Only a kernel that leaves stale translations gets there: the client then still sees
 * the frame that it was given after an earlier sample, and answers at once instead of looping.
 */
#define LAP_LOOKS 100000000ul

/*
 * The clients use this much of a frame in one sample, and the next part of it in the next.
 * Going round a whole 2 MiB frame would push translations out of a small TLB: the client would
 * then fault for lack of one, and a stale one could go unnoticed.
 */
#define USED_BYTES (8 * ZC_PAGE_BYTES)

/* A page that a client keeps for its lap count: the last 2 MiB of its reserved range. */
#define LAPS_VADDR (BUF_VADDR + 3 * BIT(21))

/* What the client that holds the buffer does while the manager revokes it. */
typedef enum { SAME_CORE, BLOCKED, READING, WRITING, CALLING, STATES } state_t;
static const char *const state_name[STATES] = {
    [SAME_CORE] = "blocked on the manager's core, the other cores idle",
    [BLOCKED] = "blocked in a call",
    [READING] = "reading the buffer",
    [WRITING] = "writing the buffer",
    [CALLING] = "in a loop of system calls and reads",
};
static const seL4_Word state_cmd[STATES] = {
    [READING] = CMD_KEEP_READING,
    [WRITING] = CMD_KEEP_WRITING,
    [CALLING] = CMD_KEEP_CALLING,
};

typedef struct {
    client_t client;
    volatile uint64_t *laps;
} user_t;

/* What went wrong over the samples of one case; all must be 0. */
typedef struct {
    int stale_use;   /* a client went on after the revoke, without a fault */
    int late_write;  /* the manager's own words changed after the revoke */
    int bad_fault;   /* a fault outside the buffer, or no clean answer after it */
} faults_t;

static bool clean(faults_t f)
{
    return f.stale_use == 0 && f.late_write == 0 && f.bad_fault == 0;
}

/* Maps `b` into the manager through the original capabilities, for good. */
static uint8_t *map_originals(buffer_t *b)
{
    void *va;
    seL4_CPtr caps[MAX_FRAMES];
    reservation_t res = vspace_reserve_range_aligned(&vspace, buffer_len(b), b->bits,
                                                     seL4_ReadWrite, 1, &va);
    ZF_LOGF_IF(res.res == NULL, "manager range");
    for (int i = 0; i < b->frames; i++) {
        caps[i] = b->f[i].cap.capPtr;
    }
    ZF_LOGF_IF(vspace_map_pages_at_vaddr(&vspace, caps, NULL, va, b->frames, b->bits, res),
               "map originals");
    return va;
}

/* Writes `word` into both words of every page. */
static void sign(uint8_t *at, size_t len, uint64_t word)
{
    for (size_t i = 0; i < len; i += ZC_PAGE_BYTES) {
        struct zc_page *page = (struct zc_page *)(at + i);
        page->written = word;
        page->sign = word;
    }
}

static bool signed_with(uint8_t *at, size_t len, uint64_t word)
{
    for (size_t i = 0; i < len; i += ZC_PAGE_BYTES) {
        struct zc_page *page = (struct zc_page *)(at + i);
        if (page->written != word || page->sign != word) {
            return false;
        }
    }
    return true;
}

static void set_core(client_t *c, seL4_Word core)
{
#if CORES > 1
    ZF_LOGF_IF(seL4_TCB_SetAffinity(c->proc.thread.tcb.cptr, core), "affinity");
#endif
}

/* Sends the command that puts a client into its loop, and waits until it is there. */
static void start_loop(user_t *u, seL4_Word cmd, seL4_Word va, size_t len)
{
    *u->laps = 0;
    seL4_SetMR(0, va);
    seL4_SetMR(1, len);
    seL4_SetMR(2, 0);
    seL4_SetMR(3, LAPS_VADDR);
    seL4_Send(u->client.reply.capPtr, seL4_MessageInfo_new(cmd, 0, 0, 4));
    /*
     * No system call here. The client's priority is below the manager's, so it can only get
     * on with its laps while the manager waits if it runs on another core.
     */
    for (unsigned long looks = 0; *u->laps < LAPS && looks < LAP_LOOKS; looks++) {
    }
}

/*
 * Collects what a client did once the buffer was gone, and leaves it blocked in
 * its next call. The client was using `len` bytes at `va`, or is asked to now.
 * `stop` is the frame that it goes on with, of the size of the one it lost.
 */
static void settle(state_t s, user_t *u, seL4_Word va, size_t len, buffer_t *stop, faults_t *f)
{
    client_t *c = &u->client;
    bool looping = state_cmd[s] != 0;
    answer_t a = looping ? wait_for(c) : command_len(c, CMD_PROBE_READ, va, 1, 0);

    if (!a.fault) {
        f->stale_use++;
        return;
    }
    if (a.fault_addr < va || a.fault_addr >= va + len) {
        f->bad_fault++;
    }
    a = resume_on(&stop->f[0], c, va & ~(BIT(stop->bits) - 1));
    if (a.fault || a.label != OP_DONE || (looping && a.sum != ZC_STOP)) {
        f->bad_fault++;
    }
}

/*
 * Lends one buffer to `holders` clients and takes it back, SAMPLES times. Leaves the time of
 * each take-back in `ticks`, and in `next` that of the manager's next system call: cores that
 * the take-back interrupted may queue for the kernel's lock ahead of it.
 */
static faults_t take_back_case(state_t s, user_t *u, int holders, buffer_t *b, uint8_t *mine,
                               buffer_t *stop, uint64_t ticks[SAMPLES], uint64_t next[SAMPLES])
{
    seL4_Word base = b->bits == seL4_PageBits ? COST_VADDR : LARGE_VADDR;
    size_t len = buffer_len(b), frame = BIT(b->bits), used = MIN(frame, USED_BYTES);
    cspacepath_t g[USERS][MAX_FRAMES];
    faults_t f = { 0 };

    for (int h = 0; h < holders; h++) {
        alloc_paths(b->frames, g[h]);
    }
    if (s == SAME_CORE) {
        set_core(&u[0].client, 0);
    }
    for (int k = 0; k < SAMPLES; k++) {
        /*
         * The clients use one frame while the manager revokes, and it goes last: a client that
         * faults on an earlier frame would sit out the rest of the take-back.
         */
        int last = k % b->frames;
        seL4_Word va = base + last * frame + (used < frame ? k * (frame / SAMPLES) : 0);

        sign(mine, len, 0);
        for (int h = 0; h < holders; h++) {
            grant_buffer(b, &u[h].client, base, seL4_ReadWrite, g[h]);
            /* Every translation is in use before it is taken away. */
            answer_t a = command_len(&u[h].client, CMD_TOUCH, base, len, 0);
            ZF_LOGF_IF(a.fault, "a granted buffer faults");
        }
        for (int h = 0; h < holders && state_cmd[s] != 0; h++) {
            start_loop(&u[h], state_cmd[s], va, used);
        }

        uint64_t t0 = stamp();
        for (int i = 1; i <= b->frames; i++) {
            revoke(&b->f[(last + i) % b->frames]);
        }
        ticks[k] = stamp() - t0;
        sign(mine, len, ZC_REVOKED);
        t0 = stamp();
        seL4_Yield();
        next[k] = stamp() - t0;

        for (int h = 0; h < holders; h++) {
            settle(s, &u[h], va, used, stop, &f);
        }
        if (!signed_with(mine, len, ZC_REVOKED)) {
            f.late_write++;
        }
    }
    if (s == SAME_CORE) {
        set_core(&u[0].client, 1);
    }
    for (int h = 0; h < holders; h++) {
        free_paths(b->frames, g[h]);
    }
    return f;
}

#ifdef TIME_HANDOFFS
static int by_value(const void *a, const void *b)
{
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
    return x < y ? -1 : x > y;
}

static unsigned long to_ns(uint64_t ticks)
{
    return ticks * 1000000000ull / counter_hz();
}

static unsigned long median_ns(uint64_t ticks[SAMPLES])
{
    qsort(ticks, SAMPLES, sizeof(ticks[0]), by_value);
    return to_ns(ticks[SAMPLES / 2 - 1] + ticks[SAMPLES / 2]) / 2;
}

/* Sorts both. */
static void print_times(uint64_t ticks[SAMPLES], uint64_t next[SAMPLES])
{
    uint64_t sum = 0;
    for (int k = 0; k < SAMPLES; k++) {
        sum += ticks[k];
    }
    unsigned long median = median_ns(ticks);
    printf("; ns: mean %lu, median %lu, lowest %lu, highest %lu; next call: median %lu",
           to_ns(sum) / SAMPLES, median, to_ns(ticks[0]), to_ns(ticks[SAMPLES - 1]),
           median_ns(next));
}
#else
static void print_times(uint64_t ticks[SAMPLES], uint64_t next[SAMPLES])
{
}
#endif

static faults_t report_case(state_t s, user_t *u, int holders, buffer_t *b, uint8_t *mine,
                            buffer_t *stop)
{
    uint64_t ticks[SAMPLES], next[SAMPLES];
    faults_t f = take_back_case(s, u, holders, b, mine, stop, ticks, next);

    printf("take-back: %d cores, %zu bytes in %d frame(s), %d holder(s) %s: %d samples, "
           "%d stale uses, %d late writes, %d wrong faults", CORES, buffer_len(b), b->frames,
           holders, state_name[s], SAMPLES, f.stale_use, f.late_write, f.bad_fault);
    print_times(ticks, next);
    printf("\n");
    return f;
}

static void take_backs(void)
{
    static user_t user[USERS];
    bool ok[STATES], shared_ok = true;
    int states = CORES > 1 ? STATES : SAME_CORE + 1;

    for (int i = 0; i < USERS; i++) {
        frame_t laps = new_frame(seL4_PageBits);
        buffer_t one = { .frames = 1, .bits = seL4_PageBits, .f = { laps } };
        user[i].laps = (volatile uint64_t *)map_originals(&one);
        spawn(&user[i].client, i + 1);
        answer_t a = wait_for(&user[i].client);
        ZF_LOGF_IF(a.fault || a.label != OP_READY, "client %d", i);
        grant(&laps, &user[i].client, LAPS_VADDR, seL4_ReadWrite);
    }
    for (state_t s = 0; s < states; s++) {
        ok[s] = true;
    }
    for (size_t z = 0; z < SIZES; z++) {
        buffer_t b = new_buffer(sizes[z].frames, sizes[z].bits);
        buffer_t stop = new_buffer(1, sizes[z].bits);
        uint8_t *mine = map_originals(&b);

        sign(map_originals(&stop), buffer_len(&stop), ZC_STOP);
        for (state_t s = 0; s < states; s++) {
            ok[s] = clean(report_case(s, user, 1, &b, mine, &stop)) && ok[s];
        }
        for (int holders = 2; holders <= USERS; holders++) {
            shared_ok = clean(report_case(READING, user, holders, &b, mine, &stop))
                        && shared_ok;
        }
    }
    check(ok[SAME_CORE], "a client on the manager's core faults at its next access");
    if (CORES == 1) {
        return;
    }
    check(ok[BLOCKED], "a client blocked on another core faults at its next access");
    check(ok[READING], "a client reading on another core faults, and never reads what came after");
    check(ok[WRITING], "a client writing on another core faults, and writes nothing after");
    check(ok[CALLING], "a client entering the kernel on another core faults as well");
    if (CORES > 2) {
        check(shared_ok, "one revoke takes the buffer from readers on several cores at once");
    }
}

#ifdef TIME_HANDOFFS
/*
 * Lends one 2 MiB frame that carries `len` bytes, or copies them, with the
 * producer and the consumer on the manager's core and then on other cores.
 */
static void lend_or_copy(client_t *p, client_t *c)
{
    static const size_t payload_kib[] = { 4, 8, 16, 24, 32, 40, 48, 64, 96, 128 };
    bool intact = true, ok;

    for (int apart = 0; apart <= (CORES > 1); apart++) {
        set_core(p, apart ? PRODUCER_CORE : 0);
        set_core(c, apart ? CONSUMER_CORE : 0);
        for (size_t i = 0; i < ARRAY_SIZE(payload_kib); i++) {
            size_t len = payload_kib[i] * 1024;
            tally_t lend = run(ENFORCED, p, c, 1, seL4_LargePageBits, len, &ok);
            intact = intact && ok;
            tally_t copy = run(COPIER, p, c, 1, seL4_LargePageBits, len, &ok);
            intact = intact && ok;
            printf("payload: %d cores, clients on %s, %zu bytes in one 2 MiB frame, ns per "
                   "handoff: lend %lu (grants %lu, revokes %lu), copy %lu\n", CORES,
                   apart ? "other cores" : "the manager's core", len,
                   to_ns(lend.t_grant + lend.t_revoke) / COST_HANDOFFS,
                   to_ns(lend.t_grant) / COST_HANDOFFS, to_ns(lend.t_revoke) / COST_HANDOFFS,
                   to_ns(copy.t_copy) / COST_HANDOFFS);
        }
    }
    check(intact, "lent or copied, every payload arrives intact");
}
#endif

void cross_core(client_t *producer, client_t *consumer)
{
    take_backs();
#ifdef TIME_HANDOFFS
    lend_or_copy(producer, consumer);
#endif
}
