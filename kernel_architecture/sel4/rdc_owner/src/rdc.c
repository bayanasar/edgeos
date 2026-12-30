/* SPDX-License-Identifier: BSD-3-Clause */
#include "rdc.h"

#define CPU_ONLY 3u /* domain 0 reads and writes, the others nothing */

/* The last region of each port, up to the audio block's. Its regions before
 * that one stay off, or they would win over it. */
const uint8_t rdc_port_region[RDC_PORTS] = {
    3,  /* debug */
    11, /* QSPI */
    16, /* on-chip RAM */
    21, /* on-chip RAM, the small one */
    26, /* the M7's own RAM */
    30, /* interrupt controller */
    38, /* GPU registers */
    51, /* DRAM controller's registers */
    59, /* PCIe and USB */
    63, /* video registers */
    67, /* NPU registers */
};

/* What every register of ours is meant to hold. The violation records are not
 * in it: the hardware writes those. */
static struct {
    uint32_t start, end, control;
} region[RDC_REGIONS];
static uint8_t master_domain[RDC_MASTERS];

static uint64_t pool_start, pool_end;
static bool running;
static rdc_difference_t difference;
static bool retired[RDC_DOMAINS];

/* DRAM addresses are kept as half their offset from the start of DRAM. The
 * manual's table says otherwise; this was tried on the chip. */
static uint32_t encode(uint64_t address)
{
    return (uint32_t)((address - RDC_DRAM_START) / 2);
}

static bool device_domain(uint64_t domain)
{
    return domain < RDC_DOMAINS && domain != RDC_CPU_DOMAIN && domain != RDC_M7_DOMAIN;
}

static bool is_open(uint32_t r)
{
    return region[r].control & RDC_CONTROL_ENABLE;
}

/* True if the register holds the value. The first that does not is kept. */
static bool holds(uint32_t offset, uint32_t value)
{
    uint32_t found = rdc_read(offset);
    if (found != value && difference.found == difference.expected) {
        difference = (rdc_difference_t) { offset, value, found };
    }
    return found == value;
}

static bool region_holds(uint32_t r)
{
    return holds(RDC_START(r), region[r].start) && holds(RDC_END(r), region[r].end) &&
           holds(RDC_CONTROL(r), region[r].control);
}

/* A region that goes off goes off first, and one that goes on does so last, so
 * that none is ever in force half written. */
static bool set_region(uint32_t r, uint32_t start, uint32_t end, uint32_t control)
{
    region[r].start = start;
    region[r].end = end;
    region[r].control = control;
    if (!is_open(r)) {
        rdc_write(RDC_CONTROL(r), 0);
    }
    rdc_write(RDC_START(r), start);
    rdc_write(RDC_END(r), end);
    rdc_write(RDC_CONTROL(r), control);
    return region_holds(r);
}

/* Memory outside every region is open to all, so closing it takes a region. */
static void close_everything(void)
{
    /* The peripherals, the RDC's own registers among them. */
    for (uint32_t s = 0; s < RDC_SLOTS; s++) {
        rdc_write(RDC_SLOT(s), CPU_ONLY);
    }
    set_region(RDC_DRAM_CLOSED, encode(RDC_DRAM_START), encode(RDC_DRAM_END),
               RDC_CONTROL_ENABLE | CPU_ONLY);
    uint32_t port = 0;
    for (uint32_t r = 0; r < RDC_REGIONS; r++) {
        if (port < RDC_PORTS && r == rdc_port_region[port]) {
            /* All addresses, whether this port halves them or not. */
            set_region(r, 0, 0xFFFFF000u, RDC_CONTROL_ENABLE | CPU_ONLY);
            port++;
        } else if (r != RDC_DRAM_CLOSED) {
            set_region(r, 0, 0, 0);
        }
    }
}

/* A register does not hold what it should. Close all of it, and grant nothing
 * more. */
static rdc_error_t fail(void)
{
    running = false;
    close_everything();
    return RDC_E_HARDWARE;
}

rdc_error_t rdc_start(uint64_t start, uint64_t end)
{
    running = false;
    difference = (rdc_difference_t) { 0 };
    /* Nothing is closed then, since these may not be the RDC's registers. No
     * device may be given to a driver. */
    if (!holds(RDC_VERSION, RDC_VERSION_VALUE)) {
        return RDC_E_HARDWARE;
    }
    if (start % RDC_PAGE || end % RDC_PAGE) {
        return RDC_E_ALIGN;
    }
    if (start >= end || start < RDC_DRAM_START || end > RDC_DRAM_END) {
        return RDC_E_RANGE;
    }
    pool_start = start;
    pool_end = end;

    /* Every master has to be where the firmware leaves it. One that is in a
     * device domain already would share the buffers of that domain. */
    for (uint32_t m = 0; m < RDC_MASTERS; m++) {
        master_domain[m] = m == RDC_MASTER_M7 ? RDC_M7_DOMAIN : RDC_CPU_DOMAIN;
    }
    for (uint32_t d = 0; d < RDC_DOMAINS; d++) {
        retired[d] = false;
    }
    close_everything();
    running = true;
    return rdc_check();
}

rdc_difference_t rdc_first_difference(void)
{
    return difference;
}

rdc_error_t rdc_check(void)
{
    if (!running) {
        return RDC_E_STOPPED;
    }
    bool ok = true;
    for (uint32_t m = 0; m < RDC_MASTERS; m++) {
        ok = ok && holds(RDC_MASTER(m), master_domain[m]);
    }
    for (uint32_t s = 0; s < RDC_SLOTS; s++) {
        ok = ok && holds(RDC_SLOT(s), CPU_ONLY);
    }
    for (uint32_t r = 0; r < RDC_REGIONS; r++) {
        ok = ok && region_holds(r);
    }
    return ok ? RDC_OK : fail();
}

rdc_error_t rdc_assign(uint64_t master, uint64_t domain)
{
    if (!running) {
        return RDC_E_STOPPED;
    }
    if (master != RDC_MASTER_USDHC2 && master != RDC_MASTER_USDHC3) {
        return RDC_E_MASTER;
    }
    if (!device_domain(domain) || retired[domain]) {
        return RDC_E_DOMAIN;
    }
    /* Never back to the CPU's domain, which reaches everything, and never on to
     * another device's. */
    if (master_domain[master] != RDC_CPU_DOMAIN && master_domain[master] != domain) {
        return RDC_E_MASTER;
    }
    master_domain[master] = (uint8_t)domain;
    rdc_write(RDC_MASTER((uint32_t)master), (uint32_t)domain);
    return holds(RDC_MASTER((uint32_t)master), (uint32_t)domain) ? RDC_OK : fail();
}

rdc_error_t rdc_open(uint64_t start, uint64_t length, uint64_t domain, uint64_t rights,
                     uint64_t *handle)
{
    if (!running) {
        return RDC_E_STOPPED;
    }
    if (!device_domain(domain) || retired[domain]) {
        return RDC_E_DOMAIN;
    }
    if (rights == 0 || rights & ~(uint64_t)(RDC_DEVICE_READS | RDC_DEVICE_WRITES)) {
        return RDC_E_RIGHTS;
    }
    if (start % RDC_PAGE || length % RDC_PAGE || length == 0) {
        return RDC_E_ALIGN;
    }
    /* In this order no sum can wrap around. */
    if (start < pool_start || start >= pool_end || length > pool_end - start) {
        return RDC_E_RANGE;
    }
    uint32_t first = encode(start), last = encode(start + length);
    uint32_t slot = RDC_BUFFERS;
    for (uint32_t b = RDC_BUFFERS; b-- > 0;) {
        uint32_t r = RDC_BUFFER_FIRST + b;
        if (!is_open(r)) {
            slot = b;
        } else if (first < region[r].end && region[r].start < last) {
            return RDC_E_OVERLAP;
        }
    }
    if (slot == RDC_BUFFERS) {
        return RDC_E_FULL;
    }
    uint32_t control = RDC_CONTROL_ENABLE | CPU_ONLY | (uint32_t)rights << (2 * domain);
    if (!set_region(RDC_BUFFER_FIRST + slot, first, last, control)) {
        return fail();
    }
    *handle = slot;
    return RDC_OK;
}

rdc_error_t rdc_close(uint64_t handle)
{
    if (!running) {
        return RDC_E_STOPPED;
    }
    if (handle >= RDC_BUFFERS || !is_open(RDC_BUFFER_FIRST + (uint32_t)handle)) {
        return RDC_E_HANDLE;
    }
    uint32_t r = RDC_BUFFER_FIRST + (uint32_t)handle;
    /* One write closes it. Reading it back waits until the RDC has it. */
    region[r].control = 0;
    rdc_write(RDC_CONTROL(r), 0);
    return region_holds(r) ? RDC_OK : fail();
}

rdc_error_t rdc_retire(uint64_t domain)
{
    if (!running) {
        return RDC_E_STOPPED;
    }
    if (!device_domain(domain)) {
        return RDC_E_DOMAIN;
    }
    retired[domain] = true;
    for (uint32_t b = 0; b < RDC_BUFFERS; b++) {
        uint32_t r = RDC_BUFFER_FIRST + b;
        if (is_open(r) && region[r].control >> (2 * domain) & 3u) {
            rdc_error_t err = rdc_close(b);
            if (err) {
                return err;
            }
        }
    }
    return RDC_OK;
}

rdc_error_t rdc_violations(uint32_t record[RDC_RECORDS], bool clear)
{
    if (!running) {
        return RDC_E_STOPPED;
    }
    for (uint32_t i = 0; i < RDC_RECORDS; i++) {
        uint32_t r = i <= RDC_BUFFERS ? RDC_BUFFER_FIRST + i
                                      : rdc_port_region[i - RDC_BUFFERS - 1];
        record[i] = rdc_read(RDC_STATUS(r));
        if (clear) {
            rdc_write(RDC_STATUS(r), RDC_STATUS_DENIED);
        }
    }
    return RDC_OK;
}
