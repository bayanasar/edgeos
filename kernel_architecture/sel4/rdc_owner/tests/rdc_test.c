/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Host tests of rdc.c against a model of the RDC's registers.
 *
 * The model knows only what was seen on the chip: the lowest-numbered enabled
 * region that covers an address decides, memory in no region is open, DRAM
 * addresses are halved, the low 11 bits of a bound read as 0, and the audio
 * block's registers must not be touched. Writing 1 to a violation record's
 * "denied" bit clears it. The QSPI port's bounds lose 12 bits; the model takes
 * that for every port but DRAM, which is the stricter guess.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/rdc.h"

#define POOL_START 0x60000000ull
#define POOL_PAGES 64ull
#define POOL_END   (POOL_START + POOL_PAGES * RDC_PAGE)

static uint32_t reg[RDC_START(RDC_REGIONS) / 4];
static uint32_t stuck = ~0u; /* the offset of a register that ignores writes */
static int checks, failed;

static void check_at(bool ok, const char *what, int line)
{
    checks++;
    if (!ok) {
        failed++;
        printf("FAIL: line %d: %s\n", line, what);
    }
}
#define CHECK(x) check_at(x, #x, __LINE__)

static uint32_t index_of(uint32_t offset)
{
    if (offset >= sizeof(reg) || offset % 4) {
        printf("FAIL: register %#x touched\n", offset);
        exit(1);
    }
    return offset / 4;
}

uint32_t rdc_read(uint32_t offset)
{
    return reg[index_of(offset)];
}

void rdc_write(uint32_t offset, uint32_t value)
{
    uint32_t i = index_of(offset);
    if (offset == stuck) {
        return;
    }
    if (offset >= RDC_START(0)) {
        switch (offset % 16) {
        case 0:
        case 4:
            value &= offset >= RDC_START(RDC_BUFFER_FIRST) && offset <= RDC_END(RDC_DRAM_CLOSED) ? ~0x7FFu
                                                                                                 : ~0xFFFu;
            break;
        case 12:
            value = value & RDC_STATUS_DENIED ? 0 : reg[i];
            break;
        }
    }
    reg[i] = value;
}

/* What the firmware leaves: only the M7 in domain 1, the rest open. */
static void power_on(void)
{
    memset(reg, 0, sizeof(reg));
    stuck = ~0u;
    reg[RDC_VERSION / 4] = RDC_VERSION_VALUE;
    reg[RDC_MASTER(RDC_MASTER_M7) / 4] = RDC_M7_DOMAIN;
    for (uint32_t s = 0; s < RDC_SLOTS; s++) {
        reg[RDC_SLOT(s) / 4] = 0xFF;
    }
    for (uint32_t r = 0; r < RDC_REGIONS; r++) {
        reg[RDC_CONTROL(r) / 4] = 0xFF;
    }
}

static uint32_t dram_rights(uint32_t domain, uint64_t address)
{
    for (uint32_t r = RDC_BUFFER_FIRST; r <= RDC_DRAM_CLOSED; r++) {
        uint32_t control = reg[RDC_CONTROL(r) / 4];
        uint64_t start = RDC_DRAM_START + 2ull * reg[RDC_START(r) / 4];
        uint64_t end = RDC_DRAM_START + 2ull * reg[RDC_END(r) / 4];
        if (control & RDC_CONTROL_ENABLE && address >= start && address < end) {
            return control >> (2 * domain) & 3;
        }
    }
    return 3;
}

static void started(void)
{
    power_on();
    CHECK(rdc_start(POOL_START, POOL_END) == RDC_OK);
}

static void test_start(void)
{
    started();
    CHECK(rdc_check() == RDC_OK);
    CHECK(rdc_first_difference().expected == rdc_first_difference().found);
    for (uint32_t s = 0; s < RDC_SLOTS; s++) {
        CHECK(reg[RDC_SLOT(s) / 4] == 3);
    }
    const uint64_t probe[] = { RDC_DRAM_START, POOL_START, 0xFFFFF000, 0x100000000,
                               RDC_DRAM_END - 1 };
    for (size_t i = 0; i < sizeof(probe) / sizeof(probe[0]); i++) {
        CHECK(dram_rights(0, probe[i]) == 3);
        for (uint32_t d = 1; d < RDC_DOMAINS; d++) {
            CHECK(dram_rights(d, probe[i]) == 0);
        }
    }
    /* Every port has one region on, its last, and that covers everything. */
    for (uint32_t r = 0, p = 0; r < RDC_REGIONS; r++) {
        bool closes = p < RDC_PORTS && rdc_port_region[p] == r;
        p += closes;
        if (r >= RDC_BUFFER_FIRST && r <= RDC_DRAM_CLOSED) {
            continue;
        }
        CHECK(reg[RDC_CONTROL(r) / 4] == (closes ? 0x40000003 : 0));
        CHECK(!closes || (reg[RDC_START(r) / 4] == 0 && reg[RDC_END(r) / 4] == 0xFFFFF000));
    }

    power_on();
    reg[0] = 0; /* what a machine without an RDC answers */
    CHECK(rdc_start(POOL_START, POOL_END) == RDC_E_HARDWARE);
    CHECK(reg[RDC_SLOT(0) / 4] == 0xFF); /* and nothing was written to it */
    CHECK(rdc_first_difference().offset == RDC_VERSION &&
          rdc_first_difference().expected == RDC_VERSION_VALUE && rdc_first_difference().found == 0);
    CHECK(rdc_check() == RDC_E_STOPPED);

    power_on();
    reg[RDC_MASTER(20) / 4] = 2; /* a master nobody told us about */
    CHECK(rdc_start(POOL_START, POOL_END) == RDC_E_HARDWARE);

    power_on();
    CHECK(rdc_start(POOL_START + 1, POOL_END) == RDC_E_ALIGN);
    CHECK(rdc_start(POOL_START, POOL_END - 0x800) == RDC_E_ALIGN);
    CHECK(rdc_start(POOL_START, POOL_START) == RDC_E_RANGE);
    CHECK(rdc_start(RDC_DRAM_START - RDC_PAGE, POOL_END) == RDC_E_RANGE);
    CHECK(rdc_start(POOL_START, RDC_DRAM_END + RDC_PAGE) == RDC_E_RANGE);
    CHECK(rdc_check() == RDC_E_STOPPED);
}

/* One register that does not take its value is enough to grant nothing. */
static void test_stuck(void)
{
    uint64_t h;
    const uint32_t at_start[] = { RDC_SLOT(0), RDC_SLOT(RDC_SLOT_RDC), RDC_SLOT(111),
                                  RDC_CONTROL(16), RDC_END(16), RDC_END(RDC_DRAM_CLOSED),
                                  RDC_CONTROL(RDC_DRAM_CLOSED), RDC_CONTROL(67) };
    for (size_t i = 0; i < sizeof(at_start) / sizeof(at_start[0]); i++) {
        power_on();
        stuck = at_start[i];
        CHECK(rdc_start(POOL_START, POOL_END) == RDC_E_HARDWARE);
        CHECK(rdc_first_difference().offset == stuck);
        CHECK(rdc_assign(RDC_MASTER_USDHC2, 2) == RDC_E_STOPPED);
        CHECK(rdc_open(POOL_START, RDC_PAGE, 2, 3, &h) == RDC_E_STOPPED);
    }

    const uint32_t at_open[] = { RDC_START(39), RDC_END(39), RDC_CONTROL(39) };
    for (size_t i = 0; i < sizeof(at_open) / sizeof(at_open[0]); i++) {
        started();
        stuck = at_open[i];
        CHECK(rdc_open(POOL_START, RDC_PAGE, 2, 3, &h) == RDC_E_HARDWARE);
        CHECK(rdc_open(POOL_START, RDC_PAGE, 2, 3, &h) == RDC_E_STOPPED);
        CHECK(dram_rights(2, POOL_START) == 0);
    }

    started();
    CHECK(rdc_open(POOL_START, RDC_PAGE, 2, 3, &h) == RDC_OK);
    stuck = RDC_CONTROL(39);
    CHECK(rdc_close(h) == RDC_E_HARDWARE); /* it says so, and does not say "closed" */

    started();
    stuck = RDC_MASTER(RDC_MASTER_USDHC2);
    CHECK(rdc_assign(RDC_MASTER_USDHC2, 2) == RDC_E_HARDWARE);

    /* A device got at the registers: seen, closed again, and the end of it. */
    started();
    CHECK(rdc_open(POOL_START, RDC_PAGE, 2, 3, &h) == RDC_OK);
    memset(&reg[RDC_START(32) / 4], 0, 512);
    CHECK(dram_rights(2, POOL_START) == 3);
    CHECK(rdc_check() == RDC_E_HARDWARE);
    CHECK(dram_rights(2, POOL_START) == 0);
    CHECK(rdc_open(POOL_START, RDC_PAGE, 2, 3, &h) == RDC_E_STOPPED);
}

static void test_encoding(void)
{
    uint64_t h;
    power_on();
    CHECK(rdc_start(RDC_DRAM_START, RDC_DRAM_END) == RDC_OK);
    /* The values that were tried on the chip. */
    CHECK(rdc_open(0x60000000, 0x10000, 2, 3, &h) == RDC_OK && h == 0);
    CHECK(reg[RDC_START(39) / 4] == 0x10000000 && reg[RDC_END(39) / 4] == 0x10008000);
    CHECK(reg[RDC_CONTROL(39) / 4] == 0x40000033);
    CHECK(reg[RDC_START(46) / 4] == 0 && reg[RDC_END(46) / 4] == 0xC0000000);
    CHECK(rdc_open(RDC_DRAM_END - RDC_PAGE, RDC_PAGE, 3, RDC_DEVICE_READS, &h) == RDC_OK);
    CHECK(h == 1 && reg[RDC_END(40) / 4] == 0xC0000000);
    CHECK(reg[RDC_CONTROL(40) / 4] == 0x40000083);
    CHECK(rdc_violation_address(0x10000012) == 0x60000000);
}

static void test_arguments(void)
{
    uint64_t h = 99;
    started();
    CHECK(rdc_open(POOL_START + 0x800, RDC_PAGE, 2, 3, &h) == RDC_E_ALIGN);
    CHECK(rdc_open(POOL_START, RDC_PAGE + 1, 2, 3, &h) == RDC_E_ALIGN);
    CHECK(rdc_open(POOL_START, 0, 2, 3, &h) == RDC_E_ALIGN);
    CHECK(rdc_open(POOL_START - RDC_PAGE, RDC_PAGE, 2, 3, &h) == RDC_E_RANGE);
    CHECK(rdc_open(POOL_START - RDC_PAGE, 2 * RDC_PAGE, 2, 3, &h) == RDC_E_RANGE);
    CHECK(rdc_open(POOL_END, RDC_PAGE, 2, 3, &h) == RDC_E_RANGE);
    CHECK(rdc_open(POOL_END - RDC_PAGE, 2 * RDC_PAGE, 2, 3, &h) == RDC_E_RANGE);
    CHECK(rdc_open(POOL_START, -RDC_PAGE, 2, 3, &h) == RDC_E_RANGE);
    CHECK(rdc_open(POOL_START + RDC_PAGE, -RDC_PAGE, 2, 3, &h) == RDC_E_RANGE);
    CHECK(rdc_open(-RDC_PAGE, RDC_PAGE, 2, 3, &h) == RDC_E_RANGE);
    CHECK(rdc_open(RDC_PADDR, RDC_PAGE, 2, 3, &h) == RDC_E_RANGE);
    CHECK(rdc_open(0, RDC_PAGE, 2, 3, &h) == RDC_E_RANGE);
    const uint64_t domain[] = { 0, 1, 4, 5, ~0ull, 1ull << 32 | 2 };
    for (size_t i = 0; i < sizeof(domain) / sizeof(domain[0]); i++) {
        CHECK(rdc_open(POOL_START, RDC_PAGE, domain[i], 3, &h) == RDC_E_DOMAIN);
        CHECK(rdc_assign(RDC_MASTER_USDHC2, domain[i]) == RDC_E_DOMAIN);
        CHECK(rdc_retire(domain[i]) == RDC_E_DOMAIN);
    }
    const uint64_t rights[] = { 0, 4, 7, 0x40, 1ull << 32 | 3 };
    for (size_t i = 0; i < sizeof(rights) / sizeof(rights[0]); i++) {
        CHECK(rdc_open(POOL_START, RDC_PAGE, 2, rights[i], &h) == RDC_E_RIGHTS);
    }
    const uint64_t master[] = { 0, 1, 15, 18, 29, 39, 40, ~0ull, 1ull << 32 | 16 };
    for (size_t i = 0; i < sizeof(master) / sizeof(master[0]); i++) {
        CHECK(rdc_assign(master[i], 2) == RDC_E_MASTER);
    }
    CHECK(rdc_close(0) == RDC_E_HANDLE);
    CHECK(rdc_close(7) == RDC_E_HANDLE); /* the region that closes DRAM */
    CHECK(rdc_close(1ull << 32) == RDC_E_HANDLE);
    CHECK(h == 99 && rdc_check() == RDC_OK);

    /* A master goes into one device domain and stays there. */
    CHECK(rdc_assign(RDC_MASTER_USDHC2, 2) == RDC_OK);
    CHECK(rdc_assign(RDC_MASTER_USDHC2, 2) == RDC_OK);
    CHECK(rdc_assign(RDC_MASTER_USDHC2, 3) == RDC_E_MASTER);
    CHECK(rdc_assign(RDC_MASTER_USDHC3, 3) == RDC_OK);
    CHECK(reg[RDC_MASTER(16) / 4] == 2 && reg[RDC_MASTER(17) / 4] == 3);
}

static void test_buffers(void)
{
    uint64_t h[RDC_BUFFERS], extra;
    started();
    for (uint32_t b = 0; b < RDC_BUFFERS; b++) {
        CHECK(rdc_open(POOL_START + 2 * b * RDC_PAGE, RDC_PAGE, 2, 3, &h[b]) == RDC_OK);
    }
    CHECK(rdc_open(POOL_END - RDC_PAGE, RDC_PAGE, 2, 3, &extra) == RDC_E_FULL);
    CHECK(rdc_close(h[3]) == RDC_OK);
    CHECK(rdc_close(h[3]) == RDC_E_HANDLE);
    CHECK(rdc_open(POOL_START, RDC_PAGE, 2, 3, &extra) == RDC_E_OVERLAP);
    CHECK(rdc_open(POOL_START, RDC_PAGE, 3, 3, &extra) == RDC_E_OVERLAP);
    CHECK(rdc_open(POOL_START + 5 * RDC_PAGE, 2 * RDC_PAGE, 2, 3, &extra) == RDC_OK);
    CHECK(rdc_close(extra) == RDC_OK);
    CHECK(rdc_open(POOL_START + 7 * RDC_PAGE, 2 * RDC_PAGE, 2, 3, &extra) == RDC_E_OVERLAP);
    CHECK(rdc_open(POOL_START + 7 * RDC_PAGE, RDC_PAGE, 3, 3, &extra) == RDC_OK);

    CHECK(rdc_retire(2) == RDC_OK);
    for (uint64_t p = 0; p < POOL_PAGES; p++) {
        CHECK(dram_rights(2, POOL_START + p * RDC_PAGE) == 0);
    }
    CHECK(dram_rights(3, POOL_START + 7 * RDC_PAGE) == 3);
    CHECK(rdc_open(POOL_START, RDC_PAGE, 2, 3, &extra) == RDC_E_DOMAIN);
    CHECK(rdc_assign(RDC_MASTER_USDHC2, 2) == RDC_E_DOMAIN);
    CHECK(rdc_open(POOL_START, RDC_PAGE, 3, 3, &extra) == RDC_OK);
}

static void test_violations(void)
{
    uint32_t record[RDC_RECORDS];
    started();
    reg[RDC_STATUS(39) / 4] = 0x10000012;
    reg[RDC_STATUS(46) / 4] = 0x08000013;
    reg[RDC_STATUS(16) / 4] = 0x00480012;
    CHECK(rdc_violations(record, false) == RDC_OK);
    CHECK(record[0] == 0x10000012 && record[RDC_BUFFERS] == 0x08000013);
    CHECK(record[RDC_BUFFERS + 1 + 2] == 0x00480012);
    CHECK(rdc_violations(record, true) == RDC_OK && record[0] == 0x10000012);
    CHECK(rdc_violations(record, false) == RDC_OK);
    for (uint32_t i = 0; i < RDC_RECORDS; i++) {
        CHECK(record[i] == 0);
    }
}

/* Random calls. After each, every page has exactly the rights that the calls
 * which were accepted gave it. */
static void test_random(void)
{
    uint8_t rights[POOL_PAGES][RDC_DOMAINS] = { 0 };
    struct {
        bool open;
        uint64_t page, pages, domain;
    } buffer[RDC_BUFFERS] = { 0 };
    int opened = 0, closed = 0;
    started();
    srand(1);
    for (int n = 0; n < 20000; n++) {
        uint64_t page = rand() % (POOL_PAGES + 4), pages = rand() % 12;
        uint64_t domain = rand() % 5, r = rand() % 5, h = rand() % 9;
        if (rand() % 2) {
            if (rdc_open(POOL_START + page * RDC_PAGE, pages * RDC_PAGE, domain, r, &h) == RDC_OK) {
                opened++;
                CHECK(!buffer[h].open);
                buffer[h].open = true;
                buffer[h].page = page;
                buffer[h].pages = pages;
                buffer[h].domain = domain;
                for (uint64_t p = page; p < page + pages; p++) {
                    rights[p][domain] = r;
                }
            }
        } else if (rdc_close(h) == RDC_OK) {
            closed++;
            CHECK(buffer[h].open);
            buffer[h].open = false;
            for (uint64_t p = 0; p < buffer[h].pages; p++) {
                rights[buffer[h].page + p][buffer[h].domain] = 0;
            }
        }
        bool same = true;
        for (uint64_t p = 0; p < POOL_PAGES; p++) {
            for (uint32_t d = 1; d < RDC_DOMAINS; d++) {
                same = same && dram_rights(d, POOL_START + p * RDC_PAGE) == rights[p][d] &&
                       dram_rights(d, POOL_START + p * RDC_PAGE + RDC_PAGE - 1) == rights[p][d];
            }
            same = same && dram_rights(0, POOL_START + p * RDC_PAGE) == 3;
        }
        for (uint32_t d = 1; d < RDC_DOMAINS; d++) {
            same = same && dram_rights(d, POOL_START - 1) == 0 && dram_rights(d, POOL_END) == 0;
        }
        CHECK(same);
    }
    CHECK(opened > 1000 && closed > 1000); /* the test did exercise both */
    CHECK(rdc_check() == RDC_OK);
}

int main(void)
{
    test_start();
    test_stuck();
    test_encoding();
    test_arguments();
    test_buffers();
    test_violations();
    test_random();
    printf("RDC logic: %d/%d checks passed\n", checks - failed, checks);
    return failed != 0;
}
