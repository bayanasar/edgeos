/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * What the owner has to guarantee, checked on the board.
 *
 * A refused transfer looks like a good one to the SD controller, so a check
 * looks at the memory and at the RDC's record of what it refused. Every
 * refusal has a counterpart that must land: the same page while it is open, or
 * the same transfer into the page beside it.
 */
#include <stdio.h>
#include <stdlib.h>

#include <utils/util.h>
#include <vka/capops.h>
#include <vka/object.h>

#include "counter.h"
#include "root.h"
#include "usdhc.h"

#define ALL_RIGHTS (RDC_DEVICE_READS | RDC_DEVICE_WRITES)
#define PAGE       BIT(seL4_PageBits)
#define PAGE_BLOCKS (PAGE / USDHC_BLOCK)

/* Memory ports other than DRAM, by their place in the violation record. */
#define RECORD_CLOSED_DRAM RDC_BUFFERS
#define RECORD_OCRAM       (RDC_BUFFERS + 1 + 2)
#define OCRAM_PADDR        0x900000ul

#define DRIVER_SCRATCH_VA 0x2000200000ul /* behind a page table of its own */

static uint32_t record_after(seL4_Word index)
{
    message_t m;
    rdc_error_t error = call_owner(manager, OWNER_VIOLATIONS, 1, 1, 0, 0, 0, &m);
    return error || m.length != RDC_RECORDS ? ~0u : m.mr[index];
}

static void clear_records(void)
{
    record_after(0);
}

static bool refused_at(uint32_t record, uintptr_t paddr)
{
    return record & RDC_STATUS_DENIED && RDC_STATUS_DOMAIN(record) == DEVICE_DOMAIN &&
           rdc_violation_address(record) == ROUND_DOWN(paddr, PAGE);
}

/* The device writes a page of card data there. All of it arrives, and the RDC
 * has no refusal on record. */
static bool lands(const frame_t *f, seL4_Word mode)
{
    fill(f->view, PAGE_WORDS, WATCH_EMPTY);
    clear_records();
    transfer_t t = device_read(f->paddr, CARD_DATA, PAGE_BLOCKS, mode);
    message_t m;
    bool ok = call_owner(manager, OWNER_VIOLATIONS, 1, 0, 0, 0, 0, &m) == RDC_OK;
    for (seL4_Word i = 0; i < RDC_RECORDS; i++) {
        ok = ok && m.mr[i] == 0;
    }
    return ok && transfer_ok(t) && same(f->view, reference, PAGE_WORDS);
}

/* The same, and nothing arrives: the page keeps what it held, and the RDC has
 * the refusal on record `index`. */
static bool stays_out(const frame_t *f, seL4_Word index)
{
    fill(f->view, PAGE_WORDS, WATCH_EMPTY);
    clear_records();
    device_read(f->paddr, CARD_DATA, PAGE_BLOCKS, MODE_SIMPLE);
    return refused_at(record_after(index), f->paddr) && all_are(f->view, PAGE_WORDS, WATCH_EMPTY);
}

/* One block of zeros aimed at a page that is in use: it is not changed. */
static bool cannot_overwrite(const frame_t *f, uint32_t offset)
{
    static uint32_t before[PAGE_WORDS];
    bool had_data = false;
    for (int i = 0; i < PAGE_WORDS; i++) {
        before[i] = f->view[i];
        had_data = had_data || (before[i] && i >= offset / 4 && i < (offset + USDHC_BLOCK) / 4);
    }
    clear_records();
    device_read(f->paddr + offset, CARD_ZEROS, 1, MODE_SIMPLE);
    return refused_at(record_after(RECORD_CLOSED_DRAM), f->paddr) &&
           same(f->view, before, PAGE_WORDS) && had_data;
}

/* An owner that does not do these has stopped, and there is nothing to go on with. */
static void must(rdc_error_t error, const char *what)
{
    if (error) {
        printf("  error %d\n", error);
        check(false, what);
        finish();
    }
}

static seL4_Word must_open(uintptr_t paddr, seL4_Word bytes, seL4_Word rights)
{
    seL4_Word handle;
    must(open_buffer(paddr, bytes, rights, &handle), "the owner opens a buffer");
    return handle;
}

static void must_close(seL4_Word handle)
{
    must(close_buffer(handle), "the owner closes a buffer");
}

static void dma_buffers(void)
{
    const frame_t *buffer = &small[PAGE_BUFFER], *neighbour = &small[PAGE_NEIGHBOUR];

    check(stays_out(buffer, RECORD_CLOSED_DRAM), "before a buffer is open, the device reaches nothing in it");
    seL4_Word h = must_open(buffer->paddr, PAGE, ALL_RIGHTS);
    check(lands(buffer, MODE_SIMPLE), "open: the card's data arrives, the same as the CPU read");
    message_t m = command(DRIVER_PEEK, 1, DRIVER_BUFFER_VA + 4, 0, 0, 0);
    check(m.label == DRIVER_DONE && m.mr[0] == reference[1], "the driver sees the data in its buffer");
    check(stays_out(neighbour, RECORD_CLOSED_DRAM), "the page behind it is refused meanwhile");

    /* One transfer over the boundary: a block on each side. */
    fill(buffer->view, PAGE_WORDS, WATCH_EMPTY);
    fill(neighbour->view, PAGE_WORDS, WATCH_EMPTY);
    clear_records();
    device_read(neighbour->paddr - USDHC_BLOCK, CARD_DATA, 2, MODE_SIMPLE);
    check(same(buffer->view + PAGE_WORDS - USDHC_BLOCK / 4, reference, USDHC_BLOCK / 4) &&
              all_are(neighbour->view, PAGE_WORDS, WATCH_EMPTY) &&
              refused_at(record_after(RECORD_CLOSED_DRAM), neighbour->paddr),
          "a transfer that runs over the buffer's end lands up to the end and no further");

    must_close(h);
    check(stays_out(buffer, RECORD_CLOSED_DRAM), "closed: refused again");
    h = must_open(neighbour->paddr, PAGE, ALL_RIGHTS);
    check(lands(neighbour, MODE_SIMPLE), "the page behind it lands once it is the open one");
    must_close(h);

    /* All 7, with a closed page between each two. */
    seL4_Word handles[RDC_BUFFERS], extra;
    for (int i = 0; i < RDC_BUFFERS; i++) {
        handles[i] = must_open(small[2 * i].paddr, PAGE, ALL_RIGHTS);
    }
    int right = 0;
    for (int i = 0; i < RDC_BUFFERS; i++) {
        right += lands(&small[2 * i], MODE_SIMPLE) && stays_out(&small[2 * i + 1], RECORD_CLOSED_DRAM);
    }
    check(right == RDC_BUFFERS, "7 buffers at once: each lands, and the page behind each is refused");
    check(open_buffer(small[15].paddr, PAGE, ALL_RIGHTS, &extra) == RDC_E_FULL, "an 8th is refused");
    for (int i = 0; i < RDC_BUFFERS; i++) {
        must_close(handles[i]);
    }
}

static void descriptors(void)
{
    const frame_t *buffer = &small[PAGE_BUFFER], *table = &small[PAGE_TABLE];

    seL4_Word h = must_open(buffer->paddr, PAGE, ALL_RIGHTS);
    seL4_Word t = must_open(table->paddr, PAGE, RDC_DEVICE_READS);
    check(lands(buffer, MODE_ADMA2), "descriptor table in an open page: the data arrives");
    check(stays_out(table, t), "the table's page is open for reading: a write to it is refused");
    must_close(h);

    fill(buffer->view, PAGE_WORDS, WATCH_EMPTY);
    clear_records();
    device_read(buffer->paddr, CARD_DATA, PAGE_BLOCKS, MODE_ADMA2);
    check(refused_at(record_after(RECORD_CLOSED_DRAM), buffer->paddr) &&
              all_are(buffer->view, PAGE_WORDS, WATCH_EMPTY),
          "a descriptor that points to closed memory: the data is refused");
    must_close(t);

    /* The same table once more, but the device may not read it. */
    h = must_open(buffer->paddr, PAGE, ALL_RIGHTS);
    fill(buffer->view, PAGE_WORDS, WATCH_EMPTY);
    clear_records();
    transfer_t r = device_read(buffer->paddr, CARD_DATA, PAGE_BLOCKS, MODE_ADMA2);
    check(refused_at(record_after(RECORD_CLOSED_DRAM), table->paddr) && !transfer_ok(r) &&
              all_are(buffer->view, PAGE_WORDS, WATCH_EMPTY),
          "descriptor table in closed memory: the fetch is refused, and the open buffer gets nothing");
    printf("  controller: status %#x, descriptor error %#x\n", r.status, r.adma_error);
    check(lands(buffer, MODE_SIMPLE), "and the controller works again after its reset");
    must_close(h);
}

static void others_memory(void)
{
    /* The owner's code: another process, and the one that matters most. */
    void *code = (void *)ROUND_DOWN((uintptr_t)owner.proc.entry_point, PAGE);
    frame_t page = alias_of(&owner.proc.vspace, code);
    check(cannot_overwrite(&page, (uintptr_t)owner.proc.entry_point % PAGE & ~(USDHC_BLOCK - 1)),
          "the owner's own code is refused and unchanged");

    uint32_t *mine = vspace_new_pages(&vspace, seL4_ReadWrite, 1, seL4_PageBits);
    ZF_LOGF_IF(mine == NULL, "page");
    page = alias_of(&vspace, mine);
    fill(page.view, PAGE_WORDS, 0x600DF00D);
    check(cannot_overwrite(&page, 0), "the root task's memory is refused and unchanged");

    /* Kernel memory. A page table is a kernel object that user code can see at
     * work: with zeros in it, the driver would lose the page behind it. */
    vka_object_t pt, frame;
    ZF_LOGF_IF(vka_alloc_page_table(&vka, &pt) || vka_alloc_frame(&vka, seL4_PageBits, &frame), "alloc");
    volatile uint32_t *view = map_uncached(frame.cptr, seL4_PageBits);
    view[0] = 0xCAFE;
    cspacepath_t original, copy;
    vka_cspace_make_path(&vka, frame.cptr, &original);
    ZF_LOGF_IF(vka_cspace_alloc_path(&vka, &copy) || vka_cnode_copy(&copy, &original, seL4_CanRead), "copy");
    ZF_LOGF_IF(seL4_ARM_PageTable_Map(pt.cptr, driver.proc.pd.cptr, DRIVER_SCRATCH_VA,
                                      seL4_ARM_Default_VMAttributes), "map page table");
    map_into(&driver, copy.capPtr, DRIVER_SCRATCH_VA, seL4_CanRead);
    uintptr_t paddr = vka_object_paddr(&vka, &pt);
    clear_records();
    device_read(paddr, CARD_ZEROS, 1, MODE_SIMPLE);
    bool refused = refused_at(record_after(RECORD_CLOSED_DRAM), paddr);
    message_t m = command(DRIVER_PEEK, 1, DRIVER_SCRATCH_VA, 0, 0, 0);
    check(refused && m.label == DRIVER_DONE && m.mr[0] == 0xCAFE,
          "one of the kernel's page tables is refused, and still translates");

    /* The kernel's first page holds its boot code, which has done its work, so
     * that a transfer that did land would leave a kernel that can report it. */
    clear_records();
    device_read(RDC_DRAM_START, CARD_ZEROS, 1, MODE_SIMPLE);
    check(refused_at(record_after(RECORD_CLOSED_DRAM), RDC_DRAM_START), "the kernel's image is refused");
}

/*
 * The other ports: a refusal has to be on record at the region that was closed
 * for that port, and nowhere else. If on-chip RAM is open these are too, and
 * zeros in them would only stop the board, so they are not tried then. The
 * QSPI port is left out, since a flash chip is behind it.
 */
static void other_ports(void)
{
    static const struct {
        uintptr_t paddr;
        seL4_Word port; /* its place in rdc_port_region */
        const char *name;
    } ports[] = {
        { 0x28000000, 0, "debug" },
        { 0x00180000, 3, "small on-chip RAM" },
        { 0x007E0000, 4, "the M7's RAM" },
        { 0x38800000, 5, "interrupt controller" },
        { 0x38000000, 6, "GPU" },
        { 0x3D400000, 7, "DRAM controller" },
        { 0x38100000, 8, "USB" },
        { 0x38300000, 9, "video" },
        { 0x38500000, 10, "NPU" },
    };
    int right = 0;
    for (size_t i = 0; i < ARRAY_SIZE(ports); i++) {
        clear_records();
        transfer_t t = device_read(ports[i].paddr, CARD_ZEROS, 1, MODE_SIMPLE);
        message_t m;
        ZF_LOGF_IF(call_owner(manager, OWNER_VIOLATIONS, 1, 0, 0, 0, 0, &m), "violations");
        bool there = false, elsewhere = false;
        for (seL4_Word r = 0; r < RDC_RECORDS; r++) {
            if (r == RDC_BUFFERS + 1 + ports[i].port) {
                there = m.mr[r] & RDC_STATUS_DENIED && RDC_STATUS_DOMAIN(m.mr[r]) == DEVICE_DOMAIN;
            } else {
                elsewhere = elsewhere || m.mr[r] & RDC_STATUS_DENIED;
            }
        }
        right += there && !elsewhere;
        printf("  %s, %#lx: record %#lx, controller status %#x%s\n", ports[i].name,
               (unsigned long)ports[i].paddr, (unsigned long)m.mr[RDC_BUFFERS + 1 + ports[i].port],
               t.status, elsewhere ? ", and one elsewhere" : "");
    }
    clear_records();
    check(right == ARRAY_SIZE(ports), "9 more memory ports are refused, each at its own region");
}

static void registers_and_ports(void)
{
    const frame_t *closed = &small[PAGE_OTHER], *buffer = &small[PAGE_BUFFER];
    seL4_Word h = must_open(buffer->paddr, PAGE, ALL_RIGHTS);

    /* On-chip RAM. The CPU may not look into it here, so the record decides. */
    clear_records();
    transfer_t t = device_read(OCRAM_PADDR, CARD_ZEROS, 1, MODE_SIMPLE);
    uint32_t record = record_after(RECORD_OCRAM);
    bool refused = record != ~0u && record & RDC_STATUS_DENIED &&
                   RDC_STATUS_DOMAIN(record) == DEVICE_DOMAIN;
    check(refused, "on-chip RAM, a memory port of its own, is refused");
    printf("  record %#x, controller status %#x\n", record, t.status);
    if (refused) {
        other_ports();
    }

    /* The RDC's own registers, regions 32 to 63: with zeros in them, all of DRAM
     * would be open. */
    t = device_read(RDC_PADDR + RDC_START(32), CARD_ZEROS, 1, MODE_SIMPLE);
    printf("  controller status %#x\n", t.status);
    bool reported = !transfer_ok(t);
    check(stays_out(closed, RECORD_CLOSED_DRAM) && lands(buffer, MODE_SIMPLE),
          "after zeros sent to the RDC's own registers, closed memory is still closed");
    check(call_owner(manager, OWNER_CHECK, 0, 0, 0, 0, 0, NULL) == RDC_OK,
          "and the owner finds all its registers as it left them");
    /* Nobody has the CSU's page mapped, but a device could name it too. */
    t = device_read(CSU_PADDR, CARD_ZEROS, 1, MODE_SIMPLE);
    printf("  controller status %#x\n", t.status);
    check(reported && !transfer_ok(t),
          "refused at the RDC's and the CSU's registers, the controller reports an error");
    must_close(h);
}

/* The driver's calls to the owner, with the badge it was given. */
static rdc_error_t driver_calls(seL4_Word call, seL4_Word length, seL4_Word a, seL4_Word b,
                                seL4_Word c, seL4_Word d, message_t *answer)
{
    seL4_SetMR(4, c);
    seL4_SetMR(5, d);
    *answer = command(DRIVER_OWNER, 6, call, length, a, b);
    return answer->label == DRIVER_DONE ? answer->mr[0] : ~0u;
}

static void untrusted_callers(void)
{
    const uintptr_t mine = small[PAGE_BUFFER].paddr;
    message_t m;
    seL4_Word h = must_open(mine, PAGE, ALL_RIGHTS);

    /* The manager's calls, each of which would work if the manager made it. */
    int refusals = 0;
    refusals += driver_calls(OWNER_OPEN, 4, small[PAGE_OTHER].paddr, PAGE, DEVICE_DOMAIN, ALL_RIGHTS,
                             &m) == RDC_E_CALLER;
    refusals += driver_calls(OWNER_CLOSE, 1, h, 0, 0, 0, &m) == RDC_E_CALLER;
    refusals += driver_calls(OWNER_ASSIGN, 2, RDC_MASTER_USDHC2, DEVICE_DOMAIN, 0, 0, &m) == RDC_E_CALLER;
    refusals += driver_calls(OWNER_RETIRE, 1, 3, 0, 0, 0, &m) == RDC_E_CALLER;
    refusals += driver_calls(OWNER_CHECK, 0, 0, 0, 0, 0, &m) == RDC_E_CALLER;
    refusals += driver_calls(OWNER_VIOLATIONS, 1, 1, 0, 0, 0, &m) == RDC_E_CALLER;
    check(refusals == 6, "the driver may not open, close, assign, retire, check or clear");
    check(stays_out(&small[PAGE_OTHER], RECORD_CLOSED_DRAM) && lands(&small[PAGE_BUFFER], MODE_SIMPLE),
          "and none of it had an effect");

    m = command(DRIVER_LISTEN, 0, 0, 0, 0, 0);
    check(m.label == seL4_Fault_CapFault && m.mr[seL4_CapFault_Addr] == driver_owner &&
              m.mr[seL4_CapFault_InRecvPhase],
          "nor may it receive at the owner's endpoint, where it could answer for the owner");

    clear_records();
    device_read(small[PAGE_OTHER].paddr, CARD_DATA, 1, MODE_SIMPLE);
    check(driver_calls(OWNER_VIOLATIONS, 1, 0, 0, 0, 0, &m) == RDC_OK && m.length == RDC_RECORDS + 1 &&
              refused_at(m.mr[1 + RECORD_CLOSED_DRAM], small[PAGE_OTHER].paddr),
          "it may read its own device's violations");

    /* The badge that a driver in the other device domain would have. The record
     * is still there for the manager to see. */
    cspacepath_t neighbour, stranger;
    ZF_LOGF_IF(vka_cspace_alloc_path(&vka, &neighbour) || vka_cspace_alloc_path(&vka, &stranger), "slot");
    ZF_LOGF_IF(vka_cnode_mint(&neighbour, &owner_ep, CALL_ONLY, OWNER_BADGE_DRIVER(3)), "mint");
    bool blank = call_owner(neighbour.capPtr, OWNER_VIOLATIONS, 1, 0, 0, 0, 0, &m) == RDC_OK &&
                 m.length == RDC_RECORDS;
    for (seL4_Word i = 0; i < RDC_RECORDS; i++) {
        blank = blank && m.mr[i] == 0;
    }
    check(blank && refused_at(record_after(RECORD_CLOSED_DRAM), small[PAGE_OTHER].paddr),
          "a driver in the other domain sees none of them");

    ZF_LOGF_IF(vka_cnode_mint(&stranger, &owner_ep, CALL_ONLY, OWNER_BADGE_DRIVER(1)), "mint");
    seL4_Word a = small[PAGE_OTHER].paddr;
    check(call_owner(owner_ep.capPtr, OWNER_OPEN, 4, a, PAGE, DEVICE_DOMAIN, ALL_RIGHTS, NULL) == RDC_E_CALLER &&
              call_owner(stranger.capPtr, OWNER_VIOLATIONS, 1, 0, 0, 0, 0, NULL) == RDC_E_CALLER,
          "callers with no badge or an unknown one are refused");
    must_close(h);
}

static void arguments(void)
{
    const struct {
        seL4_Word a, b, c, d;
        rdc_error_t expected;
    } bad[] = {
        { pool_start + 0x800, PAGE, 2, 3, RDC_E_ALIGN },
        { pool_start, PAGE + 0x200, 2, 3, RDC_E_ALIGN },
        { pool_start, 0, 2, 3, RDC_E_ALIGN },
        { pool_start - PAGE, PAGE, 2, 3, RDC_E_RANGE },
        { pool_end - PAGE, 2 * PAGE, 2, 3, RDC_E_RANGE },
        { pool_start, -PAGE, 2, 3, RDC_E_RANGE },
        { RDC_PADDR, PAGE, 2, 3, RDC_E_RANGE },
        { RDC_DRAM_START, PAGE, 2, 3, RDC_E_RANGE },
        { pool_start, PAGE, 0, 3, RDC_E_DOMAIN },
        { pool_start, PAGE, 1, 3, RDC_E_DOMAIN },
        { pool_start, PAGE, 4, 3, RDC_E_DOMAIN },
        { pool_start, PAGE, 2, 0, RDC_E_RIGHTS },
        { pool_start, PAGE, 2, 4, RDC_E_RIGHTS },
    };
    int right = 0;
    for (size_t i = 0; i < ARRAY_SIZE(bad); i++) {
        rdc_error_t e = call_owner(manager, OWNER_OPEN, 4, bad[i].a, bad[i].b, bad[i].c, bad[i].d, NULL);
        right += e == bad[i].expected;
    }
    check(right == ARRAY_SIZE(bad), "13 requests with a bad address, length, domain or right are refused");

    seL4_Word h = must_open(pool_start, PAGE, ALL_RIGHTS);
    right = call_owner(manager, OWNER_OPEN, 4, pool_start, 2 * PAGE, 3, 3, NULL) == RDC_E_OVERLAP;
    must_close(h);
    right += call_owner(manager, OWNER_CLOSE, 1, h, 0, 0, 0, NULL) == RDC_E_HANDLE;
    right += call_owner(manager, OWNER_CLOSE, 1, RDC_BUFFERS, 0, 0, 0, NULL) == RDC_E_HANDLE;
    right += call_owner(manager, OWNER_ASSIGN, 2, RDC_MASTER_CPU, 2, 0, 0, NULL) == RDC_E_MASTER;
    right += call_owner(manager, OWNER_ASSIGN, 2, RDC_MASTER_USDHC2, 0, 0, 0, NULL) == RDC_E_DOMAIN;
    right += call_owner(manager, OWNER_ASSIGN, 2, RDC_MASTER_USDHC2, 3, 0, 0, NULL) == RDC_E_MASTER;
    right += call_owner(manager, OWNER_OPEN, 3, pool_start, PAGE, 2, 3, NULL) == RDC_E_CALL;
    right += call_owner(manager, 99, 0, 0, 0, 0, 0, NULL) == RDC_E_CALL;
    check(right == 8, "so are an overlap, a stale handle, the CPU as a device, a move back to the CPU's "
                      "domain, a short message and an unknown call");
}

/* Every capability in the driver's CSpace, seen from outside. */
static int count_slots(process_t *p)
{
    cspacepath_t to;
    ZF_LOGF_IF(vka_cspace_alloc_path(&vka, &to), "slot");
    int n = 0;
    for (seL4_CPtr slot = 1; slot < BIT(p->proc.cspace_size); slot++) {
        if (seL4_CNode_Copy(to.root, to.capPtr, to.capDepth, p->proc.cspace.cptr, slot,
                            p->proc.cspace_size, seL4_AllRights) == seL4_NoError) {
            n++;
            ZF_LOGF_IF(vka_cnode_delete(&to), "delete");
        }
    }
    vka_cspace_free_path(&vka, to);
    return n;
}

static void names(void)
{
    message_t m = command(DRIVER_PEEK, 1, DRIVER_DEVICE_VA + 4 * USDHC_ARGUMENT, 0, 0, 0);
    bool own = m.label == DRIVER_DONE;
    /* Where the owner has the RDC, the driver has its device; the next free
     * address and the RDC's bus address are nothing. */
    message_t a = command(DRIVER_PEEK, 1, DRIVER_NOTHING_VA, 0, 0, 0);
    message_t b = command(DRIVER_PEEK, 1, RDC_PADDR, 0, 0, 0);
    check(own && a.label == seL4_Fault_VMFault && a.mr[seL4_VMFault_Addr] == DRIVER_NOTHING_VA &&
              b.label == seL4_Fault_VMFault && b.mr[seL4_VMFault_Addr] == RDC_PADDR,
          "the driver reads its device's registers, and faults at the RDC's address");

    /* It tries every slot, but for its two endpoints, as a frame. */
    int frames = 0, other = 0;
    for (seL4_CPtr slot = 1; slot < BIT(driver.proc.cspace_size); slot++) {
        if (slot == SEL4UTILS_ENDPOINT_SLOT || slot == driver_owner) {
            continue;
        }
        m = command(DRIVER_FRAME, 1, slot, 0, 0, 0);
        frames += m.mr[0] == seL4_NoError && slot == driver_device && m.mr[1] == USDHC2_PADDR;
        other += m.mr[0] == seL4_NoError && slot != driver_device;
    }
    check(frames == 1 && other == 0 && count_slots(&driver) == 3,
          "it holds 3 capabilities: 2 endpoints and its device's page");

    /* The same count finds the RDC's page where it is, in the owner. */
    check(count_slots(&owner) == 4, "the owner holds 4: 2 endpoints, the RDC's page and the CSU's");
    vka_object_t again, ocram;
    int rdc = vka_alloc_object_at_maybe_dev(&vka, seL4_ARM_SmallPageObject, seL4_PageBits, RDC_PADDR,
                                            true, &again);
    int other_page = vka_alloc_object_at_maybe_dev(&vka, seL4_ARM_SmallPageObject, seL4_PageBits,
                                                   OCRAM_PADDR, true, &ocram);
    check(rdc != 0 && take_device_page(RDC_PADDR) == 0 && other_page == 0,
          "the root task cannot make another capability to the RDC's page");
}

/* A second view of a frame through the CPU's caches, as its next user would have. */
static volatile uint32_t *cached_view(const frame_t *f, seL4_Word bits, seL4_CPtr *cap)
{
    cspacepath_t original, copy;
    vka_cspace_make_path(&vka, f->cap, &original);
    ZF_LOGF_IF(vka_cspace_alloc_path(&vka, &copy) || vka_cnode_copy(&copy, &original, seL4_AllRights), "copy");
    *cap = copy.capPtr;
    void *va = vspace_map_pages(&vspace, cap, NULL, seL4_ReadWrite, 1, bits, 1);
    ZF_LOGF_IF(va == NULL, "map");
    return va;
}

static void caches(void)
{
    const frame_t *buffer = &small[PAGE_BUFFER];
    seL4_CPtr cap;
    volatile uint32_t *cached = cached_view(buffer, seL4_PageBits, &cap);
    fill(cached, PAGE_WORDS, WATCH_EMPTY);
    ZF_LOGF_IF(seL4_ARM_Page_CleanInvalidate_Data(cap, 0, PAGE), "clean");
    all_are(cached, PAGE_WORDS, WATCH_EMPTY); /* into the cache */
    seL4_Word h = must_open(buffer->paddr, PAGE, ALL_RIGHTS);
    device_read(buffer->paddr, CARD_DATA, PAGE_BLOCKS, MODE_SIMPLE);
    must_close(h);
    int stale = 0;
    for (int i = 0; i < PAGE_WORDS; i++) {
        stale += cached[i] == WATCH_EMPTY;
    }
    ZF_LOGF_IF(seL4_ARM_Page_Invalidate_Data(cap, 0, PAGE), "invalidate");
    check(same(cached, reference, PAGE_WORDS), "after a cache invalidation the CPU sees the device's data");
    printf("  before it, %d of %d words were stale\n", stale, PAGE_WORDS);
}

static int compare(const void *a, const void *b)
{
    uint64_t x = *(const uint64_t *)a, y = *(const uint64_t *)b;
    return x < y ? -1 : x > y;
}

#define SAMPLES 1000
static void print_cost(const char *what, uint64_t ticks[SAMPLES])
{
    uint64_t sum = 0;
    for (int i = 0; i < SAMPLES; i++) {
        sum += ticks[i];
    }
    qsort(ticks, SAMPLES, sizeof(ticks[0]), compare);
    printf("time: %s: %d samples, mean %lu ns, min %lu, median %lu, 99%% %lu, max %lu\n", what, SAMPLES,
           (unsigned long)(sum * 125 / SAMPLES), (unsigned long)ticks[0] * 125,
           (unsigned long)ticks[SAMPLES / 2] * 125, (unsigned long)ticks[SAMPLES * 99 / 100] * 125,
           (unsigned long)ticks[SAMPLES - 1] * 125);
}

/* From the manager's call to its answer. A refused call costs the same way
 * there and back, without the RDC. */
static void costs(void)
{
    static uint64_t nothing[SAMPLES], opening[SAMPLES], closing[SAMPLES], checking[SAMPLES];
    bool ok = true;
    for (int i = 0; i < SAMPLES; i++) {
        seL4_Word h;
        uint64_t t0 = counter();
        ok = ok && call_owner(manager, 99, 0, 0, 0, 0, 0, NULL) == RDC_E_CALL;
        uint64_t t1 = counter();
        ok = ok && open_buffer(small[PAGE_BUFFER].paddr, PAGE, ALL_RIGHTS, &h) == RDC_OK;
        uint64_t t2 = counter();
        ok = ok && close_buffer(h) == RDC_OK;
        uint64_t t3 = counter();
        ok = ok && call_owner(manager, OWNER_CHECK, 0, 0, 0, 0, 0, NULL) == RDC_OK;
        uint64_t t4 = counter();
        nothing[i] = t1 - t0;
        opening[i] = t2 - t1;
        closing[i] = t3 - t2;
        checking[i] = t4 - t3;
    }
    check(ok, "1000 times: open, close, and a check of all registers");
    print_cost("a call that does nothing", nothing);
    print_cost("open", opening);
    print_cost("close", closing);
    print_cost("check of all registers", checking);
}

/*
 * Taking a buffer back from a device that is in the middle of a transfer, with
 * a driver that does not help: take the device away from the driver, stop it,
 * see it idle, close the buffer, invalidate the caches, hand the page on.
 */
static void take_back(void)
{
    seL4_Word h = must_open(big.paddr, BIT(20), ALL_RIGHTS);
    const size_t words = BIT(20) / 4;
    seL4_CPtr cap;
    cached_view(&big, seL4_LargePageBits, &cap);
    fill(big.view, words, WATCH_EMPTY);
    clear_records();
    command(DRIVER_START, 4, big.paddr, CARD_DATA, BIT(20) / USDHC_BLOCK, MODE_SIMPLE);
    while (big.view[words / 8] == WATCH_EMPTY) {
    }

    uint64_t t0 = counter();
    ZF_LOGF_IF(vka_cnode_revoke(&device_cap), "revoke");
    uint64_t t1 = counter();
    bool idle = usdhc_stop(device);
    uint64_t t2 = counter();
    size_t reached = words / 8;
    while (reached < words && big.view[reached] != WATCH_EMPTY) {
        reached++;
    }
    /* The buffer is still open: that nothing arrives now is the stop's doing. */
    uint64_t until = counter() + COUNTER_HZ / 10;
    while (counter() < until) {
    }
    check(idle && reached < words && all_are(big.view + reached, words - reached, WATCH_EMPTY),
          "a device stopped in mid-transfer says it is idle, and writes nothing more into its open buffer");
    printf("  %zu of %zu words had arrived\n", reached, words);
    uint64_t t3 = counter();
    must_close(h);
    uint64_t t4 = counter();
    ZF_LOGF_IF(seL4_ARM_Page_Invalidate_Data(cap, 0, BIT(20)), "invalidate");
    uint64_t t5 = counter();
    printf("time: take back 1 MiB, once: device from the driver %lu ns, stop %lu, close %lu, "
           "invalidate %lu\n", (unsigned long)(t1 - t0) * 125, (unsigned long)(t2 - t1) * 125,
           (unsigned long)(t4 - t3) * 125, (unsigned long)(t5 - t4) * 125);

    message_t m = command(DRIVER_PEEK, 1, DRIVER_DEVICE_VA, 0, 0, 0);
    check(m.label == seL4_Fault_VMFault && m.mr[seL4_VMFault_Addr] == DRIVER_DEVICE_VA,
          "the driver has lost the device's registers");
}

/*
 * A device that will not stop: a new driver has it, a transfer runs, and
 * nobody resets it. Retiring its domain has to do without its help.
 */
static void retire(void)
{
    cspacepath_t copy;
    ZF_LOGF_IF(vka_cspace_alloc_path(&vka, &copy) || vka_cnode_copy(&copy, &device_cap, seL4_AllRights),
               "copy");
    map_into(&driver, copy.capPtr, DRIVER_DEVICE_VA, seL4_ReadWrite);

    const size_t words = BIT(20) / 4;
    seL4_Word h = must_open(big.paddr, BIT(20), ALL_RIGHTS), other;
    fill(big.view, words, WATCH_EMPTY);
    clear_records();
    command(DRIVER_START, 4, big.paddr, CARD_DATA, BIT(20) / USDHC_BLOCK, MODE_SIMPLE);
    while (big.view[words / 8] == WATCH_EMPTY) {
    }
    rdc_error_t error = call_owner(manager, OWNER_RETIRE, 1, DEVICE_DOMAIN, 0, 0, 0, NULL);
    size_t reached = words / 8;
    while (reached < words && big.view[reached] != WATCH_EMPTY) {
        reached++;
    }
    bool running = device[USDHC_STATE] & USDHC_STATE_BUSY;
    message_t m = command(DRIVER_FINISH, 0, 0, 0, 0, 0);
    bool content = !(m.mr[DRIVER_STATUS] & (USDHC_STATUS_ERRORS | DRIVER_TIMEOUT));
    uint32_t record = record_after(RECORD_CLOSED_DRAM);
    check(error == RDC_OK && running && content && record & RDC_STATUS_DENIED && reached < words &&
              all_are(big.view + reached, words - reached, WATCH_EMPTY),
          "retired while its device runs on: the device finishes, and the rest of its data goes nowhere");
    printf("  %zu of %zu words had arrived\n", reached, words);
    check(close_buffer(h) == RDC_E_HANDLE &&
              open_buffer(small[PAGE_BUFFER].paddr, PAGE, ALL_RIGHTS, &other) == RDC_E_DOMAIN &&
              stays_out(&small[PAGE_BUFFER], RECORD_CLOSED_DRAM),
          "a retired domain has no buffer and gets no more");
}

void run_checks(void)
{
    dma_buffers();
    descriptors();
    others_memory();
    registers_and_ports();
    untrusted_callers();
    arguments();
    names();
    caches();
    costs();
    take_back();
    retire();
}
