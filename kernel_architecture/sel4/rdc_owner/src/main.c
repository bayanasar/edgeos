/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * Root task: builds the system in which one component owns the RDC, and runs
 * the tests.
 *
 * It starts the owner and gives it the capabilities to the RDC's and the CSU's
 * pages, keeping no copy and no untyped memory that covers them. When the
 * owner has closed everything, the root task has the SD controller put into a
 * device domain. Only then does it start the untrusted driver.
 *
 * The root task is trusted, like the owner. It decides which memory a device
 * gets and calls the owner as the manager.
 */
#include <stdio.h>
#include <string.h>

#include <allocman/bootstrap.h>
#include <allocman/vka.h>
#include <sel4platsupport/bootinfo.h>
#include <sel4utils/vspace.h>
#include <simple-default/simple-default.h>
#include <utils/util.h>
#include <vka/capops.h>
#include <vka/object.h>

#include "root.h"
#include "usdhc.h"

#define OWNER_RDC_VA 0x2000000000ul

#define ALLOCATOR_STATIC_POOL_SIZE (BIT(seL4_PageBits) * 40)
#define ALLOCATOR_VIRTUAL_POOL_SIZE (BIT(seL4_PageBits) * 400)

vka_t vka;
vspace_t vspace;
process_t owner, driver;
cspacepath_t owner_ep, device_cap;
seL4_CPtr manager, driver_device, driver_owner;
volatile uint32_t *device;
frame_t big, small[SMALL];
uintptr_t pool_start, pool_end;
uint32_t reference[PAGE_WORDS];

static char allocator_mem_pool[ALLOCATOR_STATIC_POOL_SIZE];
static sel4utils_alloc_data_t vspace_data;
static simple_t simple;
static int checks_run, checks_passed;

static void bootstrap(void)
{
    /* The SD controller addresses 4 GiB. Memory above that is passed off as
     * device memory, which the allocator leaves alone: a transfer aimed at a
     * page up there would miss it for the wrong reason. */
    seL4_BootInfo *info = platsupport_get_bootinfo();
    for (seL4_CPtr i = 0; i < info->untyped.end - info->untyped.start; i++) {
        info->untypedList[i].isDevice |= info->untypedList[i].paddr >= BIT(32);
    }
    simple_default_init_bootinfo(&simple, info);
    allocman_t *allocman = bootstrap_use_current_simple(&simple, ALLOCATOR_STATIC_POOL_SIZE,
                                                        allocator_mem_pool);
    ZF_LOGF_IF(allocman == NULL, "allocman");
    allocman_make_vka(&vka, allocman);

    int err = sel4utils_bootstrap_vspace_with_bootinfo_leaky(&vspace, &vspace_data,
                                                             simple_get_pd(&simple), &vka,
                                                             platsupport_get_bootinfo());
    ZF_LOGF_IF(err, "vspace");

    void *vaddr;
    reservation_t res = vspace_reserve_range(&vspace, ALLOCATOR_VIRTUAL_POOL_SIZE,
                                             seL4_AllRights, 1, &vaddr);
    ZF_LOGF_IF(res.res == NULL, "virtual pool");
    bootstrap_configure_virtual_pool(allocman, vaddr, ALLOCATOR_VIRTUAL_POOL_SIZE,
                                     simple_get_pd(&simple));
}

void check(bool ok, const char *what)
{
    checks_run++;
    checks_passed += ok;
    printf("%s: %s\n", ok ? "PASS" : "FAIL", what);
}

/* Prints the verdict and stops. */
void finish(void)
{
    bool ok = checks_run > 0 && checks_passed == checks_run;
    printf("RDC owner: %d/%d checks passed\n", checks_passed, checks_run);
    printf("RDC_OWNER: %s\n", ok ? "PASS" : "FAIL");
    seL4_TCB_Suspend(seL4_CapInitThreadTCB);
}

static cspacepath_t new_slot(void)
{
    cspacepath_t path;
    ZF_LOGF_IF(vka_cspace_alloc_path(&vka, &path), "slot");
    return path;
}

static seL4_CPtr retype(seL4_CPtr untyped, seL4_Word type, seL4_Word bits)
{
    cspacepath_t to = new_slot();
    ZF_LOGF_IF(seL4_Untyped_Retype(untyped, type, bits, to.root, to.dest, to.destDepth, to.offset, 1),
               "retype");
    return to.capPtr;
}

/*
 * Halves the untyped that covers the page until the page is left, and deletes
 * each untyped on the way. Afterwards the frame's capability is the only one
 * to the page, and nothing is left to make another from. The allocator is not
 * told: nobody asks it for device memory.
 */
seL4_CPtr take_device_page(uintptr_t paddr)
{
    static struct {
        seL4_CPtr cap;
        uintptr_t paddr;
        seL4_Word bits;
    } part[256];
    static size_t parts;

    if (parts == 0) {
        seL4_BootInfo *info = platsupport_get_bootinfo();
        for (seL4_CPtr i = 0; i < info->untyped.end - info->untyped.start; i++) {
            if (info->untypedList[i].isDevice) {
                part[parts].cap = info->untyped.start + i;
                part[parts].paddr = info->untypedList[i].paddr;
                part[parts++].bits = info->untypedList[i].sizeBits;
                ZF_LOGF_IF(parts == ARRAY_SIZE(part), "too many device untypeds");
            }
        }
    }
    for (size_t i = 0; i < parts; i++) {
        if (paddr < part[i].paddr || paddr - part[i].paddr >= BIT(part[i].bits)) {
            continue;
        }
        while (part[i].bits > seL4_PageBits) {
            seL4_Word bits = part[i].bits - 1;
            seL4_CPtr low = retype(part[i].cap, seL4_UntypedObject, bits);
            seL4_CPtr high = retype(part[i].cap, seL4_UntypedObject, bits);
            ZF_LOGF_IF(seL4_CNode_Delete(seL4_CapInitThreadCNode, part[i].cap, seL4_WordBits), "delete");
            ZF_LOGF_IF(parts == ARRAY_SIZE(part), "too many parts");
            bool upper = paddr >= part[i].paddr + BIT(bits);
            part[parts].cap = upper ? low : high;
            part[parts].paddr = part[i].paddr + (upper ? 0 : BIT(bits));
            part[parts++].bits = bits;
            part[i].cap = upper ? high : low;
            part[i].paddr += upper ? BIT(bits) : 0;
            part[i].bits = bits;
        }
        seL4_CPtr frame = retype(part[i].cap, seL4_ARM_SmallPageObject, 0);
        ZF_LOGF_IF(seL4_CNode_Delete(seL4_CapInitThreadCNode, part[i].cap, seL4_WordBits), "delete");
        part[i] = part[--parts];
        seL4_ARM_Page_GetAddress_t at = seL4_ARM_Page_GetAddress(frame);
        ZF_LOGF_IF(at.error || at.paddr != paddr, "not the page asked for");
        return frame;
    }
    return 0;
}

volatile uint32_t *map_uncached(seL4_CPtr cap, seL4_Word bits)
{
    void *va = vspace_map_pages(&vspace, &cap, NULL, seL4_ReadWrite, 1, bits, 0);
    ZF_LOGF_IF(va == NULL, "map");
    return va;
}

/* A second, uncached view of a page that is mapped at `va` in `space`, with
 * what the caches hold of it written back first. */
frame_t alias_of(vspace_t *space, void *va)
{
    cspacepath_t original, copy = new_slot();
    vka_cspace_make_path(&vka, vspace_get_cap(space, va), &original);
    ZF_LOGF_IF(seL4_ARM_Page_CleanInvalidate_Data(original.capPtr, 0, BIT(seL4_PageBits)), "clean");
    ZF_LOGF_IF(vka_cnode_copy(&copy, &original, seL4_AllRights), "copy");
    seL4_ARM_Page_GetAddress_t at = seL4_ARM_Page_GetAddress(copy.capPtr);
    ZF_LOGF_IF(at.error, "address");
    return (frame_t) { copy.capPtr, at.paddr, map_uncached(copy.capPtr, seL4_PageBits) };
}

/* Untyped memory gives its addresses in order: the 2 MiB frame, then the rest. */
static void make_pool(void)
{
    vka_object_t untyped;
    ZF_LOGF_IF(vka_alloc_untyped(&vka, POOL_BITS, &untyped), "pool");
    pool_start = vka_object_paddr(&vka, &untyped);
    pool_end = pool_start + BIT(POOL_BITS);
    ZF_LOGF_IF(pool_end > BIT(32), "pool out of the device's reach");
    big.cap = retype(untyped.cptr, seL4_ARM_LargePageObject, 0);
    big.paddr = pool_start;
    big.view = map_uncached(big.cap, seL4_LargePageBits);
    for (int i = 0; i < SMALL; i++) {
        small[i].cap = retype(untyped.cptr, seL4_ARM_SmallPageObject, 0);
        small[i].paddr = pool_start + BIT(seL4_LargePageBits) + i * BIT(seL4_PageBits);
        small[i].view = map_uncached(small[i].cap, seL4_PageBits);
        ZF_LOGF_IF(seL4_ARM_Page_GetAddress(small[i].cap).paddr != small[i].paddr, "address");
    }
}

/* Uncached: all that is shared here is device registers and memory that a device writes. */
void map_into(process_t *p, seL4_CPtr frame, seL4_Word va, seL4_CapRights_t rights)
{
    for (int level = 0; level < 4; level++) {
        int err = seL4_ARM_Page_Map(frame, p->proc.pd.cptr, va, rights,
                                    seL4_ARM_ExecuteNever);
        if (err == seL4_NoError) {
            return;
        }
        ZF_LOGF_IF(err != seL4_FailedLookup, "map into process: %d", err);
        vka_object_t pt;
        ZF_LOGF_IF(vka_alloc_page_table(&vka, &pt), "page table");
        err = seL4_ARM_PageTable_Map(pt.cptr, p->proc.pd.cptr, va, seL4_ARM_Default_VMAttributes);
        ZF_LOGF_IF(err, "map page table: %d", err);
    }
    ZF_LOGF("no page table left to add");
}

/* Maps a copy of the frame's capability, which stays with the root task. */
static void share(process_t *p, seL4_CPtr frame, seL4_Word va, seL4_CapRights_t rights)
{
    cspacepath_t original, copy = new_slot();
    vka_cspace_make_path(&vka, frame, &original);
    ZF_LOGF_IF(vka_cnode_copy(&copy, &original, rights), "copy");
    map_into(p, copy.capPtr, va, rights);
}

static void configure(process_t *p, const char *image, uint8_t priority)
{
    sel4utils_process_config_t config = process_config_default_simple(&simple, image, priority);
    config.one_level_cspace_size_bits = 4; /* 16 slots, few enough to try each */
    ZF_LOGF_IF(sel4utils_configure_process_custom(&p->proc, &vka, &vspace, config), "%s", image);
    p->ep = p->proc.fault_endpoint.cptr;
    p->reply = new_slot();
    /* Keep the process's own allocations away from what it is given. */
    reservation_t r = vspace_reserve_range_at(&p->proc.vspace, (void *)DRIVER_DEVICE_VA, BIT(23),
                                              seL4_ReadWrite, 0);
    ZF_LOGF_IF(r.res == NULL, "reserve");
}

/* The capabilities that sel4utils gives every process are more than either
 * needs. Its TCB goes once it runs, since its runtime uses it to start. */
static void drop(process_t *p, seL4_CPtr slot)
{
    ZF_LOGF_IF(seL4_CNode_Delete(p->proc.cspace.cptr, slot, p->proc.cspace_size), "drop");
}

static void spawn(process_t *p, int argc, char *argv[])
{
    drop(p, SEL4UTILS_CNODE_SLOT);
    drop(p, SEL4UTILS_PD_SLOT);
    drop(p, SEL4UTILS_ASID_POOL_SLOT);
    ZF_LOGF_IF(sel4utils_spawn_process_v(&p->proc, &vka, &vspace, argc, argv, 1), "spawn");
}

static seL4_CPtr move_to(process_t *p, seL4_CPtr cap)
{
    cspacepath_t path;
    vka_cspace_make_path(&vka, cap, &path);
    seL4_CPtr slot = sel4utils_move_cap_to_process(&p->proc, path, NULL);
    ZF_LOGF_IF(slot == 0, "move");
    return slot;
}

static void start_owner(void)
{
    configure(&owner, "rdc_owner", seL4_MaxPrio - 1);
    vka_object_t ep;
    ZF_LOGF_IF(vka_alloc_endpoint(&vka, &ep), "endpoint");
    vka_cspace_make_path(&vka, ep.cptr, &owner_ep);
    cspacepath_t badged = new_slot();
    ZF_LOGF_IF(vka_cnode_mint(&badged, &owner_ep, CALL_ONLY, OWNER_BADGE_MANAGER), "mint");
    manager = badged.capPtr;

    /* Moved, not copied: the owner's are the only ones. */
    seL4_CPtr rdc = take_device_page(RDC_PADDR), csu = take_device_page(CSU_PADDR);
    ZF_LOGF_IF(rdc == 0 || csu == 0, "no RDC or CSU page");
    map_into(&owner, rdc, OWNER_RDC_VA, seL4_ReadWrite);
    move_to(&owner, rdc);
    move_to(&owner, csu);
    seL4_CPtr slot = sel4utils_mint_cap_to_process(&owner.proc, owner_ep, seL4_CanRead, 0);
    ZF_LOGF_IF(slot == 0, "endpoint");
#ifdef RDC_WATCH
    share(&owner, big.cap, WATCH_BUFFER_VA, seL4_CanRead);
#endif

    char strings[4][WORD_STRING_SIZE];
    char *argv[4];
    sel4utils_create_word_args(strings, argv, 4, slot, OWNER_RDC_VA, pool_start, pool_end);
    spawn(&owner, 4, argv);
}

rdc_error_t call_owner(seL4_CPtr as, seL4_Word call, seL4_Word length, seL4_Word a, seL4_Word b,
                       seL4_Word c, seL4_Word d, message_t *answer)
{
    seL4_SetMR(0, a);
    seL4_SetMR(1, b);
    seL4_SetMR(2, c);
    seL4_SetMR(3, d);
    seL4_MessageInfo_t info = seL4_Call(as, seL4_MessageInfo_new(call, 0, 0, length));
    if (answer) {
        answer->length = seL4_MessageInfo_get_length(info);
        for (seL4_Word i = 0; i < answer->length && i < ARRAY_SIZE(answer->mr); i++) {
            answer->mr[i] = seL4_GetMR(i);
        }
    }
    return seL4_MessageInfo_get_label(info);
}

rdc_error_t open_buffer(uintptr_t paddr, seL4_Word bytes, seL4_Word rights, seL4_Word *handle)
{
    message_t answer;
    rdc_error_t error = call_owner(manager, OWNER_OPEN, 4, paddr, bytes, DEVICE_DOMAIN, rights,
                                   &answer);
    *handle = answer.mr[0];
    return error;
}

rdc_error_t close_buffer(seL4_Word handle)
{
    return call_owner(manager, OWNER_CLOSE, 1, handle, 0, 0, 0, NULL);
}

/* The driver's next call or fault. */
static message_t wait_for_driver(void)
{
    seL4_MessageInfo_t info = seL4_Recv(driver.ep, NULL);
    message_t m = {
        .label = seL4_MessageInfo_get_label(info),
        .length = seL4_MessageInfo_get_length(info),
    };
    for (seL4_Word i = 0; i < m.length && i < ARRAY_SIZE(m.mr); i++) {
        m.mr[i] = seL4_GetMR(i);
    }
    ZF_LOGF_IF(vka_cnode_saveCaller(&driver.reply), "save caller");
    return m;
}

message_t command(seL4_Word cmd, seL4_Word length, seL4_Word a, seL4_Word b, seL4_Word c,
                  seL4_Word d)
{
    seL4_SetMR(0, a);
    seL4_SetMR(1, b);
    seL4_SetMR(2, c);
    seL4_SetMR(3, d);
    seL4_Send(driver.reply.capPtr, seL4_MessageInfo_new(cmd, 0, 0, length));
    message_t m = wait_for_driver();
    if (m.label == seL4_Fault_VMFault || m.label == seL4_Fault_CapFault) {
        /* Step over the access or the system call, so that the same driver can go on. */
        ZF_LOGF_IF(vka_cnode_delete(&driver.reply), "drop reply");
        seL4_UserContext regs;
        ZF_LOGF_IF(seL4_TCB_ReadRegisters(driver.proc.thread.tcb.cptr, 0, 0,
                                          sizeof(regs) / sizeof(seL4_Word), &regs), "read registers");
        regs.pc += 4;
        ZF_LOGF_IF(seL4_TCB_WriteRegisters(driver.proc.thread.tcb.cptr, 1, 0,
                                           sizeof(regs) / sizeof(seL4_Word), &regs), "resume");
        ZF_LOGF_IF(wait_for_driver().label != DRIVER_DONE, "driver lost");
    } else {
        ZF_LOGF_IF(m.label != DRIVER_DONE, "driver faulted: %lu", (unsigned long)m.label);
    }
    return m;
}

static void start_driver(void)
{
    configure(&driver, "rdc_driver", seL4_MaxPrio - 2);

    /* The driver's copy of the device's page is mapped and then its own. The
     * original stays, so that the device can be taken away. */
    cspacepath_t copy = new_slot();
    ZF_LOGF_IF(vka_cnode_copy(&copy, &device_cap, seL4_AllRights), "copy");
    map_into(&driver, copy.capPtr, DRIVER_DEVICE_VA, seL4_ReadWrite);
    driver_device = move_to(&driver, copy.capPtr);
    share(&driver, small[PAGE_BUFFER].cap, DRIVER_BUFFER_VA, seL4_ReadWrite);
    share(&driver, small[PAGE_TABLE].cap, DRIVER_TABLE_VA, seL4_ReadWrite);
    driver_owner = sel4utils_mint_cap_to_process(&driver.proc, owner_ep, CALL_ONLY,
                                                 OWNER_BADGE_DRIVER(DEVICE_DOMAIN));
    ZF_LOGF_IF(driver_owner == 0, "endpoint");

    char strings[3][WORD_STRING_SIZE];
    char *argv[3];
    sel4utils_create_word_args(strings, argv, 3, (seL4_Word)SEL4UTILS_ENDPOINT_SLOT, driver_owner,
                               small[PAGE_TABLE].paddr);
    spawn(&driver, 3, argv);
    ZF_LOGF_IF(wait_for_driver().label != DRIVER_READY, "driver did not start");
    drop(&driver, SEL4UTILS_TCB_SLOT);
}

transfer_t device_read(uintptr_t paddr, uint32_t card_block, uint32_t blocks, seL4_Word mode)
{
    message_t m = command(DRIVER_READ, 4, paddr, card_block, blocks, mode);
    return (transfer_t) { m.mr[DRIVER_STATUS], m.mr[DRIVER_ADMA_ERROR], m.mr[DRIVER_TICKS] };
}

bool transfer_ok(transfer_t t)
{
    return !(t.status & (USDHC_STATUS_ERRORS | DRIVER_TIMEOUT));
}

void fill(volatile uint32_t *p, size_t words, uint32_t value)
{
    for (size_t i = 0; i < words; i++) {
        p[i] = value;
    }
}

bool all_are(volatile const uint32_t *p, size_t words, uint32_t value)
{
    for (size_t i = 0; i < words; i++) {
        if (p[i] != value) {
            return false;
        }
    }
    return true;
}

bool same(volatile const uint32_t *p, const uint32_t *q, size_t words)
{
    for (size_t i = 0; i < words; i++) {
        if (p[i] != q[i]) {
            return false;
        }
    }
    return true;
}

/* What the card holds, read without DMA: the reference for every transfer. */
static void read_reference(void)
{
    volatile uint32_t *view = small[PAGE_BUFFER].view;
    fill(view, PAGE_WORDS, WATCH_EMPTY);
    message_t m = command(DRIVER_PIO, 2, CARD_ZEROS, 1, 0, 0);
    ZF_LOGF_IF(m.mr[DRIVER_STATUS] & (USDHC_STATUS_ERRORS | DRIVER_TIMEOUT), "no card: %#lx",
               (unsigned long)m.mr[DRIVER_STATUS]);
    ZF_LOGF_IF(!all_are(view, USDHC_BLOCK / 4, 0) || view[USDHC_BLOCK / 4] != WATCH_EMPTY,
               "card block %#x is not zeros", CARD_ZEROS);
    m = command(DRIVER_PIO, 2, CARD_DATA, PAGE_WORDS * 4 / USDHC_BLOCK, 0, 0);
    ZF_LOGF_IF(m.mr[DRIVER_STATUS] & (USDHC_STATUS_ERRORS | DRIVER_TIMEOUT), "card");
    for (int i = 0; i < PAGE_WORDS; i++) {
        reference[i] = view[i];
        ZF_LOGF_IF(reference[i] == WATCH_EMPTY, "the card's data holds the test pattern");
    }
    printf("card block %#x: %08x %08x %08x %08x\n", CARD_DATA, reference[0], reference[1],
           reference[2], reference[3]);
}

int main(void)
{
    bootstrap();
    printf("RDC owner: seL4 root task on %s\n", RDC_PLATFORM);
    make_pool();
    printf("memory for devices: [%#lx, %#lx)\n", (unsigned long)pool_start, (unsigned long)pool_end);

    start_owner();
    message_t m;
    rdc_error_t error = call_owner(manager, OWNER_CHECK, 0, 0, 0, 0, 0, &m);
    drop(&owner, SEL4UTILS_TCB_SLOT);
    if (error) {
        printf("first difference: register %#lx should be %#lx, is %#lx\n", (unsigned long)m.mr[0],
               (unsigned long)m.mr[1], (unsigned long)m.mr[2]);
        printf("RDC_OWNER: REFUSED, error %d: no driver was started\n", error);
        seL4_TCB_Suspend(seL4_CapInitThreadTCB);
    }

    /* The device reaches all of memory until it is in a domain of its own, so
     * nobody gets it before that. */
    error = call_owner(manager, OWNER_ASSIGN, 2, RDC_MASTER_USDHC2, DEVICE_DOMAIN, 0, 0, NULL);
    ZF_LOGF_IF(error, "assign: %d", error);
    seL4_CPtr page = take_device_page(USDHC2_PADDR);
    ZF_LOGF_IF(page == 0, "no uSDHC2 page");
    vka_cspace_make_path(&vka, page, &device_cap);
    device = map_uncached(page, seL4_PageBits);
    start_driver();
    read_reference();

#ifdef RDC_WATCH
    run_inflight();
#else
    run_checks();
#endif
    finish();
    return 0;
}
