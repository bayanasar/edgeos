/* SPDX-License-Identifier: BSD-3-Clause */
/*
 * The RDC (Resource Domain Controller) of the i.MX 8M Plus, as a filter for
 * DMA: which registers the owner writes, and what it agrees to write.
 *
 * Every bus master belongs to one of 4 domains. The CPU cores are in domain 0
 * and the Cortex-M7 in domain 1, which leaves domains 2 and 3 for devices.
 * rdc_start() closes everything to domains 1 to 3: all peripheral slots, all
 * memory ports and all of DRAM. rdc_open() then opens one buffer of whole
 * pages in DRAM to one device domain. There are 8 regions for DRAM; one keeps
 * DRAM closed, so at most 7 buffers are open at a time, for all devices.
 *
 * Nothing here knows seL4, so that the host tests run the same code. They
 * bring their own rdc_read() and rdc_write().
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define RDC_PADDR 0x303D0000ul
#define CSU_PADDR 0x303E0000ul

#define RDC_VERSION   0x000u
#define RDC_MASTER(n) (0x200u + 4u * (n)) /* MDA: the domain of a bus master */
#define RDC_SLOT(n)   (0x400u + 4u * (n)) /* PDAP: who may reach a peripheral */
#define RDC_START(n)  (0x800u + 16u * (n)) /* MRSA: a memory region's start */
#define RDC_END(n)    (0x804u + 16u * (n)) /* MREA: its end, not included */
#define RDC_CONTROL(n) (0x808u + 16u * (n)) /* MRC: its rights, and its enable bit */
#define RDC_STATUS(n) (0x80Cu + 16u * (n)) /* MRVS: the first access it refused */

#define RDC_VERSION_VALUE 0x04D72284u
#define RDC_MASTERS 40u
#define RDC_SLOTS   112u
#define RDC_SLOT_RDC 29u
/* Regions 68 to 76 belong to the audio block. Touching their registers while
 * that block has no power stops the whole bus, so they are left alone. */
#define RDC_REGIONS 68u

#define RDC_CONTROL_ENABLE 0x40000000u
#define RDC_STATUS_DENIED  0x10u
#define RDC_STATUS_DOMAIN(s) ((s) & 3u)

/* DRAM's 8 regions. Where regions overlap the lower number wins, so the last
 * one closes all of DRAM and the 7 before it are buffers. */
#define RDC_BUFFER_FIRST 39u
#define RDC_BUFFERS      7u
#define RDC_DRAM_CLOSED  46u
#define RDC_DRAM_START 0x40000000ull
#define RDC_DRAM_END   0x1C0000000ull
#define RDC_PAGE       0x1000ull

/* The other memory ports; region n closes port n. */
#define RDC_PORTS 11u
extern const uint8_t rdc_port_region[RDC_PORTS];

#define RDC_DOMAINS    4u
#define RDC_CPU_DOMAIN 0u
#define RDC_M7_DOMAIN  1u

/* The bus masters that may be put into a device domain: the 2 that the RDC was
 * seen to keep out of DRAM, when set by hand from U-Boot. Only USDHC2 has run
 * under this owner; USDHC3 has to be tried with it before anyone relies on that. */
#define RDC_MASTER_CPU    0u
#define RDC_MASTER_M7     1u
#define RDC_MASTER_USDHC2 16u
#define RDC_MASTER_USDHC3 17u

/* What a device may do with a buffer, as the control register has it. */
#define RDC_DEVICE_WRITES 1u
#define RDC_DEVICE_READS  2u

typedef enum {
    RDC_OK = 0,
    RDC_E_HARDWARE, /* the RDC is not the one we know, or did not take a value */
    RDC_E_STOPPED,  /* it failed earlier; nothing is granted any more */
    RDC_E_CALLER,   /* this caller may not do this */
    RDC_E_CALL,     /* no such call, or a message of the wrong length */
    RDC_E_MASTER,
    RDC_E_DOMAIN,
    RDC_E_RIGHTS,
    RDC_E_ALIGN,
    RDC_E_RANGE,    /* outside the memory that may be given to devices */
    RDC_E_OVERLAP,  /* a page of it is open already */
    RDC_E_FULL,
    RDC_E_HANDLE,
} rdc_error_t;

/* The violation record: the 7 buffers, closed DRAM, then the other ports. */
#define RDC_RECORDS (RDC_BUFFERS + 1u + RDC_PORTS)

/* The hardware, or the host test's model of it. */
uint32_t rdc_read(uint32_t offset);
void rdc_write(uint32_t offset, uint32_t value);

/* Closes everything to the device domains and reads it back. Only memory in
 * [pool_start, pool_end) can ever be opened. Call it once, before any driver
 * that is not trusted runs. */
rdc_error_t rdc_start(uint64_t pool_start, uint64_t pool_end);

/* Compares every register that the owner has set with what it set. After a
 * difference it closes everything and grants nothing more. */
rdc_error_t rdc_check(void);

/* The first register that did not hold what it should; expected equals found if none. */
typedef struct {
    uint32_t offset, expected, found;
} rdc_difference_t;
rdc_difference_t rdc_first_difference(void);

/* Puts a bus master into a device domain, for good: until the next reset. */
rdc_error_t rdc_assign(uint64_t master, uint64_t domain);

/* Opens [start, start + length) to a device domain. */
rdc_error_t rdc_open(uint64_t start, uint64_t length, uint64_t domain, uint64_t rights,
                     uint64_t *handle);

/* Closes a buffer. The RDC lets no transfer in that it checks after this; the
 * device may still be running, so stop it before the page is opened again. */
rdc_error_t rdc_close(uint64_t handle);

/* For a device that will not stop: closes all buffers of its domain, and opens
 * none to that domain again until the next reset. */
rdc_error_t rdc_retire(uint64_t domain);

/* Reads the violation records, and clears them if asked to. */
rdc_error_t rdc_violations(uint32_t record[RDC_RECORDS], bool clear);

/* The address in a violation record of a buffer or of closed DRAM. */
static inline uint64_t rdc_violation_address(uint32_t status)
{
    return RDC_DRAM_START + 2ull * (status & 0xFFFFFFE0u);
}
