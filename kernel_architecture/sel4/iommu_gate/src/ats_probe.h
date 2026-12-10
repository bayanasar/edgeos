/*
 * ats-probe: a test device, built into the gate's QEMU, that sends address
 * translation requests (PCIe ATS) to the IOMMU and reports the answers.
 * See ../qemu-ats-probe/ats-probe.c.
 */
#pragma once

#include <stdint.h>

#define ATS_PROBE_VENDOR 0x1234
#define ATS_PROBE_DEVICE 0xa75e

typedef struct {
    volatile uint8_t *regs;
} ats_probe_t;

typedef struct {
    uint64_t perm; /* 0 refused; 1 read, 2 write, 3 both */
    uint64_t addr; /* the physical address of the page, 0 when refused */
} ats_answer_t;

int ats_probe_init(ats_probe_t *p, void *regs);

/* Send one translation request for iova; returns -1, with a zeroed, if
 * the device did not send it. */
int ats_probe_request(ats_probe_t *p, uint64_t iova, ats_answer_t *a);
