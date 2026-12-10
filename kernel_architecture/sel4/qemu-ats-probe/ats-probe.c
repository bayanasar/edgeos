/*
 * ats-probe: a PCI device that sends its IOMMU address translation
 * requests, as a PCIe device with ATS would, and reports the answers.
 *
 * No QEMU device can send an ATS translation request to the RISC-V IOMMU:
 * QEMU 10.0 has no PCI interface for one, and the one later releases add,
 * pci_ats_request_translation(), the RISC-V IOMMU does not implement. The
 * IOMMU model does handle such a request, as a translation with no access
 * flags (IOMMU_NONE), and refuses it when the device context's EN_ATS is
 * clear. This device makes exactly that translation call. It skips the
 * PCIe ATS capability on purpose: a device that does not follow the rules
 * is what the IOMMU must refuse.
 *
 * Registers, BAR0, 4 KiB, 64-bit:
 *   0x00 ID       RO  0x41545350 ("ATSP")
 *   0x08 IOVA     RW  address to translate
 *   0x10 REQUEST  WO  any write sends a translation request for IOVA
 *   0x18 PERM     RO  permission granted: 0 none, 1 read, 2 write, 3 both
 *   0x20 ADDR     RO  physical address of the page that holds IOVA, as
 *                     an ATS completion gives it; 0 when refused
 *   0x28 COUNT    RO  requests sent
 *
 * This file is BSD-3-Clause. It is only useful built into QEMU, and a
 * QEMU built with it is under the GPL, version 2, as QEMU as a whole is.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "qemu/osdep.h"
#include "hw/pci/pci_device.h"
#include "exec/memory.h"
#include "qemu/module.h"

#define TYPE_ATS_PROBE "ats-probe"
OBJECT_DECLARE_SIMPLE_TYPE(AtsProbeState, ATS_PROBE)

#define ATS_PROBE_ID 0x41545350ULL

enum {
    REG_ID = 0x00,
    REG_IOVA = 0x08,
    REG_REQUEST = 0x10,
    REG_PERM = 0x18,
    REG_ADDR = 0x20,
    REG_COUNT = 0x28,
};

struct AtsProbeState {
    PCIDevice parent_obj;
    MemoryRegion mmio;
    uint64_t iova;
    uint64_t perm;
    uint64_t addr;
    uint64_t count;
};

static void ats_probe_request(AtsProbeState *s)
{
    AddressSpace *as = pci_device_iommu_address_space(PCI_DEVICE(s));
    IOMMUMemoryRegion *mr = memory_region_get_iommu(as->root);
    IOMMUTLBEntry e = { .perm = IOMMU_NONE };

    if (mr) {
        IOMMUMemoryRegionClass *imrc = memory_region_get_iommu_class_nocheck(mr);
        int idx = memory_region_iommu_attrs_to_index(mr, MEMTXATTRS_UNSPECIFIED);
        e = imrc->translate(mr, s->iova, IOMMU_NONE, idx);
    }
    s->perm = e.perm & IOMMU_RW;
    s->addr = s->perm ? e.translated_addr & ~e.addr_mask : 0;
    s->count++;
}

static uint64_t ats_probe_read(void *opaque, hwaddr off, unsigned size)
{
    AtsProbeState *s = opaque;

    switch (off) {
    case REG_ID:
        return ATS_PROBE_ID;
    case REG_IOVA:
        return s->iova;
    case REG_PERM:
        return s->perm;
    case REG_ADDR:
        return s->addr;
    case REG_COUNT:
        return s->count;
    default:
        return 0;
    }
}

static void ats_probe_write(void *opaque, hwaddr off, uint64_t val,
                            unsigned size)
{
    AtsProbeState *s = opaque;

    switch (off) {
    case REG_IOVA:
        s->iova = val;
        break;
    case REG_REQUEST:
        ats_probe_request(s);
        break;
    default:
        break;
    }
}

static const MemoryRegionOps ats_probe_ops = {
    .read = ats_probe_read,
    .write = ats_probe_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 8, .max_access_size = 8 },
    .impl = { .min_access_size = 8, .max_access_size = 8 },
};

static void ats_probe_realize(PCIDevice *pdev, Error **errp)
{
    AtsProbeState *s = ATS_PROBE(pdev);

    memory_region_init_io(&s->mmio, OBJECT(s), &ats_probe_ops, s,
                          "ats-probe-mmio", 4096);
    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio);
}

static void ats_probe_class_init(ObjectClass *klass, void *data)
{
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = ats_probe_realize;
    k->vendor_id = 0x1234;
    k->device_id = 0xa75e;
    k->class_id = PCI_CLASS_OTHERS;
}

static const TypeInfo ats_probe_info = {
    .name = TYPE_ATS_PROBE,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(AtsProbeState),
    .class_init = ats_probe_class_init,
    .interfaces = (InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void ats_probe_register_types(void)
{
    type_register_static(&ats_probe_info);
}

type_init(ats_probe_register_types)
