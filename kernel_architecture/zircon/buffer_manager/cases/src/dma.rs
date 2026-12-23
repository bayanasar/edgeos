// SPDX-License-Identifier: BSD-3-Clause
//! What a stub BTI leaves open, shown with QEMU's `edu` device, which copies between its own 4 KiB
//! and any physical address that its driver names.
//!
//! x86 only, because it finds the device through the PCI configuration ports. Nothing else drives
//! PCI here.

use crate::clients::Env;
use crate::report::Report;
use crate::rig::{Construction, Rig, after, far, page};
use buffer_manager::Error;
use std::arch::asm;
use zx::{BtiOptions, CachePolicy, MonotonicDuration, NullableHandle, Status, VmarFlags, Vmo};

const EDU: u32 = 0x11e8_1234;
const CONFIG_ADDRESS: u16 = 0xcf8;
const CONFIG_DATA: u16 = 0xcfc;
const COMMAND: u32 = 0x04;
const BAR0: u32 = 0x10;
const BAR0_LEN: usize = 1 << 20;
const DMA_SOURCE: usize = 0x80;
const DMA_TARGET: usize = 0x88;
const DMA_COUNT: usize = 0x90;
const DMA_COMMAND: usize = 0x98;
const START: u64 = 1;
const TO_MEMORY: u64 = 2;
const DEVICE_BUFFER: u64 = 0x4_0000;

/// What the device writes, and what the buffer's next owner writes.
const FORGED: u64 = 0x0c;
const MARKER: u64 = 0x0b;

fn config_read(device: u32, register: u32) -> u32 {
    let mut value;
    // SAFETY: this process was given these ports, and only this thread uses them.
    unsafe {
        let address = 0x8000_0000 | device << 11 | register;
        asm!("out dx, eax", in("dx") CONFIG_ADDRESS, in("eax") address);
        asm!("in eax, dx", in("dx") CONFIG_DATA, out("eax") value);
    }
    value
}

fn config_write(device: u32, register: u32, value: u32) {
    // SAFETY: as in `config_read`.
    unsafe {
        let address = 0x8000_0000 | device << 11 | register;
        asm!("out dx, eax", in("dx") CONFIG_ADDRESS, in("eax") address);
        asm!("out dx, eax", in("dx") CONFIG_DATA, in("eax") value);
    }
}

struct Edu {
    registers: *mut u8,
}

impl Edu {
    fn find(env: &Env) -> Result<Option<Self>, Status> {
        // SAFETY: the call takes no pointers.
        Status::ok(unsafe {
            zx::sys::zx_ioports_request(env.ioports.raw_handle(), CONFIG_ADDRESS, 8)
        })?;
        let Some(device) = (0..32).find(|device| config_read(*device, 0) == EDU) else {
            return Ok(None);
        };
        // Memory accesses and bus mastering on.
        config_write(device, COMMAND, config_read(device, COMMAND) | 0b110);
        let base = (config_read(device, BAR0) & !0xf) as usize;
        let mut handle = 0;
        // SAFETY: the call writes one handle, which is this process's then.
        let registers = unsafe {
            Status::ok(zx::sys::zx_vmo_create_physical(
                env.mmio.raw_handle(),
                base,
                BAR0_LEN,
                &mut handle,
            ))?;
            Vmo::from(NullableHandle::from_raw(handle))
        };
        registers.set_cache_policy(CachePolicy::UnCachedDevice)?;
        let flags = VmarFlags::PERM_READ | VmarFlags::PERM_WRITE;
        let root = fuchsia_runtime::vmar_root_self();
        let address = root.map(0, &registers, 0, BAR0_LEN, flags)?;
        Ok(Some(Self { registers: address as *mut u8 }))
    }

    /// Copies a page and waits for it.
    fn copy(&self, source: u64, target: u64, direction: u64) -> Result<(), Status> {
        let register = |offset: usize| {
            // SAFETY: the offsets are inside the mapping, which stays for good.
            unsafe { self.registers.add(offset).cast::<u64>() }
        };
        let command = START | direction;
        for (offset, value) in [
            (DMA_SOURCE, source),
            (DMA_TARGET, target),
            (DMA_COUNT, page() as u64),
            (DMA_COMMAND, command),
        ] {
            // SAFETY: as above, and the device takes 8-byte accesses here.
            unsafe { register(offset).write_volatile(value) };
        }
        let deadline = after(5_000);
        // SAFETY: as above.
        while unsafe { register(DMA_COMMAND).read_volatile() } & START != 0 {
            if zx::MonotonicInstant::get() > deadline {
                return Err(Status::TIMED_OUT);
            }
            MonotonicDuration::from_millis(1).sleep();
        }
        Ok(())
    }
}

/// A device writes to a buffer that was unpinned, taken back and granted to somebody else.
pub fn run(env: &Env, report: &mut Report) -> Result<(), Error> {
    let Some(edu) = Edu::find(env)? else {
        crate::say(format_args!("ZBUF-NOTE|no edu device, so the DMA check did not run"));
        return Ok(());
    };
    let access = BtiOptions::PERM_READ | BtiOptions::PERM_WRITE;
    let bti = env.bti()?;
    let pin = |vmo: &Vmo| -> Result<_, Status> {
        let mut address = [0];
        let pinned = bti.pin(access, vmo, 0, page() as u64, &mut address)?;
        Ok((pinned, address[0] as u64))
    };

    // The device's own buffer gets the pattern to write.
    let forged: Vec<u8> =
        (0..page() as u64 / 8).flat_map(|i| wire::word(FORGED, i).to_le_bytes()).collect();
    let source = Vmo::create_contiguous(&bti, page(), 0)?;
    source.write(&forged, 0)?;
    let (pinned, address) = pin(&source)?;
    edu.copy(address, DEVICE_BUFFER, 0)?;
    // SAFETY: the device is done with it.
    unsafe { pinned.unpin()? };

    // The device has the buffer first, and its driver keeps the address.
    let mut rig = Rig::new(env, Construction::Mapped, page())?;
    let buffer = rig.fixed.as_ref().ok_or(Status::BAD_STATE)?;
    let (pinned, address) = pin(buffer)?;
    edu.copy(DEVICE_BUFFER, address, TO_MEMORY)?;
    let landed = buffer.read_to_vec::<u8>(0, page() as u64)? == forged;
    report.expect("the device writes its own grant", landed, "");
    // SAFETY: what happens if the device is not done with it is the point of this check.
    unsafe { pinned.unpin()? };

    let new = rig.grant(rig.next_id, far())?;
    rig.fill(&rig.next, new, MARKER);
    edu.copy(DEVICE_BUFFER, address, TO_MEMORY)?;
    let damage = rig.damage(&rig.next, new, MARKER);
    let shown = damage == page() as u64 / 8;
    report.control(
        "a stub BTI lets it write after the unpin",
        shown,
        format_args!("{damage} words"),
    );
    Ok(())
}
