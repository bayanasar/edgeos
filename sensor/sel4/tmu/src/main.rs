// SPDX-License-Identifier: BSD-3-Clause
//! The driver of the chip's own thermal sensor in a protection domain of its
//! own. It holds the thermal unit's register page and nothing else: no clock
//! and no fuses. So the boot loader must leave the unit clocked, and its
//! calibration loaded. It is a client of the timer's domain and the matrix's,
//! and a server to no one.

#![no_std]
#![no_main]

#[cfg(feature = "stand-in")]
mod stand_in;

use core::ptr::NonNull;

use pd_common::{TMU_ID, driver::Driver};
use sel4_microkit::{Never, debug_println, memory_region_symbol, protection_domain};
use sensor_imx_tmu::{ImxTmu, Regs, TRIM};

/// The register page, mapped uncached.
struct Mmio(NonNull<u8>);

impl Regs for Mmio {
    fn read(&mut self, offset: usize) -> u32 {
        assert!(offset <= TRIM && offset.is_multiple_of(4));
        // SAFETY: the page is mapped for this domain alone and the offset is
        // one of the unit's registers.
        unsafe { self.0.as_ptr().add(offset).cast::<u32>().read_volatile() }
    }

    fn write(&mut self, offset: usize, value: u32) {
        assert!(offset <= TRIM && offset.is_multiple_of(4));
        // SAFETY: as above.
        unsafe {
            self.0
                .as_ptr()
                .add(offset)
                .cast::<u32>()
                .write_volatile(value)
        }
    }
}

#[protection_domain]
fn init() -> Never {
    let regs = Mmio(memory_region_symbol!(tmu_regs: *mut u8));
    #[cfg(feature = "stand-in")]
    let regs = stand_in::StandIn::over(regs);
    let mut tmu = ImxTmu::start(regs, TMU_ID, 1);
    debug_println!("tmu: started, calibrated: {}", tmu.calibrated());
    let driver = Driver {
        name: "tmu",
        sensor_id: TMU_ID,
        on_bus: false,
        bus_counts: false,
    };
    driver.run(|clock| tmu.read(clock))
}
