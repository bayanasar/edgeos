// SPDX-License-Identifier: BSD-3-Clause
//! For QEMU only (`qemu.sh`), never for the board: QEMU's machine has no
//! thermal unit, and its registers read 0. This stands in for the four that
//! the driver uses. Once the unit is powered up and enabled, both probes it
//! was told to convert have a result.

use sensor_imx_tmu::{
    Regs, TER, TER_ADC_PD, TER_EN, TPS, TPS_BOTH, TRIM, TRIM_EN_CH, TRITSR, field_shift, ready_bit,
};

/// Degrees at probe 0 and probe 1.
const DEGREES: [u32; 2] = [37, 41];

pub struct StandIn {
    ter: u32,
    tps: u32,
}

impl StandIn {
    /// In place of the unit's registers, which stay untouched.
    pub fn over(_regs: super::Mmio) -> Self {
        StandIn { ter: 0, tps: 0 }
    }
}

impl Regs for StandIn {
    fn read(&mut self, offset: usize) -> u32 {
        match offset {
            TER => self.ter,
            TPS => self.tps,
            TRITSR if self.ter & (TER_EN | TER_ADC_PD) == TER_EN && self.tps == TPS_BOTH => {
                let probe = |n: usize| ready_bit(n) | DEGREES[n] << field_shift(n);
                probe(0) | probe(1)
            }
            TRIM => TRIM_EN_CH,
            _ => 0,
        }
    }

    fn write(&mut self, offset: usize, value: u32) {
        match offset {
            TER => self.ter = value,
            TPS => self.tps = value,
            _ => {}
        }
    }
}
