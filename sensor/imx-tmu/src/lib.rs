// SPDX-License-Identifier: BSD-3-Clause
//! The thermal monitoring unit (TMU) of the i.MX 8M Plus (`fsl,imx8mp-tmu`):
//! the chip's own temperature at two places, in whole degrees Celsius.
//!
//! The register facts and the order in which the unit is set up are those of
//! Linux 6.18's `drivers/thermal/imx8mm_thermal.c`, where this unit is version
//! 2, and of its binding, `imx8mm-thermal.yaml`. Probe 0 is the chip's
//! `soc-thermal` zone and probe 1 its `cpu-thermal` zone in Linux's
//! `imx8mp.dtsi`. Registers are 32 bits wide.
//!
//! The unit converts on its own, and a register holds the last result. How
//! often it does is not known: neither Linux nor its binding says. So a
//! sample's timestamp is the time of the read, and the temperature in it can be
//! older by an unknown time.
//!
//! The unit must already be clocked, and calibrated from the chip's fuses:
//! both belong to the rest of the chip. Linux calibrates it as it starts it, and
//! so does U-Boot 2026.01 (`drivers/thermal/imx_tmu.c`). [`ImxTmu::read`] marks
//! its samples as uncalibrated if nothing did.

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

use sensor_core::bus::{Clock, TsSource};
use sensor_core::sample::{Channel, Flags, Kind, MAX_CHANNELS, Sample, Unit};

/// Enable.
pub const TER: usize = 0x00;
/// Which probes are converted.
pub const TPS: usize = 0x04;
/// The last result of each probe.
pub const TRITSR: usize = 0x20;
/// Calibration, which this driver reads and never writes.
pub const TRIM: usize = 0x3c;

pub const TER_EN: u32 = 1 << 31;
/// Powers the converter down.
pub const TER_ADC_PD: u32 = 1 << 30;
pub const TPS_BOTH: u32 = 3 << 30;
/// Set when the calibration in the chip's fuses has been loaded.
pub const TRIM_EN_CH: u32 = 1 << 7;

pub const PROBES: usize = 2;

/// Set while probe `n`'s field of TRITSR holds a result.
pub const fn ready_bit(n: usize) -> u32 {
    1 << (30 + n)
}

/// Where probe `n`'s field of TRITSR starts. It is 8 bits wide: a sign and
/// 7 bits of degrees.
pub const fn field_shift(n: usize) -> u32 {
    16 * n as u32
}

/// The range the unit measures, in degrees.
pub const MIN: i32 = -40;
pub const MAX: i32 = 125;

/// Word access to the unit's registers, at the offsets above.
pub trait Regs {
    fn read(&mut self, offset: usize) -> u32;
    fn write(&mut self, offset: usize, value: u32);
}

impl<T: Regs + ?Sized> Regs for &mut T {
    fn read(&mut self, offset: usize) -> u32 {
        (**self).read(offset)
    }

    fn write(&mut self, offset: usize, value: u32) {
        (**self).write(offset, value)
    }
}

/// Why there is no sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A probe has no result yet.
    NotReady,
    /// A probe's result is outside [`MIN`] to [`MAX`].
    Range,
}

pub struct ImxTmu<R> {
    regs: R,
    sensor_id: u32,
    epoch: u32,
    seq: u32,
}

impl<R: Regs> ImxTmu<R> {
    /// Starts the unit on both probes, as Linux does. The calibration is left
    /// as it is.
    pub fn start(mut regs: R, sensor_id: u32, epoch: u32) -> Self {
        // Stopped first: the probes are chosen while nothing converts.
        let stopped = regs.read(TER) & !TER_EN | TER_ADC_PD;
        regs.write(TER, stopped);
        let probes = regs.read(TPS) | TPS_BOTH;
        regs.write(TPS, probes);
        regs.write(TER, stopped & !TER_ADC_PD | TER_EN);
        ImxTmu {
            regs,
            sensor_id,
            epoch,
            seq: 0,
        }
    }

    pub fn release(self) -> R {
        self.regs
    }

    /// Whether the chip's own calibration has been loaded.
    pub fn calibrated(&mut self) -> bool {
        self.regs.read(TRIM) & TRIM_EN_CH != 0
    }

    /// The last result of both probes: channel `n` is probe `n`. It does not
    /// wait for one.
    pub fn read(&mut self, clock: &impl Clock) -> Result<Sample, Error> {
        // The clock first: a caller held up between the two then has a sample
        // that says it is older than it is, never newer.
        let now = clock.now();
        // One read, so both fields are the unit's at one time.
        let results = self.regs.read(TRITSR);
        let mut ch = [Channel::default(); MAX_CHANNELS];
        for (n, c) in ch.iter_mut().enumerate().take(PROBES) {
            if results & ready_bit(n) == 0 {
                return Err(Error::NotReady);
            }
            let raw = (results >> field_shift(n) & 0xff) as i32;
            // A sign and a magnitude, not two's complement.
            let degrees = if raw & 0x80 == 0 { raw } else { -(raw & 0x7f) };
            if !(MIN..=MAX).contains(&degrees) {
                return Err(Error::Range);
            }
            *c = Channel {
                raw,
                value: degrees,
                unit: Unit::DegC as u16,
                exp: 0,
                reserved: 0,
            };
        }
        let mut flags = Flags::default();
        if self.seq == 0 {
            flags = flags.union(Flags::NEW_EPOCH);
        }
        if !self.calibrated() {
            flags = flags.union(Flags::UNCALIBRATED);
        }
        let sample = Sample {
            timestamp: now.as_nanos(),
            sensor_id: self.sensor_id,
            seq: self.seq,
            epoch: self.epoch,
            kind: Kind::Temperature as u16,
            flags: flags.0,
            ts_source: TsSource::DriverRead as u8,
            nchannels: PROBES as u8,
            ch,
            ..Sample::default()
        };
        self.seq = self.seq.wrapping_add(1);
        Ok(sample)
    }
}
