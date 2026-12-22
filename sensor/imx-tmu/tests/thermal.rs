// SPDX-License-Identifier: BSD-3-Clause
//! The driver against a register model of the unit. The model converts only
//! what its registers select, as Linux's driver sets them up.

use std::cell::Cell;
use std::rc::Rc;

use sensor_core::bus::{Clock, Instant};
use sensor_core::sample::{Flags, Kind, Sample, Unit};
use sensor_imx_tmu::*;

/// A clock that moves 1 us each time it is read, and 1 ms each time a register
/// of the model is.
#[derive(Clone, Default)]
struct StepClock(Rc<Cell<i64>>);

impl Clock for StepClock {
    fn now(&self) -> Instant {
        self.0.set(self.0.get() + 1_000);
        Instant::from_nanos(self.0.get())
    }

    fn sleep_until(&self, _: Instant) {
        unreachable!("the driver does not wait");
    }
}

struct Model {
    clock: StepClock,
    ter: u32,
    tps: u32,
    trim: u32,
    /// Each probe's field as the unit converts it, or `None` while it has no
    /// result.
    fields: [Option<u8>; 2],
    writes: Vec<(usize, u32)>,
}

impl Model {
    /// As a boot loader leaves it that used probe 0 alone.
    fn new(clock: &StepClock, fields: [Option<u8>; 2]) -> Self {
        Model {
            clock: clock.clone(),
            ter: 1 << 31 | 1,
            tps: 0,
            trim: 0x1000_5080,
            fields,
            writes: Vec::new(),
        }
    }
}

impl Regs for Model {
    fn read(&mut self, offset: usize) -> u32 {
        self.clock.0.set(self.clock.0.get() + 1_000_000);
        match offset {
            0x00 => self.ter,
            0x04 => self.tps,
            0x20 => {
                let running = self.ter >> 30 == 0b10;
                let mut v = 0;
                for (n, field) in self.fields.iter().enumerate() {
                    if let Some(f) = field.filter(|_| running && self.tps >> (30 + n) & 1 == 1) {
                        v |= 1 << (30 + n) | u32::from(f) << (16 * n);
                    }
                }
                // Bits no field covers are not the driver's to rely on.
                v | 0x0100_ff00
            }
            0x3c => self.trim,
            _ => panic!("read of {offset:#x}"),
        }
    }

    fn write(&mut self, offset: usize, value: u32) {
        self.writes.push((offset, value));
        match offset {
            0x00 => self.ter = value,
            0x04 => {
                assert_eq!(self.ter >> 31, 0, "probes changed while it converts");
                self.tps = value;
            }
            _ => panic!("write of {offset:#x}"),
        }
    }
}

fn read(fields: [Option<u8>; 2]) -> Result<Sample, Error> {
    let clock = StepClock::default();
    let mut tmu = ImxTmu::start(Model::new(&clock, fields), 3, 9);
    clock.0.set(0);
    tmu.read(&clock)
}

fn degrees(fields: [u8; 2]) -> Result<[i32; 2], Error> {
    read(fields.map(Some)).map(|s| [s.ch[0].value, s.ch[1].value])
}

#[test]
fn it_starts_on_both_probes_and_leaves_the_calibration_alone() {
    let model = Model::new(&StepClock::default(), [None; 2]);
    let model = ImxTmu::start(model, 3, 1).release();
    // Stopped and powered down, both probes, then powered up and enabled. The
    // low bit, a filter the boot loader set, stays.
    assert_eq!(
        model.writes,
        [
            (0x00, 0x4000_0001),
            (0x04, 0xc000_0000),
            (0x00, 0x8000_0001)
        ]
    );
}

#[test]
fn a_sample_has_both_probes_in_whole_degrees() {
    let s = read([Some(37), Some(41)]).unwrap();
    assert_eq!((s.sensor_id, s.epoch, s.seq), (3, 9, 0));
    assert_eq!(s.kind(), Some(Kind::Temperature));
    assert_eq!(s.timestamp, 1_000, "taken before the register is read");
    let ch = s.channels().unwrap();
    assert_eq!(ch.len(), 2);
    for (c, degrees) in ch.iter().zip([37, 41]) {
        assert_eq!((c.raw, c.value, c.exp), (degrees, degrees, 0));
        assert_eq!(c.unit, Unit::DegC as u16);
    }
}

#[test]
fn a_probe_without_a_result_is_not_ready() {
    for fields in [[None, None], [Some(37), None], [None, Some(41)]] {
        assert_eq!(read(fields), Err(Error::NotReady), "{fields:?}");
    }
}

#[test]
fn below_zero_is_a_sign_and_a_magnitude() {
    assert_eq!(degrees([0x80 | 5, 5]), Ok([-5, 5]));
    assert_eq!(degrees([3, 0x80 | 40]), Ok([3, -40]));
    assert_eq!(degrees([0, 0x80]), Ok([0, 0]));
    assert_eq!(read([Some(0x85), Some(5)]).unwrap().ch[0].raw, 0x85);
}

#[test]
fn a_result_out_of_range_is_refused() {
    assert_eq!(degrees([125, 125]), Ok([125, 125]));
    for fields in [[126, 41], [37, 127], [0x80 | 41, 41], [37, 0xff]] {
        assert_eq!(degrees(fields), Err(Error::Range), "{fields:?}");
    }
}

#[test]
fn samples_carry_sequence_epoch_and_flags() {
    let clock = StepClock::default();
    let mut tmu = ImxTmu::start(Model::new(&clock, [None; 2]), 3, 9);
    assert_eq!(tmu.read(&clock), Err(Error::NotReady));
    let mut model = tmu.release();
    model.fields = [Some(37), Some(41)];
    let mut tmu = ImxTmu::start(model, 3, 9);
    let (a, b) = (tmu.read(&clock).unwrap(), tmu.read(&clock).unwrap());
    assert_eq!((a.seq, b.seq, a.epoch, b.epoch), (0, 1, 9, 9));
    assert_eq!((a.flags(), b.flags()), (Flags::NEW_EPOCH, Flags(0)));
    assert!(b.timestamp > a.timestamp);

    let mut model = tmu.release();
    model.trim = 0x1000_5000;
    let mut tmu = ImxTmu::start(model, 3, 10);
    assert!(!tmu.calibrated());
    let both = Flags::NEW_EPOCH.union(Flags::UNCALIBRATED);
    assert_eq!(tmu.read(&clock).unwrap().flags(), both);
    assert_eq!(tmu.read(&clock).unwrap().flags(), Flags::UNCALIBRATED);
}
