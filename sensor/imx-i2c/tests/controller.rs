// SPDX-License-Identifier: BSD-3-Clause
//! The driver against a register model of the controller, with the fake
//! bus's device models behind it.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use sensor_bmp280::{ADDR_SDO_LOW, Bmp280, CHIP_ID};
use sensor_core::bus::{BusError, Clock, I2c, Instant};
use sensor_fake::{FakeClock, FakeDevice, FakeI2c, RegisterDevice, Transfer};
use sensor_imx_i2c::*;

/// A clock that moves 1 us each time it is read, so polling loops reach
/// their deadlines.
#[derive(Default)]
struct StepClock(Cell<i64>);

impl Clock for StepClock {
    fn now(&self) -> Instant {
        self.0.set(self.0.get() + 1_000);
        Instant::from_nanos(self.0.get())
    }

    fn sleep_until(&self, t: Instant) {
        if t.as_nanos() > self.0.get() {
            self.0.set(t.as_nanos());
        }
    }
}

#[derive(Debug, PartialEq)]
enum Phase {
    Idle,
    /// After a start or repeated start: the next byte is an address.
    Address,
    Writing,
    /// The address was refused; the master must stop.
    Refused,
    /// Receiving from a device; `data` is what it returns.
    Reading {
        data: Vec<u8>,
        clocked: usize,
    },
}

/// The controller's registers and the bus behind them. Bytes written to a
/// device are held until the transfer reads or stops, then handed to the
/// device model in one call, as the fake bus does.
struct Model {
    devices: Vec<Box<dyn FakeDevice>>,
    control: u8,
    ifdr: u8,
    iif: bool,
    ial: bool,
    rxak: bool,
    busy: bool,
    data: u8,
    phase: Phase,
    addr: u8,
    written: Vec<u8>,
    /// Whether the master acknowledged each byte it received in this read.
    acks: Vec<bool>,
    log: Vec<Transfer>,
    violations: Vec<String>,
    /// Never finish a byte.
    hang: bool,
    /// Another master holds the bus.
    held: bool,
    /// A start never takes the bus.
    no_start: bool,
    /// The driver waits for interrupts: a byte completes only when the
    /// driver waits for it.
    irq: bool,
    /// A byte is on the bus and has not completed.
    in_flight: bool,
    /// A byte completes just after the wait for it has timed out.
    late: bool,
    /// The interrupt line. Only clearing IIF lowers it: whether disabling the
    /// block does is not known, and in QEMU's model it does not.
    line: bool,
    /// Bytes put on the bus.
    bytes: usize,
    /// Times the driver waited, and transfers it finished.
    waits: usize,
    finishes: usize,
}

impl Model {
    fn new(devices: Vec<Box<dyn FakeDevice>>) -> Self {
        Model {
            devices,
            control: 0,
            ifdr: 0,
            iif: false,
            ial: false,
            rxak: false,
            busy: false,
            data: 0,
            phase: Phase::Idle,
            addr: 0,
            written: Vec::new(),
            acks: Vec::new(),
            log: Vec::new(),
            violations: Vec::new(),
            hang: false,
            held: false,
            no_start: false,
            irq: false,
            in_flight: false,
            late: false,
            line: false,
            bytes: 0,
            waits: 0,
            finishes: 0,
        }
    }

    fn interrupt_driven(mut self) -> Self {
        self.irq = true;
        self
    }

    fn with(dev: impl FakeDevice + 'static) -> Self {
        Self::new(vec![Box::new(dev)])
    }

    fn violation(&mut self, what: &str) {
        self.violations.push(format!("{what} in {:?}", self.phase));
    }

    fn byte_done(&mut self) {
        if self.hang {
            return;
        }
        self.bytes += 1;
        if self.irq {
            self.in_flight = true;
        } else {
            self.complete();
        }
    }

    fn complete(&mut self) {
        self.in_flight = false;
        self.iif = true;
        self.line |= self.control & I2CR_IIEN != 0;
    }

    fn device(&mut self, addr: u8) -> Option<&mut Box<dyn FakeDevice>> {
        self.devices.iter_mut().find(|d| d.addr() == addr)
    }

    /// Ends the transfer in progress at a stop.
    fn finish(&mut self) {
        match std::mem::replace(&mut self.phase, Phase::Idle) {
            Phase::Writing => {
                let (addr, written) = (self.addr, std::mem::take(&mut self.written));
                self.device(addr)
                    .unwrap()
                    .transfer(&written, &mut [])
                    .unwrap();
                self.log.push(Transfer {
                    addr,
                    write: written,
                    read_len: 0,
                });
            }
            Phase::Reading { clocked, .. } => {
                let acks = std::mem::take(&mut self.acks);
                if acks.last() != Some(&false) || acks[..acks.len() - 1].contains(&false) {
                    self.violations
                        .push(format!("only the last byte read may be refused: {acks:?}"));
                }
                self.log.push(Transfer {
                    addr: self.addr,
                    write: std::mem::take(&mut self.written),
                    read_len: clocked,
                });
            }
            Phase::Address if !self.hang => self.violations.push("stop right after a start".into()),
            Phase::Address => {}
            Phase::Idle | Phase::Refused => {}
        }
        self.written.clear();
    }

    fn write_control(&mut self, value: u8) {
        let old = self.control;
        self.control = value & !I2CR_RSTA;
        if value & I2CR_IEN == 0 {
            if old & I2CR_MSTA != 0 {
                self.violation("disabled while owning the bus");
            }
            self.busy = self.held;
            self.iif = false;
            self.in_flight = false;
            self.phase = Phase::Idle;
            return;
        }
        if value & I2CR_IIEN != 0 && !self.irq {
            self.violation("interrupt enabled in a polled driver");
        }
        let (was, is) = (old & I2CR_MSTA != 0, value & I2CR_MSTA != 0);
        if !was && is {
            if self.no_start {
                return;
            }
            if self.busy {
                self.ial = true;
                self.control &= !I2CR_MSTA;
                return;
            }
            self.busy = true;
            self.phase = Phase::Address;
        } else if was && !is {
            self.finish();
            self.busy = false;
        } else if was && value & I2CR_RSTA != 0 {
            if self.phase != Phase::Writing {
                self.violation("repeated start");
            }
            self.phase = Phase::Address;
        }
    }

    fn write_data(&mut self, value: u8) {
        if self.control & I2CR_MTX == 0 {
            self.violation("data written in receive mode");
            return;
        }
        if self.hang {
            // The byte never completes, so nothing on the bus changes.
            return;
        }
        match self.phase {
            Phase::Address => {
                let (addr, read) = (value >> 1, value & 1 != 0);
                if self.device(addr).is_none() {
                    self.rxak = true;
                    self.phase = Phase::Refused;
                } else if !read {
                    self.rxak = false;
                    self.addr = addr;
                    self.phase = Phase::Writing;
                } else {
                    if !self.written.is_empty() && addr != self.addr {
                        self.violation("read from another device after a write");
                    }
                    self.rxak = false;
                    self.addr = addr;
                    let mut data = vec![0; 64];
                    let written = self.written.clone();
                    self.device(addr)
                        .unwrap()
                        .transfer(&written, &mut data)
                        .unwrap();
                    self.phase = Phase::Reading { data, clocked: 0 };
                }
                self.byte_done();
            }
            Phase::Writing => {
                self.written.push(value);
                self.rxak = false;
                self.byte_done();
            }
            _ => self.violation("byte written"),
        }
    }

    fn read_data(&mut self) -> u8 {
        let value = self.data;
        let receiving = self.control & (I2CR_MSTA | I2CR_MTX) == I2CR_MSTA;
        let ack = self.control & I2CR_TXAK == 0;
        if let Phase::Reading { data, clocked } = &mut self.phase {
            if receiving {
                self.data = data[*clocked];
                *clocked += 1;
                self.acks.push(ack);
                self.byte_done();
            }
        }
        value
    }
}

impl Regs for Model {
    fn read(&mut self, offset: usize) -> u8 {
        match offset {
            IFDR => self.ifdr,
            I2CR => self.control,
            I2SR => {
                (if self.busy { I2SR_IBB } else { 0 })
                    | (if self.ial { I2SR_IAL } else { 0 })
                    | (if self.iif { I2SR_IIF } else { 0 })
                    | (if self.rxak { I2SR_RXAK } else { 0 })
            }
            I2DR => self.read_data(),
            _ => panic!("read of offset {offset:#x}"),
        }
    }

    fn write(&mut self, offset: usize, value: u8) {
        match offset {
            IFDR => self.ifdr = value,
            I2CR => self.write_control(value),
            I2SR => {
                // Written as 0, IIF and IAL clear.
                self.iif &= value & I2SR_IIF != 0;
                self.line &= self.iif;
                self.ial &= value & I2SR_IAL != 0;
            }
            I2DR => self.write_data(value),
            _ => panic!("write of offset {offset:#x}"),
        }
    }
}

/// The model shared with the waiter that stands in for its interrupt.
#[derive(Clone)]
struct Shared(Rc<RefCell<Model>>);

impl Shared {
    fn new(model: Model) -> Self {
        Shared(Rc::new(RefCell::new(model.interrupt_driven())))
    }
}

impl Regs for Shared {
    fn read(&mut self, offset: usize) -> u8 {
        self.0.borrow_mut().read(offset)
    }

    fn write(&mut self, offset: usize, value: u8) {
        self.0.borrow_mut().write(offset, value)
    }
}

/// The controller's interrupt: completes the byte on the bus. A wait with
/// nothing on the bus, or with the interrupt disabled, would block until the
/// deadline on hardware, so it is a violation here.
struct Interrupt(Shared);

impl Wait for Interrupt {
    const INTERRUPT: bool = true;

    fn wait(&mut self, clock: &impl Clock, deadline: Instant) -> Result<(), BusError> {
        let mut m = self.0.0.borrow_mut();
        m.waits += 1;
        if m.control & I2CR_IIEN == 0 {
            m.violation("waited with the interrupt disabled");
        }
        if m.late {
            m.complete();
            clock.sleep_until(deadline);
            return Err(BusError::Timeout);
        }
        if m.in_flight {
            m.complete();
            return Ok(());
        }
        if !m.hang {
            m.violation("waited with no byte on the bus");
        }
        clock.sleep_until(deadline);
        Err(BusError::Timeout)
    }

    fn finish(&mut self) {
        let mut m = self.0.0.borrow_mut();
        m.finishes += 1;
        if m.control & !I2CR_IEN != 0 {
            m.violation("finished with more than the block enabled");
        }
    }
}

fn interrupt_driven(model: Model) -> (Shared, ImxI2c<Shared, StepClock, Interrupt>) {
    let shared = Shared::new(model);
    let i2c = ImxI2c::with_wait(
        shared.clone(),
        StepClock::default(),
        IFDR_24MHZ_100KHZ,
        Interrupt(shared.clone()),
    );
    (shared, i2c)
}

fn deadline() -> Instant {
    Instant::from_nanos(1_000_000_000)
}

fn counter(addr: u8) -> RegisterDevice {
    let mut dev = RegisterDevice::new(addr);
    for (i, r) in dev.regs.iter_mut().enumerate() {
        *r = i as u8 ^ 0xa5;
    }
    dev
}

/// Calibration and data registers of a SunFounder BMP280 module, as in the
/// BMP280 driver's own tests.
const MODULE_CALIB: [u8; 24] = [
    0x90, 0x6d, 0x6e, 0x63, 0x32, 0x00, 0x4d, 0x90, 0xc0, 0xd5, 0xd0, 0x0b, 0x31, 0x1b, 0xc8, 0xff,
    0xf9, 0xff, 0x8c, 0x3c, 0xf8, 0xc6, 0x70, 0x17,
];
const MODULE_DATA: [u8; 6] = [0x55, 0x16, 0x00, 0x86, 0x8c, 0x00];

/// A BMP280 whose forced conversions finish at once.
fn bmp280() -> RegisterDevice {
    let mut dev = RegisterDevice::new(ADDR_SDO_LOW).with_hook(Box::new(|reg, v, regs| {
        if reg == 0xE0 && v == 0xB6 {
            regs[0xF4] = 0;
        }
        if reg == 0xF4 && v & 0b11 == 0b01 {
            regs[0xF7..0xF7 + 6].copy_from_slice(&MODULE_DATA);
        }
    }));
    dev.regs[0xD0] = CHIP_ID;
    dev.regs[0x88..0x88 + 24].copy_from_slice(&MODULE_CALIB);
    dev
}

/// After a transfer that ended as it should: ready for the next at once.
fn assert_released(model: &Model) {
    assert_left(model, I2CR_IEN);
}

/// After a timeout or lost arbitration: the next starts from a known state.
fn assert_disabled(model: &Model) {
    assert_left(model, 0);
}

fn assert_left(model: &Model, control: u8) {
    assert!(model.violations.is_empty(), "{:?}", model.violations);
    assert_eq!(model.control, control, "the state the block is left in");
    assert_eq!(model.busy, model.held, "the bus is released");
    assert!(!model.line, "its interrupt line is left raised");
}

#[test]
fn bmp280_through_the_controller_matches_the_fake_bus() {
    let mut model = Model::with(bmp280());
    let (clock_a, clock_b) = (FakeClock::new(), FakeClock::new());

    let mut via_controller = Bmp280::new(
        ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ),
        ADDR_SDO_LOW,
        7,
        1,
    );
    let mut via_fake = Bmp280::new(FakeI2c::with_device(bmp280()), ADDR_SDO_LOW, 7, 1);
    via_controller.init(&clock_a).unwrap();
    via_fake.init(&clock_b).unwrap();
    for _ in 0..3 {
        let a = via_controller.read(&clock_a).unwrap();
        let b = via_fake.read(&clock_b).unwrap();
        assert_eq!(a, b);
        assert_eq!(a.channels().unwrap().len(), 2);
    }
    let _ = via_controller.release();
    let fake = via_fake.release();

    assert_eq!(model.log, fake.log, "the same transfers reached the chip");
    assert_eq!(model.ifdr, IFDR_24MHZ_100KHZ);
    assert_released(&model);
}

#[test]
fn reads_of_every_length_acknowledge_all_but_the_last_byte() {
    for n in [1, 2, 3, 6, 24] {
        let mut model = Model::with(counter(0x50));
        let mut buf = vec![0; n];
        let mut i2c = ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ);
        i2c.transfer(0x50, &[0x10], &mut buf, deadline()).unwrap();
        let _ = i2c.release();
        let want: Vec<u8> = (0x10..0x10 + n).map(|i| i as u8 ^ 0xa5).collect();
        assert_eq!(buf, want, "{n} bytes");
        assert_eq!(model.log.len(), 1);
        assert_eq!(model.log[0].read_len, n, "exactly {n} bytes clocked in");
        assert_released(&model);
    }
}

#[test]
fn read_without_a_register_write_has_no_repeated_start() {
    let mut model = Model::with(counter(0x50));
    let mut buf = [0; 2];
    let mut i2c = ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ);
    i2c.transfer(0x50, &[], &mut buf, deadline()).unwrap();
    let _ = i2c.release();
    assert_eq!(buf, [0xa5, 0xa4]);
    assert_eq!(model.log[0].write, Vec::<u8>::new());
    assert_released(&model);
}

#[test]
fn write_only_reaches_the_device_at_the_stop() {
    let mut model = Model::with(counter(0x50));
    let mut i2c = ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ);
    i2c.transfer(0x50, &[0x20, 1, 2, 3], &mut [], deadline())
        .unwrap();
    let _ = i2c.release();
    assert_eq!(
        model.log,
        [Transfer {
            addr: 0x50,
            write: vec![0x20, 1, 2, 3],
            read_len: 0
        }]
    );
    assert_released(&model);
}

#[test]
fn an_absent_device_is_a_nak_and_the_bus_is_released() {
    for read_len in [0, 1, 4] {
        let mut model = Model::with(counter(0x50));
        let mut buf = vec![0; read_len];
        let write: &[u8] = if read_len == 1 { &[] } else { &[0x00] };
        let mut i2c = ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ);
        assert_eq!(
            i2c.transfer(0x76, write, &mut buf, deadline()),
            Err(BusError::Nak)
        );
        // The bus works again at once.
        assert_eq!(i2c.transfer(0x50, &[0], &mut [0], deadline()), Ok(()));
        let _ = i2c.release();
        assert!(model.log.iter().all(|t| t.addr == 0x50));
        assert_released(&model);
    }
}

#[test]
fn a_byte_that_never_finishes_times_out_and_releases_the_bus() {
    let mut model = Model::with(counter(0x50));
    model.hang = true;
    let mut i2c = ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ);
    let soon = Instant::from_nanos(2_000_000);
    assert_eq!(
        i2c.transfer(0x50, &[0], &mut [0], soon),
        Err(BusError::Timeout)
    );
    let _ = i2c.release();
    assert!(model.log.is_empty());
    assert_disabled(&model);
}

#[test]
fn a_start_that_never_takes_the_bus_times_out_within_the_bus_limit() {
    let mut model = Model::with(counter(0x50));
    model.no_start = true;
    let mut i2c = ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ);
    assert_eq!(
        i2c.transfer(0x50, &[0], &mut [0], deadline()),
        Err(BusError::Timeout)
    );
    let (_, clock) = i2c.release();
    // 50 us to settle, then 1 ms of polling: far short of the deadline.
    assert!(
        clock.0.get() < 2_000_000,
        "polled until {} ns",
        clock.0.get()
    );
    assert!(model.log.is_empty());
    assert_disabled(&model);
}

/// The model for a driver that is kept from running for 2 ms, twice the limit
/// on a bus wait, right after its first look at the status that follows each
/// start and stop. That look is too early: the bus has not changed yet.
struct Interrupted {
    model: Model,
    clock: Rc<StepClock>,
    changing: bool,
}

impl Regs for Interrupted {
    fn read(&mut self, offset: usize) -> u8 {
        let value = self.model.read(offset);
        if offset == I2SR && std::mem::take(&mut self.changing) {
            self.clock.0.set(self.clock.0.get() + 2_000_000);
            return value ^ I2SR_IBB;
        }
        value
    }

    fn write(&mut self, offset: usize, value: u8) {
        if offset == I2CR {
            self.changing = (value ^ self.model.control) & I2CR_MSTA != 0;
        }
        self.model.write(offset, value);
    }
}

struct SharedClock(Rc<StepClock>);

impl Clock for SharedClock {
    fn now(&self) -> Instant {
        self.0.now()
    }

    fn sleep_until(&self, t: Instant) {
        self.0.sleep_until(t);
    }
}

#[test]
fn a_bus_that_changed_while_the_driver_could_not_run_is_not_a_timeout() {
    let clock = Rc::new(StepClock::default());
    let mut regs = Interrupted {
        model: Model::with(counter(0x50)),
        clock: clock.clone(),
        changing: false,
    };
    let mut i2c = ImxI2c::new(&mut regs, SharedClock(clock.clone()), IFDR_24MHZ_100KHZ);
    let mut buf = [0; 2];
    assert_eq!(i2c.transfer(0x50, &[3], &mut buf, deadline()), Ok(()));
    let _ = i2c.release();
    assert_eq!(buf, [3 ^ 0xa5, 4 ^ 0xa5]);
    // It was kept from running at the start and at the stop.
    assert!(clock.0.get() > 4_000_000);
    assert_released(&regs.model);
}

#[test]
fn a_bus_held_by_another_master_is_an_io_error() {
    let mut model = Model::with(counter(0x50));
    model.held = true;
    model.busy = true;
    let mut i2c = ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ);
    assert_eq!(
        i2c.transfer(0x50, &[0], &mut [], deadline()),
        Err(BusError::Io)
    );
    let _ = i2c.release();
    assert!(model.log.is_empty());
    assert_disabled(&model);
}

#[test]
fn the_first_and_last_unreserved_addresses_reach_the_bus() {
    for addr in [0x08, 0x77] {
        let mut model = Model::with(counter(addr));
        let mut i2c = ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ);
        assert_eq!(i2c.transfer(addr, &[0], &mut [0], deadline()), Ok(()));
        let _ = i2c.release();
        assert_eq!(model.log.len(), 1, "address {addr:#x}");
        assert_released(&model);
    }
}

/// A clock that stands still but for sleeps, so that what passes between a stop
/// and the next start is what the driver waits.
#[derive(Clone, Default)]
struct Still(Rc<Cell<i64>>);

impl Clock for Still {
    fn now(&self) -> Instant {
        Instant::from_nanos(self.0.get())
    }

    fn sleep_until(&self, t: Instant) {
        self.0.set(self.0.get().max(t.as_nanos()));
    }
}

/// Notes the time from each stop, or from the beginning, to the next start.
struct Starts {
    regs: Shared,
    clock: Still,
    idle: i64,
    waits: Rc<RefCell<Vec<i64>>>,
}

impl Regs for Starts {
    fn read(&mut self, offset: usize) -> u8 {
        self.regs.read(offset)
    }

    fn write(&mut self, offset: usize, value: u8) {
        let owned = self.regs.read(I2CR) & I2CR_MSTA != 0;
        self.regs.write(offset, value);
        let owns = self.regs.read(I2CR) & I2CR_MSTA != 0;
        let now = self.clock.0.get();
        if owns && !owned {
            self.waits.borrow_mut().push(now - self.idle);
        } else if owned && !owns {
            self.idle = now;
        }
    }
}

/// What the driver waits before each start: `transfers` are the addresses, and
/// whether a byte completes too late.
fn waits_before_starts(transfers: &[(u8, bool)]) -> Vec<i64> {
    let shared = Shared::new(Model::with(counter(0x50)));
    let (clock, waits) = (Still::default(), Rc::default());
    let regs = Starts {
        regs: shared.clone(),
        clock: clock.clone(),
        idle: 0,
        waits: Rc::clone(&waits),
    };
    let wait = Interrupt(shared.clone());
    let mut i2c = ImxI2c::with_wait(regs, clock.clone(), IFDR_24MHZ_100KHZ, wait);
    for (addr, late) in transfers {
        shared.0.borrow_mut().late = *late;
        let soon = Instant::from_nanos(clock.0.get() + 1_000_000);
        let expected = match (late, addr) {
            (true, _) => Err(BusError::Timeout),
            (_, 0x50) => Ok(()),
            _ => Err(BusError::Nak),
        };
        assert_eq!(i2c.transfer(*addr, &[0], &mut [], soon), expected);
        let left = if *late { 0 } else { I2CR_IEN };
        assert_left(&shared.0.borrow(), left);
    }
    waits.take()
}

#[test]
fn only_the_first_transfer_waits_for_the_block_to_settle() {
    // The next find it enabled, also after a chip that refused.
    let waits = waits_before_starts(&[(0x50, false), (0x50, false), (0x76, false), (0x50, false)]);
    assert_eq!(waits, [50_000, 0, 0, 0]);
}

#[test]
fn after_a_timeout_the_block_settles_again() {
    let waits = waits_before_starts(&[(0x50, false), (0x50, true), (0x50, false), (0x50, false)]);
    assert_eq!(waits, [50_000, 0, 50_000, 0]);
}

#[test]
fn a_disturbance_while_the_bus_is_idle_costs_one_transfer_at_most() {
    let shared = Shared::new(Model::with(counter(0x50)));
    let wait = Interrupt(shared.clone());
    let clock = StepClock::default();
    let mut i2c = ImxI2c::with_wait(shared.clone(), clock, IFDR_24MHZ_100KHZ, wait);
    let mut read = || i2c.transfer(0x50, &[7], &mut [0], deadline());
    assert_eq!(read(), Ok(()));

    // A flag that was raised between transfers is not the next one's.
    shared.0.borrow_mut().ial = true;
    assert_eq!(read(), Ok(()));

    // What looks like another master's start: this transfer loses the bus, and
    // the reset that follows leaves the next one a bus that is idle.
    shared.0.borrow_mut().busy = true;
    assert_eq!(read(), Err(BusError::Io));
    assert_disabled(&shared.0.borrow());
    assert_eq!(read(), Ok(()));
    assert_released(&shared.0.borrow());
}

#[test]
fn bad_arguments_touch_no_register() {
    let mut model = Model::with(counter(0x50));
    let mut i2c = ImxI2c::new(&mut model, StepClock::default(), IFDR_24MHZ_100KHZ);
    for addr in [0x00, 0x07, 0x78, 0x7f, 0x80] {
        assert_eq!(
            i2c.transfer(addr, &[0], &mut [], deadline()),
            Err(BusError::Invalid),
            "address {addr:#x}"
        );
    }
    assert_eq!(
        i2c.transfer(0x50, &[], &mut [], deadline()),
        Err(BusError::Invalid)
    );
    let _ = i2c.release();
    assert_eq!(model.ifdr, 0);
    assert!(model.log.is_empty());
}

#[test]
fn interrupt_driven_bmp280_matches_the_fake_bus() {
    let (shared, i2c) = interrupt_driven(Model::with(bmp280()));
    let (clock_a, clock_b) = (FakeClock::new(), FakeClock::new());
    let mut via_controller = Bmp280::new(i2c, ADDR_SDO_LOW, 7, 1);
    let mut via_fake = Bmp280::new(FakeI2c::with_device(bmp280()), ADDR_SDO_LOW, 7, 1);
    via_controller.init(&clock_a).unwrap();
    via_fake.init(&clock_b).unwrap();
    for _ in 0..3 {
        assert_eq!(
            via_controller.read(&clock_a).unwrap(),
            via_fake.read(&clock_b).unwrap()
        );
    }
    let _ = via_controller.release();
    let fake = via_fake.release();

    let m = shared.0.borrow();
    assert_eq!(m.log, fake.log, "the same transfers reached the chip");
    assert!(m.bytes > 0);
    assert_eq!(m.waits, m.bytes, "one wait per byte, none spurious");
    assert_eq!(m.finishes, m.log.len(), "every transfer finished");
    assert_released(&m);
}

#[test]
fn interrupt_driven_reads_of_every_length() {
    for n in [1, 2, 3, 6, 24] {
        let (shared, mut i2c) = interrupt_driven(Model::with(counter(0x50)));
        let mut buf = vec![0; n];
        i2c.transfer(0x50, &[0x10], &mut buf, deadline()).unwrap();
        drop(i2c);
        let want: Vec<u8> = (0x10..0x10 + n).map(|i| i as u8 ^ 0xa5).collect();
        assert_eq!(buf, want, "{n} bytes");
        let m = shared.0.borrow();
        assert_eq!(m.log[0].read_len, n, "exactly {n} bytes clocked in");
        // Address, register, address, then n bytes.
        assert_eq!(m.waits, 3 + n);
        assert_eq!(m.finishes, 1);
        assert_released(&m);
    }
}

#[test]
fn interrupt_driven_nak_releases_the_bus() {
    let (shared, mut i2c) = interrupt_driven(Model::with(counter(0x50)));
    assert_eq!(
        i2c.transfer(0x76, &[0], &mut [0; 4], deadline()),
        Err(BusError::Nak)
    );
    assert_eq!(i2c.transfer(0x50, &[0], &mut [0], deadline()), Ok(()));
    drop(i2c);
    let m = shared.0.borrow();
    assert_eq!(m.finishes, 2);
    assert!(m.log.iter().all(|t| t.addr == 0x50));
    assert_released(&m);
}

#[test]
fn interrupt_driven_byte_that_never_finishes_times_out() {
    let mut model = Model::with(counter(0x50));
    model.hang = true;
    let (shared, mut i2c) = interrupt_driven(model);
    assert_eq!(
        i2c.transfer(0x50, &[0], &mut [0], deadline()),
        Err(BusError::Timeout)
    );
    drop(i2c);
    let m = shared.0.borrow();
    assert_eq!(m.waits, 1);
    assert_eq!(m.finishes, 1);
    assert!(m.log.is_empty());
    assert_disabled(&m);
}

#[test]
fn a_byte_that_finishes_too_late_leaves_no_interrupt_behind() {
    let mut model = Model::with(counter(0x50));
    model.late = true;
    let (shared, mut i2c) = interrupt_driven(model);
    assert_eq!(
        i2c.transfer(0x50, &[0], &mut [0], deadline()),
        Err(BusError::Timeout)
    );
    drop(i2c);
    let m = shared.0.borrow();
    assert_eq!((m.waits, m.finishes), (1, 1));
    assert_disabled(&m);
}

#[test]
fn bad_arguments_reach_neither_the_controller_nor_the_waiter() {
    let (shared, mut i2c) = interrupt_driven(Model::with(counter(0x50)));
    assert_eq!(
        i2c.transfer(0x50, &[], &mut [], deadline()),
        Err(BusError::Invalid)
    );
    drop(i2c);
    let m = shared.0.borrow();
    assert_eq!((m.ifdr, m.waits, m.finishes), (0, 0, 0));
}
