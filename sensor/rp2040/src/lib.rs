// SPDX-License-Identifier: BSD-3-Clause
//! The `sensor-core` bus primitives on an RP2040, so that the portable drivers
//! run unchanged on a Raspberry Pi Pico, real or simulated.
//!
//! - [`PicoClock`]: the 1 MHz system timer, so instants have 1 us
//!   resolution.
//! - [`PicoGpio`]: SIO levels, and edges timestamped in the GPIO interrupt
//!   ([`TsSource::Interrupt`]). Each handle owns a set of lines and its own
//!   queue of their edges, so several drivers share the controller without
//!   reading each other's events.
//! - [`PicoOneWire`]: 1-Wire bit-banged on one line, standard speed.
//! - [`Console`]: UART0 on GP0 (TX) and GP1 (RX), 115200 8N1.
//!
//! The lines the handles use are driven through the SIO and IO_BANK0
//! registers directly, not through the HAL's pin types: a driver reconfigures
//! its line between input and output at run time, which the HAL's typed pins
//! express only by consuming and rebuilding them. The HAL owns UART0's pins,
//! the clocks and the timer; no handle may claim GP0 or GP1.

#![no_std]

use core::cell::RefCell;
use core::fmt;

use critical_section::Mutex;
use fugit::RateExtU32;
use rp2040_hal as hal;
use rp2040_hal::pac;
use rp2040_hal::pac::interrupt;
use sensor_core::bus::{
    Bias, BusError, Clock, Direction, GpioEvent, Instant, LineConfig, OneWire, TsSource,
};

pub use sensor_core::bus::Gpio;

/// The Pico's crystal.
const XTAL_HZ: u32 = 12_000_000;
const LINES: u32 = 30;
/// Lines the console uses: GP0 and GP1.
const CONSOLE_LINES: u32 = 0b11;
/// GPIO handles that can exist at once.
const SLOTS: usize = 4;
/// Edges queued per handle. A DHT frame is 42 falling edges, or 84 with
/// both edges reported; the queue holds one with room to spare.
const QUEUE: usize = 128;
/// IO_BANK0's interrupt bits per line: level low, level high, edge low,
/// edge high.
const EDGE_LOW: u32 = 0b0100;
const EDGE_HIGH: u32 = 0b1000;

/// The second-stage boot loader for the Pico's W25Q080 flash.
#[unsafe(link_section = ".boot2")]
#[used]
pub static BOOT2: [u8; 256] = rp2040_boot2::BOOT_LOADER_W25Q080;

fn sio() -> &'static pac::sio::RegisterBlock {
    // SAFETY: SIO's GPIO set, clear and input registers are written with
    // whole-word set or clear masks and read without side effects; handles
    // touch only the lines they own.
    unsafe { &*pac::SIO::ptr() }
}

fn io() -> &'static pac::io_bank0::RegisterBlock {
    // SAFETY: as for `sio`. The per-line control registers belong to the
    // handle that owns the line; the shared interrupt-enable registers are
    // modified only inside a critical section.
    unsafe { &*pac::IO_BANK0::ptr() }
}

fn pads() -> &'static pac::pads_bank0::RegisterBlock {
    // SAFETY: per-line registers, written only by the line's owner.
    unsafe { &*pac::PADS_BANK0::ptr() }
}

fn now_us() -> u64 {
    // SAFETY: the raw timer registers are read-only and have no side
    // effects, unlike the latched TIMEHR/TIMELR pair.
    let t = unsafe { &*pac::TIMER::ptr() };
    loop {
        let hi = t.timerawh().read().bits();
        let lo = t.timerawl().read().bits();
        if t.timerawh().read().bits() == hi {
            return (u64::from(hi) << 32) | u64::from(lo);
        }
    }
}

fn instant_now() -> Instant {
    // A u64 of microseconds reaches i64::MAX nanoseconds after 292 years.
    Instant::from_nanos(now_us() as i64 * 1_000)
}

/// Monotonic time from the system timer.
#[derive(Clone, Copy, Debug)]
pub struct PicoClock {
    _private: (),
}

impl Clock for PicoClock {
    fn now(&self) -> Instant {
        instant_now()
    }

    fn sleep_until(&self, t: Instant) {
        while instant_now() < t {
            core::hint::spin_loop();
        }
    }
}

#[derive(Clone, Copy)]
struct Queue {
    owned: u32,
    /// Lines whose rising or falling edges the caller asked for. The
    /// hardware reports both on every line that reports any (see the
    /// handler), and the rest are dropped here.
    rising: u32,
    falling: u32,
    events: [GpioEvent; QUEUE],
    head: usize,
    len: usize,
    overflow: bool,
}

impl Queue {
    const EMPTY: Queue = Queue {
        owned: 0,
        rising: 0,
        falling: 0,
        events: [GpioEvent {
            timestamp: 0,
            line: 0,
            level: 0,
            ts_source: 0,
            reserved: 0,
        }; QUEUE],
        head: 0,
        len: 0,
        overflow: false,
    };

    fn push(&mut self, e: GpioEvent) {
        if self.len == QUEUE {
            self.overflow = true;
            return;
        }
        self.events[(self.head + self.len) % QUEUE] = e;
        self.len += 1;
    }

    fn pop(&mut self) -> Option<GpioEvent> {
        if self.len == 0 {
            return None;
        }
        let e = self.events[self.head];
        self.head = (self.head + 1) % QUEUE;
        self.len -= 1;
        Some(e)
    }
}

/// The handles' queues and the lines taken, by handles or the console.
struct State {
    queues: [Queue; SLOTS],
    claimed: u32,
}

static STATE: Mutex<RefCell<State>> = Mutex::new(RefCell::new(State {
    queues: [Queue::EMPTY; SLOTS],
    claimed: CONSOLE_LINES,
}));

/// Queues the latched edges of one bank's lines, under each handle's
/// current filter, and clears their latches. A handle's lines are in one
/// bank (see `Board::gpio`), so one read of the bank's status is one
/// snapshot of all of them. The timestamp is read after that snapshot: an
/// edge in it happened before the reading, so a timestamp can be late (the
/// handler's latency) and early only by less than the timer's 1 us tick.
///
/// `ts_source` says who read the timestamp: the handler, or a caller
/// collecting edges the handler has not yet taken, whose reading may be
/// later than the handler's latency by however long interrupts were off.
fn service_bank(state: &mut State, bank: u32, ts_source: TsSource) {
    let pending = io().proc0_ints(bank as usize).read().bits();
    if pending == 0 {
        return;
    }
    let timestamp = now_us() as i64 * 1_000;
    // Edge bits are latched; writing back the bits read clears exactly
    // those.
    io().intr(bank as usize)
        .write(|w| unsafe { w.bits(pending) });
    let lines = 8 * bank..(8 * bank + 8).min(LINES);
    for q in state.queues.iter_mut().filter(|q| q.owned != 0) {
        let edge = |l: u32| (pending >> (4 * (l - 8 * bank))) & (EDGE_LOW | EDGE_HIGH);
        let mut hit = lines
            .clone()
            .filter(|&l| q.owned & (1 << l) != 0 && edge(l) != 0);
        let Some(line) = hit.next() else {
            continue;
        };
        let bits = edge(line);
        // More than one edge on a handle's lines in this snapshot: both
        // polarities of one line, or edges on two. Every reporting line
        // latches both polarities, so two edges of one polarity on one line
        // cannot hide here without the edge between them. The latches do
        // not say in what order the edges came.
        if hit.next().is_some() || bits == EDGE_LOW | EDGE_HIGH {
            q.overflow = true;
            continue;
        }
        let wanted = if bits == EDGE_HIGH {
            q.rising
        } else {
            q.falling
        };
        if wanted & (1 << line) == 0 {
            continue;
        }
        q.push(GpioEvent {
            timestamp,
            line,
            level: u8::from(bits == EDGE_HIGH),
            ts_source: ts_source as u8,
            reserved: 0,
        });
    }
}

#[interrupt]
fn IO_IRQ_BANK0() {
    critical_section::with(|cs| {
        let mut state = STATE.borrow_ref_mut(cs);
        for bank in 0..4 {
            service_bank(&mut state, bank, TsSource::Interrupt);
        }
    });
}

/// Stops the lines in `mask` reporting edges, makes them inputs, and gives
/// them back.
fn release_lines(state: &mut State, mask: u32) {
    for line in (0..LINES).filter(|&l| mask & (1 << l) != 0) {
        let (bank, shift) = ((line / 8) as usize, 4 * (line % 8));
        io().proc0_inte(bank)
            .modify(|r, w| unsafe { w.bits(r.bits() & !((EDGE_LOW | EDGE_HIGH) << shift)) });
        io().intr(bank)
            .write(|w| unsafe { w.bits((EDGE_LOW | EDGE_HIGH) << shift) });
    }
    sio().gpio_oe_clr().write(|w| unsafe { w.bits(mask) });
    state.claimed &= !mask;
}

/// The lines a handle owns, as SIO function with the pad's input enabled.
fn claim_lines(mask: u32) {
    for line in 0..LINES {
        if mask & (1 << line) == 0 {
            continue;
        }
        sio().gpio_oe_clr().write(|w| unsafe { w.bits(1 << line) });
        sio().gpio_out_clr().write(|w| unsafe { w.bits(1 << line) });
        pads()
            .gpio(line as usize)
            .modify(|_, w| w.ie().set_bit().od().clear_bit());
        io().gpio(line as usize)
            .gpio_ctrl()
            .write(|w| w.funcsel().sio());
    }
}

fn set_bias(line: u32, bias: Bias) {
    pads().gpio(line as usize).modify(|_, w| {
        w.pue()
            .bit(bias == Bias::PullUp)
            .pde()
            .bit(bias == Bias::PullDown)
    });
}

/// GPIO lines owned by one driver, with their own edge queue.
pub struct PicoGpio {
    slot: usize,
    owned: u32,
}

impl PicoGpio {
    fn owns(&self, line: u32) -> Result<u32, BusError> {
        let bit = 1u32.checked_shl(line).ok_or(BusError::Invalid)?;
        if line >= LINES || self.owned & bit == 0 {
            return Err(BusError::Invalid);
        }
        Ok(bit)
    }
}

impl Gpio for PicoGpio {
    fn configure(&mut self, line: u32, config: LineConfig) -> Result<(), BusError> {
        let bit = self.owns(line)?;
        let (bank, shift) = ((line / 8) as usize, 4 * (line % 8));
        // A line that reports any edge has both enabled in hardware, so that
        // two edges between handler passes are seen as two; the handler
        // drops the polarity the caller did not ask for.
        let any = config.edges.rising || config.edges.falling;
        let enable = if any { EDGE_LOW | EDGE_HIGH } else { 0 };
        critical_section::with(|cs| {
            let mut state = STATE.borrow_ref_mut(cs);
            // Edges already latched were asked for under the configuration
            // in force when they came: queue them under it first, as the
            // handler would have.
            service_bank(&mut state, line / 8, TsSource::DriverRead);
            let q = &mut state.queues[self.slot];
            let before = (io().proc0_inte(bank).read().bits() >> shift) & (EDGE_LOW | EDGE_HIGH);
            q.rising = (q.rising & !bit) | if config.edges.rising { bit } else { 0 };
            q.falling = (q.falling & !bit) | if config.edges.falling { bit } else { 0 };
            if before == 0 && enable != 0 {
                // A latch set while the line was not reporting is not an edge
                // the caller asked for.
                io().intr(bank)
                    .write(|w| unsafe { w.bits((EDGE_LOW | EDGE_HIGH) << shift) });
            }
            // Only now the bias: a released line moving to its new pull is
            // an edge of the new configuration, latched after the clear.
            set_bias(line, config.bias);
            io().proc0_inte(bank).modify(|r, w| unsafe {
                w.bits((r.bits() & !((EDGE_LOW | EDGE_HIGH) << shift)) | (enable << shift))
            });
        });
        match config.direction {
            Direction::Output => sio().gpio_oe_set().write(|w| unsafe { w.bits(bit) }),
            Direction::Input => sio().gpio_oe_clr().write(|w| unsafe { w.bits(bit) }),
        }
        Ok(())
    }

    fn set(&mut self, line: u32, high: bool) -> Result<(), BusError> {
        let bit = self.owns(line)?;
        if high {
            sio().gpio_out_set().write(|w| unsafe { w.bits(bit) });
        } else {
            sio().gpio_out_clr().write(|w| unsafe { w.bits(bit) });
        }
        Ok(())
    }

    fn get(&mut self, line: u32) -> Result<bool, BusError> {
        let bit = self.owns(line)?;
        Ok(sio().gpio_in().read().bits() & bit != 0)
    }

    fn wait_edges(&mut self, out: &mut [GpioEvent], deadline: Instant) -> Result<usize, BusError> {
        loop {
            // The time is read before the queue: an edge queued after this
            // reading happened after it too, so `Timeout` below never hides
            // an edge from before the deadline.
            let expired = instant_now() >= deadline;
            let got = critical_section::with(|cs| {
                let mut state = STATE.borrow_ref_mut(cs);
                // Edges latched but not yet handled, as when the caller has
                // interrupts off, are collected here too.
                service_bank(
                    &mut state,
                    self.owned.trailing_zeros() / 8,
                    TsSource::DriverRead,
                );
                let q = &mut state.queues[self.slot];
                if q.overflow {
                    q.overflow = false;
                    q.len = 0;
                    return Err(BusError::Overflow);
                }
                let mut n = 0;
                while n < out.len() {
                    match q.pop() {
                        Some(e) => {
                            out[n] = e;
                            n += 1;
                        }
                        None => break,
                    }
                }
                Ok(n)
            })?;
            if got > 0 || out.is_empty() {
                return Ok(got);
            }
            if expired {
                return Err(BusError::Timeout);
            }
            core::hint::spin_loop();
        }
    }
}

impl Drop for PicoGpio {
    /// Gives the lines and the queue back.
    fn drop(&mut self) {
        critical_section::with(|cs| {
            let mut state = STATE.borrow_ref_mut(cs);
            release_lines(&mut state, self.owned);
            state.queues[self.slot] = Queue::EMPTY;
        });
    }
}

/// Standard-speed 1-Wire on one line, open drain: the line is driven low or
/// released to the pull-up. Slot timings are Maxim application note 126's
/// recommended values.
pub struct PicoOneWire {
    bit: u32,
}

/// Waits until the timer reads `from + us`: at most `us` microseconds after
/// the reading `from`, and more than `us - 1` (the reading may have been
/// taken just before a tick).
fn wait_us(from: u64, us: u64) {
    while now_us() < from + us {
        core::hint::spin_loop();
    }
}

/// Waits at least `us` microseconds after the reading `from`: one tick more
/// than [`wait_us`], for the protocol's minima.
fn wait_at_least_us(from: u64, us: u64) {
    wait_us(from, us + 1);
}

impl PicoOneWire {
    fn low(&self) {
        sio().gpio_oe_set().write(|w| unsafe { w.bits(self.bit) });
    }

    fn release(&self) {
        sio().gpio_oe_clr().write(|w| unsafe { w.bits(self.bit) });
    }

    fn sample(&self) -> bool {
        sio().gpio_in().read().bits() & self.bit != 0
    }

    /// Reset and presence: low at least 480 us, release, sample 70 us
    /// later, then the rest of a 480 us presence window. Each interval is
    /// timed from a reading taken after its transition, so an interrupt
    /// can lengthen an interval but not shorten it.
    fn reset(&self, deadline: Instant) -> Result<bool, BusError> {
        let low = critical_section::with(|_| {
            if instant_now() >= deadline {
                return Err(BusError::Timeout);
            }
            self.low();
            Ok(now_us())
        })?;
        wait_at_least_us(low, 480);
        let (released, present) = critical_section::with(|_| {
            self.release();
            let t = now_us();
            wait_us(t, 70);
            (t, !self.sample())
        });
        wait_at_least_us(released, 480);
        Ok(present)
    }

    /// One time slot, with interrupts off. `t` is read after the line goes
    /// low, so the true start is at most a tick before it.
    ///
    /// A 1, and every read slot, is low 5 us and released; a read samples
    /// 13 us after `t`, at most 14 us after the start, inside the 15 us
    /// the device holds a 0 valid from it. A 0 is low at least 60 us. Every
    /// slot lasts at least 70 us, so the next one has the recovery time.
    /// Application note 126's 6 us and 9 us are shortened by a microsecond
    /// each for the tick.
    ///
    /// The deadline is checked with interrupts already off, just before the
    /// line is driven, so a slot starts at most a timer tick and a few
    /// instructions after it.
    fn slot(&self, one: bool, deadline: Instant) -> Result<bool, BusError> {
        critical_section::with(|_| {
            if instant_now() >= deadline {
                return Err(BusError::Timeout);
            }
            self.low();
            let t = now_us();
            if one {
                wait_us(t, 5);
                self.release();
                wait_us(t, 13);
                let level = self.sample();
                wait_at_least_us(t, 70);
                Ok(level)
            } else {
                wait_at_least_us(t, 60);
                self.release();
                wait_at_least_us(t, 70);
                Ok(false)
            }
        })
    }
}

impl Drop for PicoOneWire {
    /// Releases the line and gives it back.
    fn drop(&mut self) {
        critical_section::with(|cs| release_lines(&mut STATE.borrow_ref_mut(cs), self.bit));
    }
}

impl OneWire for PicoOneWire {
    fn transaction(
        &mut self,
        write: &[u8],
        read: &mut [u8],
        deadline: Instant,
    ) -> Result<(), BusError> {
        // The reset and every slot check the deadline with interrupts off,
        // just before they drive the line, so none starts more than a timer
        // tick and a few instructions after it; one already started runs to
        // its end. A transaction that reaches the
        // deadline fails with Timeout, whatever else it found.
        let passed = || instant_now() >= deadline;
        let present = self.reset(deadline)?;
        if passed() {
            return Err(BusError::Timeout);
        }
        if !present {
            return Err(BusError::NoPresence);
        }
        for &byte in write {
            for i in 0..8 {
                self.slot(byte & (1 << i) != 0, deadline)?;
            }
        }
        for byte in read.iter_mut() {
            let mut v = 0u8;
            for i in 0..8 {
                if self.slot(true, deadline)? {
                    v |= 1 << i;
                }
            }
            *byte = v;
        }
        if passed() {
            return Err(BusError::Timeout);
        }
        Ok(())
    }
}

type ConsolePins = (
    hal::gpio::Pin<hal::gpio::bank0::Gpio0, hal::gpio::FunctionUart, hal::gpio::PullNone>,
    hal::gpio::Pin<hal::gpio::bank0::Gpio1, hal::gpio::FunctionUart, hal::gpio::PullNone>,
);

/// UART0 at 115200 8N1 on GP0 and GP1.
pub struct Console {
    uart: hal::uart::UartPeripheral<hal::uart::Enabled, pac::UART0, ConsolePins>,
}

impl fmt::Write for Console {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        self.uart.write_full_blocking(s.as_bytes());
        Ok(())
    }
}

/// The board, brought up: clocks at the HAL's defaults (125 MHz system
/// clock), the timer, the console, and the GPIO interrupt unmasked.
pub struct Board {
    pub clock: PicoClock,
    pub console: Console,
    _timer: hal::Timer,
}

impl Board {
    /// Brings the board up. Call once; a second call panics.
    pub fn take() -> Board {
        let mut p = pac::Peripherals::take().expect("Board::take called twice");
        let mut watchdog = hal::Watchdog::new(p.WATCHDOG);
        let clocks = hal::clocks::init_clocks_and_plls(
            XTAL_HZ,
            p.XOSC,
            p.CLOCKS,
            p.PLL_SYS,
            p.PLL_USB,
            &mut p.RESETS,
            &mut watchdog,
        )
        .unwrap_or_else(|_| panic!("clock setup"));
        let timer = hal::Timer::new(p.TIMER, &mut p.RESETS, &clocks);
        let sio = hal::Sio::new(p.SIO);
        let pins = hal::gpio::Pins::new(p.IO_BANK0, p.PADS_BANK0, sio.gpio_bank0, &mut p.RESETS);
        let console_pins: ConsolePins = (pins.gpio0.reconfigure(), pins.gpio1.reconfigure());
        use hal::Clock as _;
        let uart = hal::uart::UartPeripheral::new(p.UART0, console_pins, &mut p.RESETS)
            .enable(
                hal::uart::UartConfig::new(
                    115_200.Hz(),
                    hal::uart::DataBits::Eight,
                    None,
                    hal::uart::StopBits::One,
                ),
                clocks.peripheral_clock.freq(),
            )
            .unwrap_or_else(|_| panic!("UART setup"));
        // SAFETY: the handler only touches state behind a critical section.
        unsafe { pac::NVIC::unmask(pac::Interrupt::IO_IRQ_BANK0) };
        Board {
            clock: PicoClock { _private: () },
            console: Console { uart },
            _timer: timer,
        }
    }

    /// Takes the lines in `mask` if all are free; with `queue`, also a free
    /// queue, which then belongs to those lines. Handing a line back is the
    /// handle's `Drop`.
    fn claim(&mut self, mask: u32, queue: bool) -> Option<Option<usize>> {
        if mask == 0 || mask >> LINES != 0 {
            return None;
        }
        let slot = critical_section::with(|cs| {
            let mut state = STATE.borrow_ref_mut(cs);
            if state.claimed & mask != 0 {
                return None;
            }
            let slot = if queue {
                let slot = state.queues.iter().position(|q| q.owned == 0)?;
                state.queues[slot] = Queue::EMPTY;
                state.queues[slot].owned = mask;
                Some(slot)
            } else {
                None
            };
            state.claimed |= mask;
            Some(slot)
        })?;
        claim_lines(mask);
        Some(slot)
    }

    /// A GPIO handle owning the lines in `mask`, or `None` if a line is out
    /// of range or already taken, every queue is in use, or the lines are
    /// not all in one group of eight (GP0 to GP7, GP8 to GP15, and so on):
    /// the handler reads each group's interrupt status separately, and only
    /// within one read is the order of two edges known to be ambiguous.
    pub fn gpio(&mut self, mask: u32) -> Option<PicoGpio> {
        let bank = mask.trailing_zeros() / 8;
        if mask == 0 || mask & !(0xff << (8 * bank)) != 0 {
            return None;
        }
        let slot = self.claim(mask, true)??;
        Some(PicoGpio { slot, owned: mask })
    }

    /// A 1-Wire bus on `line`, released, with the pad's pull-up on. Real
    /// wiring still wants the bus's 4.7 kOhm pull-up resistor.
    pub fn one_wire(&mut self, line: u32) -> Option<PicoOneWire> {
        let bit = 1u32.checked_shl(line)?;
        self.claim(bit, false)?;
        set_bias(line, Bias::PullUp);
        Some(PicoOneWire { bit })
    }
}

/// Writes `value * 10^exp` in decimal, as the Linux tools print it.
pub struct Decimal(pub i32, pub i8);

impl fmt::Display for Decimal {
    /// Digit by digit, so no power of ten is computed: an `i8` exponent
    /// reaches 10^127.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (value, exp) = (self.0, self.1);
        let mut digits = [0u8; 10];
        let mut n = 0;
        let mut rest = value.unsigned_abs();
        loop {
            digits[n] = b'0' + (rest % 10) as u8;
            n += 1;
            rest /= 10;
            if rest == 0 {
                break;
            }
        }
        // digits[..n] holds |value|, least significant first.
        let digit = |i: usize| char::from(if i < n { digits[i] } else { b'0' });
        if value < 0 {
            f.write_str("-")?;
        }
        if exp >= 0 {
            for i in (0..n).rev() {
                write!(f, "{}", digit(i))?;
            }
            if value != 0 {
                for _ in 0..exp {
                    f.write_str("0")?;
                }
            }
            return Ok(());
        }
        let places = usize::from(exp.unsigned_abs());
        for i in (places..n.max(places + 1)).rev() {
            write!(f, "{}", digit(i))?;
        }
        f.write_str(".")?;
        for i in (0..places).rev() {
            write!(f, "{}", digit(i))?;
        }
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    // The console may be mid-line or not set up; write to UART0 directly.
    struct Raw;
    impl fmt::Write for Raw {
        fn write_str(&mut self, s: &str) -> fmt::Result {
            // SAFETY: polling the FIFO flag and writing the data register.
            let u = unsafe { &*pac::UART0::ptr() };
            for b in s.bytes() {
                while u.uartfr().read().txff().bit_is_set() {}
                u.uartdr().write(|w| unsafe { w.bits(u32::from(b)) });
            }
            Ok(())
        }
    }
    let _ = fmt::write(&mut Raw, format_args!("\nPANIC: {info}\n"));
    loop {
        cortex_m::asm::wfi();
    }
}
