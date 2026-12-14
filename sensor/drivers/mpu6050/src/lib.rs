// SPDX-License-Identifier: BSD-3-Clause
//! InvenSense MPU-6050 accelerometer, gyroscope and temperature sensor, over
//! I2C.
//!
//! Registers follow the MPU-6000/MPU-6050 Register Map and Descriptions
//! (RM-MPU-6000A-00, revision 4.0): sections 4.2 to 4.5 for the sample rate,
//! filter and full-scale settings, 4.18 to 4.20 for the measurements and
//! their sensitivities, 4.30 for power management and 4.34 for `WHO_AM_I`.
//! Timing and the temperature scale come from the Product Specification
//! (PS-MPU-6000A-00, revision 3.1): start-up time for register read and
//! write 20 ms typical and 100 ms maximum, gyroscope zero-rate settling
//! 30 ms, temperature 340 LSB/degC with an offset of -521 LSB at 35 degC.
//!
//! The chip samples continuously; [`Mpu6050::read`] takes the newest
//! measurements in one 14-byte burst, which the register map guarantees come
//! from one sampling instant. No interrupt, FIFO or auxiliary I2C is used.

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

use core::time::Duration;

use sensor_core::bus::{BusError, Clock, I2c, Instant, TsSource};
use sensor_core::sample::{Channel, Flags, Kind, MAX_CHANNELS, Sample, Unit};

/// Address with AD0 low.
pub const ADDR_AD0_LOW: u8 = 0x68;
/// Address with AD0 high.
pub const ADDR_AD0_HIGH: u8 = 0x69;
/// `WHO_AM_I` of an MPU-6050 (and MPU-6000): bits 6 to 1 of the address,
/// with AD0 not reflected and bits 7 and 0 zero.
pub const WHO_AM_I: u8 = 0x68;

const REG_SMPLRT_DIV: u8 = 0x19;
const REG_ACCEL_XOUT_H: u8 = 0x3B;
const REG_PWR_MGMT_1: u8 = 0x6B;
const REG_WHO_AM_I: u8 = 0x75;

/// Section 4.30: set to reset every register; it clears itself once the
/// reset is done. Section 3 gives PWR_MGMT_1's reset value as 0x40 (SLEEP
/// set), but only this bit is checked: completion is what it signals, and
/// Wokwi's model reads 0x00 after a reset.
const DEVICE_RESET: u8 = 1 << 7;
/// SLEEP clear, CLKSEL 1: the PLL with the X gyroscope as reference, which
/// the register map recommends over the internal oscillator.
const PWR_MGMT_1_RUN: u8 = 0x01;

/// Product specification: start-up time for register read and write,
/// 100 ms maximum. Waited after a reset before the chip is read again.
const STARTUP: Duration = Duration::from_millis(100);
/// Product specification: gyroscope zero-rate output settles to within
/// 1 deg/s of its final value in 30 ms.
const GYRO_SETTLE: Duration = Duration::from_millis(30);
/// Budget for one bus transfer.
const TRANSFER: Duration = Duration::from_millis(50);

/// Standard gravity in um/s^2 (9.80665 m/s^2, exact by definition).
const G_UM_S2: i64 = 9_806_650;
/// Temperature: 340 LSB per degC, -521 LSB at 35 degC.
const TEMP_LSB_PER_C: i64 = 340;
const TEMP_OFFSET_LSB: i64 = -521;
const TEMP_OFFSET_MILLI_C: i64 = 35_000;
/// Pi to 18 decimals, for degrees to radians.
const PI_E18: i128 = 3_141_592_653_589_793_238;

/// Accelerometer full-scale range, `AFS_SEL`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AccelRange {
    G2 = 0,
    G4 = 1,
    G8 = 2,
    G16 = 3,
}

impl AccelRange {
    /// Section 4.18: 16384, 8192, 4096 and 2048 LSB/g.
    pub const fn lsb_per_g(self) -> i64 {
        16384 >> (self as u8)
    }
}

/// Gyroscope full-scale range, `FS_SEL`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum GyroRange {
    Dps250 = 0,
    Dps500 = 1,
    Dps1000 = 2,
    Dps2000 = 3,
}

impl GyroRange {
    /// Section 4.20, in LSB per 10 deg/s: 131, 65.5, 32.8 and 16.4 LSB per
    /// deg/s. The last two are the table's rounded figures (131/4 and 131/8
    /// would be 32.75 and 16.375); they are used as printed.
    pub const fn lsb_per_10_dps(self) -> i64 {
        match self {
            GyroRange::Dps250 => 1310,
            GyroRange::Dps500 => 655,
            GyroRange::Dps1000 => 328,
            GyroRange::Dps2000 => 164,
        }
    }
}

/// What [`Mpu6050::init`] programs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    pub accel: AccelRange,
    pub gyro: GyroRange,
    /// `DLPF_CFG`, 0 to 6 (section 4.3); 7 is reserved and refused.
    pub dlpf: u8,
    /// `SMPLRT_DIV`: the sample rate is the gyroscope output rate (8 kHz
    /// with `dlpf` 0, else 1 kHz) divided by `1 + rate_div`.
    pub rate_div: u8,
}

impl Default for Config {
    /// +-2 g, +-250 deg/s, a 44 Hz accelerometer and 42 Hz gyroscope
    /// filter (`DLPF_CFG` 3), 100 samples per second.
    fn default() -> Self {
        Config {
            accel: AccelRange::G2,
            gyro: GyroRange::Dps250,
            dlpf: 3,
            rate_div: 9,
        }
    }
}

impl Config {
    /// `SMPLRT_DIV`, `CONFIG`, `GYRO_CONFIG` and `ACCEL_CONFIG`, in register
    /// order. Self-test bits and `EXT_SYNC_SET` stay zero.
    fn registers(&self) -> [u8; 4] {
        [
            self.rate_div,
            self.dlpf,
            (self.gyro as u8) << 3,
            (self.accel as u8) << 3,
        ]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Bus(BusError),
    /// The device at the address reported this `WHO_AM_I` instead of 0x68.
    /// Look-alikes such as the MPU-6500 (0x70) differ in registers and
    /// temperature scale, and are refused.
    WrongChip(u8),
    /// After a reset and the start-up time, PWR_MGMT_1 still had
    /// DEVICE_RESET set: this is what it read.
    Reset(u8),
    /// The configuration registers read back differently from what was
    /// written, in register order from `SMPLRT_DIV`.
    ConfigMismatch([u8; 4]),
    /// `Config::dlpf` above 6.
    InvalidConfig,
    /// `read` was called before a successful `init`.
    NotInitialized,
    /// The clock cannot represent the deadline.
    Clock,
}

impl From<BusError> for Error {
    fn from(e: BusError) -> Self {
        Error::Bus(e)
    }
}

pub struct Mpu6050<I> {
    i2c: I,
    addr: u8,
    config: Config,
    sensor_id: u32,
    epoch: u32,
    seq: u32,
    initialized: bool,
    announce_epoch: bool,
    initialized_before: bool,
}

impl<I: I2c> Mpu6050<I> {
    /// No bus traffic until [`Mpu6050::init`].
    pub fn new(i2c: I, addr: u8, config: Config, sensor_id: u32, epoch: u32) -> Self {
        Mpu6050 {
            i2c,
            addr,
            config,
            sensor_id,
            epoch,
            seq: 0,
            initialized: false,
            announce_epoch: true,
            initialized_before: false,
        }
    }

    pub fn release(self) -> I {
        self.i2c
    }

    pub fn config(&self) -> Config {
        self.config
    }

    /// Checks `WHO_AM_I`, resets the chip, wakes it on the gyroscope PLL,
    /// programs and reads back the configuration, and waits for the
    /// gyroscope to settle.
    pub fn init<C: Clock>(&mut self, clock: &C) -> Result<(), Error> {
        self.initialized = false;
        if self.config.dlpf > 6 {
            return Err(Error::InvalidConfig);
        }
        let id = self.read_reg(clock, REG_WHO_AM_I)?;
        if id != WHO_AM_I {
            return Err(Error::WrongChip(id));
        }
        self.write_regs(clock, REG_PWR_MGMT_1, &[DEVICE_RESET])?;
        clock.sleep_until(after(clock, STARTUP)?);
        let pwr = self.read_reg(clock, REG_PWR_MGMT_1)?;
        if pwr & DEVICE_RESET != 0 {
            return Err(Error::Reset(pwr));
        }
        self.write_regs(clock, REG_PWR_MGMT_1, &[PWR_MGMT_1_RUN])?;
        let want = self.config.registers();
        self.write_regs(clock, REG_SMPLRT_DIV, &want)?;
        let mut got = [0u8; 4];
        self.i2c.transfer(
            self.addr,
            &[REG_SMPLRT_DIV],
            &mut got,
            after(clock, TRANSFER)?,
        )?;
        if got != want {
            return Err(Error::ConfigMismatch(got));
        }
        clock.sleep_until(after(clock, GYRO_SETTLE)?);
        // A second init is a restart: a new epoch, and the sequence restarts.
        if self.initialized_before {
            self.epoch = self.epoch.wrapping_add(1);
        }
        self.initialized_before = true;
        self.initialized = true;
        self.seq = 0;
        self.announce_epoch = true;
        Ok(())
    }

    /// The newest measurements. Channels 0 to 2 are acceleration along X,
    /// Y and Z in m/s^2 with six decimals (um/s^2), 3 to 5 angular rate
    /// about X, Y and Z in rad/s with six decimals, 6 the die temperature
    /// in degC with three. Each channel's `raw` is the register value. An
    /// acceleration or angular rate word at either end of the 16-bit range
    /// marks the sample [`Flags::SATURATED`]; the temperature's range,
    /// -40 to 85 degC, stays far inside its word.
    pub fn read<C: Clock>(&mut self, clock: &C) -> Result<Sample, Error> {
        if !self.initialized {
            return Err(Error::NotInitialized);
        }
        let mut d = [0u8; 14];
        self.i2c.transfer(
            self.addr,
            &[REG_ACCEL_XOUT_H],
            &mut d,
            after(clock, TRANSFER)?,
        )?;
        let timestamp = clock.now();
        let word = |i: usize| i16::from_be_bytes([d[2 * i], d[2 * i + 1]]);
        // Registers 0x3B to 0x48: accel X, Y, Z, temperature, gyro X, Y, Z.
        let raw = [
            word(0),
            word(1),
            word(2),
            word(4),
            word(5),
            word(6),
            word(3),
        ];

        let mut ch = [Channel::default(); MAX_CHANNELS];
        for (i, &r) in raw[..3].iter().enumerate() {
            ch[i] = channel(r, accel_um_s2(r, self.config.accel), Unit::MetrePerS2, -6);
        }
        for (i, &r) in raw[3..6].iter().enumerate() {
            ch[3 + i] = channel(r, gyro_urad_s(r, self.config.gyro), Unit::RadPerS, -6);
        }
        ch[6] = channel(raw[6], temperature_milli_c(raw[6]), Unit::DegC, -3);

        let mut flags = if self.announce_epoch {
            Flags::NEW_EPOCH
        } else {
            Flags::default()
        };
        if raw[..6].iter().any(|&r| r == i16::MIN || r == i16::MAX) {
            flags = flags.union(Flags::SATURATED);
        }
        let sample = Sample {
            timestamp: timestamp.as_nanos(),
            sensor_id: self.sensor_id,
            seq: self.seq,
            epoch: self.epoch,
            kind: Kind::Imu as u16,
            flags: flags.0,
            ts_source: TsSource::DriverRead as u8,
            nchannels: 7,
            ch,
            ..Sample::default()
        };
        self.announce_epoch = false;
        self.seq = self.seq.wrapping_add(1);
        Ok(sample)
    }

    fn read_reg<C: Clock>(&mut self, clock: &C, reg: u8) -> Result<u8, Error> {
        let mut v = [0u8; 1];
        self.i2c
            .transfer(self.addr, &[reg], &mut v, after(clock, TRANSFER)?)?;
        Ok(v[0])
    }

    /// Writes `values` to consecutive registers from `reg`, in one transfer.
    fn write_regs<C: Clock>(&mut self, clock: &C, reg: u8, values: &[u8]) -> Result<(), Error> {
        let mut buf = [0u8; 5];
        let n = values.len() + 1;
        buf[0] = reg;
        buf[1..n].copy_from_slice(values);
        self.i2c
            .transfer(self.addr, &buf[..n], &mut [], after(clock, TRANSFER)?)?;
        Ok(())
    }
}

fn channel(raw: i16, value: i32, unit: Unit, exp: i8) -> Channel {
    Channel {
        raw: i32::from(raw),
        value,
        unit: unit as u16,
        exp,
        reserved: 0,
    }
}

/// `n / d` rounded to the nearest integer, halves away from zero; `d > 0`.
const fn div_round(n: i128, d: i128) -> i128 {
    if n >= 0 {
        (n + d / 2) / d
    } else {
        -((-n + d / 2) / d)
    }
}

/// Acceleration in um/s^2. At most 16 g, 156.9 m/s^2, so it fits.
pub const fn accel_um_s2(raw: i16, range: AccelRange) -> i32 {
    div_round(raw as i128 * G_UM_S2 as i128, range.lsb_per_g() as i128) as i32
}

/// Angular rate in urad/s. At most about 2000 deg/s, 34.9 rad/s, so it
/// fits.
pub const fn gyro_urad_s(raw: i16, range: GyroRange) -> i32 {
    // raw / (lsb_per_10_dps / 10) deg/s * pi / 180 rad/deg * 10^6 urad/rad.
    let n = raw as i128 * 10 * 1_000_000 * PI_E18;
    let d = range.lsb_per_10_dps() as i128 * 180 * 1_000_000_000_000_000_000;
    div_round(n, d) as i32
}

/// Die temperature in mdegC: 35 degC plus (raw + 521) / 340.
pub const fn temperature_milli_c(raw: i16) -> i32 {
    let n = (raw as i64 - TEMP_OFFSET_LSB) * 1000;
    TEMP_OFFSET_MILLI_C as i32 + div_round(n as i128, TEMP_LSB_PER_C as i128) as i32
}

// The conversions cannot overflow at the ends of the 16-bit range.
const _: () = assert!(accel_um_s2(i16::MIN, AccelRange::G16) == -156_906_400);
const _: () = assert!(gyro_urad_s(i16::MIN, GyroRange::Dps2000) < 0);
const _: () = assert!(gyro_urad_s(i16::MAX, GyroRange::Dps2000) > 0);

fn after<C: Clock>(clock: &C, d: Duration) -> Result<Instant, Error> {
    clock.now().checked_add(d).ok_or(Error::Clock)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sensor_fake::{FakeClock, FakeI2c, RegisterDevice};

    const ADDR: u8 = ADDR_AD0_LOW;

    /// A model of the chip written from the register map: reset values,
    /// a reset that takes effect at once, and data registers holding the
    /// given physical values converted in floating point.
    fn chip(accel_g: [f64; 3], gyro_dps: [f64; 3], temp_c: f64, cfg: Config) -> RegisterDevice {
        let mut d = RegisterDevice::new(ADDR).with_hook(Box::new(|reg, v, regs| {
            if reg == 0x6B && v & 0x80 != 0 {
                regs[0x19..=0x1C].fill(0);
                regs[0x6B] = 0x40;
            }
        }));
        d.regs[0x75] = 0x68;
        d.regs[0x6B] = 0x40;
        let lsb_g = [16384.0, 8192.0, 4096.0, 2048.0][cfg.accel as usize];
        let lsb_dps = [131.0, 65.5, 32.8, 16.4][cfg.gyro as usize];
        let mut put = |reg: usize, v: f64| {
            let w = v.round().clamp(-32768.0, 32767.0) as i16;
            d.regs[reg..reg + 2].copy_from_slice(&w.to_be_bytes());
        };
        for i in 0..3 {
            put(0x3B + 2 * i, accel_g[i] * lsb_g);
            put(0x43 + 2 * i, gyro_dps[i] * lsb_dps);
        }
        put(0x41, (temp_c - 35.0) * 340.0 - 521.0);
        d
    }

    fn rig(dev: RegisterDevice, cfg: Config) -> (FakeClock, Mpu6050<FakeI2c>) {
        let clock = FakeClock::new();
        let bus = FakeI2c::with_device(dev);
        (clock, Mpu6050::new(bus, ADDR, cfg, 7, 1))
    }

    fn values(s: &Sample) -> Vec<i32> {
        s.channels().unwrap().iter().map(|c| c.value).collect()
    }

    #[test]
    fn init_resets_wakes_and_programs_the_chip() {
        let cfg = Config::default();
        let (clock, mut m) = rig(chip([0.0, 0.0, 1.0], [0.0; 3], 25.0, cfg), cfg);
        m.init(&clock).unwrap();
        let bus = m.release();
        let writes: Vec<_> = bus
            .log
            .iter()
            .filter(|t| t.write.len() > 1)
            .map(|t| t.write.clone())
            .collect();
        assert_eq!(
            writes,
            [vec![0x6B, 0x80], vec![0x6B, 0x01], vec![0x19, 9, 3, 0, 0]]
        );
        // WHO_AM_I first, before anything is written.
        assert_eq!(bus.log[0].write, [0x75]);
        // 100 ms start-up after the reset and 30 ms for the gyroscope.
        assert!(clock.now().as_nanos() >= 130_000_000);
    }

    #[test]
    fn every_range_is_programmed_where_the_register_map_puts_it() {
        let cfg = Config {
            accel: AccelRange::G16,
            gyro: GyroRange::Dps1000,
            dlpf: 0,
            rate_div: 7,
        };
        assert_eq!(cfg.registers(), [7, 0, 0b10 << 3, 0b11 << 3]);
    }

    #[test]
    fn a_look_alike_is_refused() {
        let cfg = Config::default();
        let mut dev = chip([0.0; 3], [0.0; 3], 25.0, cfg);
        dev.regs[0x75] = 0x70; // MPU-6500
        let (clock, mut m) = rig(dev, cfg);
        assert_eq!(m.init(&clock), Err(Error::WrongChip(0x70)));
        // Nothing was written to a chip that is not the one expected.
        assert!(m.release().log.iter().all(|t| t.write.len() == 1));
    }

    #[test]
    fn a_reset_that_did_not_take_is_reported() {
        let cfg = Config::default();
        let mut dev = RegisterDevice::new(ADDR);
        dev.regs[0x75] = 0x68;
        dev.regs[0x6B] = 0x01; // left awake: no reset happened
        let (clock, mut m) = rig(dev, cfg);
        // The plain register file stores the 0x80 written.
        assert_eq!(m.init(&clock), Err(Error::Reset(0x80)));
    }

    #[test]
    fn a_reset_is_done_when_its_bit_clears_whatever_else_reads() {
        // Wokwi's model: PWR_MGMT_1 reads 0x00 after a reset, not 0x40.
        let cfg = Config::default();
        let dev = chip([0.0; 3], [0.0; 3], 25.0, cfg).with_hook(Box::new(|reg, v, regs| {
            if reg == 0x6B && v & 0x80 != 0 {
                regs[0x6B] = 0x00;
            }
        }));
        let (clock, mut m) = rig(dev, cfg);
        assert_eq!(m.init(&clock), Ok(()));
    }

    #[test]
    fn a_configuration_that_does_not_read_back_is_reported() {
        let cfg = Config::default();
        let dev = chip([0.0; 3], [0.0; 3], 25.0, cfg).with_hook(Box::new(|reg, v, regs| {
            if reg == 0x6B && v & 0x80 != 0 {
                regs[0x6B] = 0x40;
            }
            if reg == 0x1A {
                regs[0x1A] = 0; // a chip that ignores the filter setting
            }
        }));
        let (clock, mut m) = rig(dev, cfg);
        assert_eq!(m.init(&clock), Err(Error::ConfigMismatch([9, 0, 0, 0])));
        assert_eq!(m.read(&clock), Err(Error::NotInitialized));
    }

    #[test]
    fn a_reserved_filter_setting_is_refused_before_any_traffic() {
        let cfg = Config {
            dlpf: 7,
            ..Config::default()
        };
        let (clock, mut m) = rig(chip([0.0; 3], [0.0; 3], 25.0, cfg), cfg);
        assert_eq!(m.init(&clock), Err(Error::InvalidConfig));
        assert!(m.release().log.is_empty());
    }

    #[test]
    fn reading_before_init_is_refused() {
        let cfg = Config::default();
        let (clock, mut m) = rig(chip([0.0; 3], [0.0; 3], 25.0, cfg), cfg);
        assert_eq!(m.read(&clock), Err(Error::NotInitialized));
    }

    #[test]
    fn one_g_on_each_axis_in_each_range() {
        for (accel, lsb) in [
            (AccelRange::G2, 16384),
            (AccelRange::G4, 8192),
            (AccelRange::G8, 4096),
            (AccelRange::G16, 2048),
        ] {
            let cfg = Config {
                accel,
                ..Config::default()
            };
            let (clock, mut m) = rig(chip([1.0, -1.0, 0.5], [0.0; 3], 25.0, cfg), cfg);
            m.init(&clock).unwrap();
            let s = m.read(&clock).unwrap();
            let ch = s.channels().unwrap();
            assert_eq!((ch[0].raw, ch[1].raw), (lsb, -lsb));
            assert_eq!(&values(&s)[..3], [9_806_650, -9_806_650, 4_903_325]);
            assert!(
                ch[..3]
                    .iter()
                    .all(|c| (c.unit, c.exp) == (Unit::MetrePerS2 as u16, -6))
            );
        }
    }

    #[test]
    fn angular_rate_in_each_range() {
        // 90 deg/s is pi/2 rad/s, 1_570_796 urad/s, wherever 90 deg/s is a
        // whole number of LSB: 11790, 5895, 2952 and 1476.
        for gyro in [
            GyroRange::Dps250,
            GyroRange::Dps500,
            GyroRange::Dps1000,
            GyroRange::Dps2000,
        ] {
            let cfg = Config {
                gyro,
                ..Config::default()
            };
            let (clock, mut m) = rig(chip([0.0; 3], [90.0, -90.0, 0.0], 25.0, cfg), cfg);
            m.init(&clock).unwrap();
            let v = values(&m.read(&clock).unwrap());
            assert_eq!(&v[3..6], [1_570_796, -1_570_796, 0], "{gyro:?}");
        }
    }

    #[test]
    fn temperature_follows_the_product_specification() {
        // -521 LSB is 35 degC; 340 LSB per degC.
        assert_eq!(temperature_milli_c(-521), 35_000);
        assert_eq!(temperature_milli_c(-521 + 340), 36_000);
        assert_eq!(temperature_milli_c(-521 - 340 * 45), -10_000);
        // The register map's formula, raw / 340 + 36.53, agrees to 3 mdegC.
        assert_eq!(temperature_milli_c(0), 36_532);
        // Wokwi's model encodes with the register map's formula: 24 degC as
        // -4260 and -10 degC as -15820, read here as 24.003 and -9.997.
        assert_eq!(temperature_milli_c(-4260), 24_003);
        assert_eq!(temperature_milli_c(-15820), -9_997);
        let cfg = Config::default();
        let (clock, mut m) = rig(chip([0.0; 3], [0.0; 3], 24.0, cfg), cfg);
        m.init(&clock).unwrap();
        let s = m.read(&clock).unwrap();
        let t = s.channels().unwrap()[6];
        assert_eq!(
            (t.raw, t.value, t.unit, t.exp),
            (-4261, 24_000, Unit::DegC as u16, -3)
        );
    }

    #[test]
    fn rounding_is_to_the_nearest_both_ways() {
        // One LSB at +-2 g is 598.5 um/s^2 and a bit.
        assert_eq!(accel_um_s2(1, AccelRange::G2), 599);
        assert_eq!(accel_um_s2(-1, AccelRange::G2), -599);
        // One LSB at 250 deg/s is 133.2 urad/s.
        assert_eq!(gyro_urad_s(1, GyroRange::Dps250), 133);
        assert_eq!(gyro_urad_s(-1, GyroRange::Dps250), -133);
    }

    #[test]
    fn a_reading_at_the_end_of_the_range_is_flagged() {
        let cfg = Config::default();
        let (clock, mut m) = rig(chip([3.0, 0.0, 0.0], [0.0; 3], 25.0, cfg), cfg);
        m.init(&clock).unwrap();
        let s = m.read(&clock).unwrap();
        assert_eq!(s.channels().unwrap()[0].raw, 32767);
        assert!(Flags(s.flags).contains(Flags::SATURATED));
        let (clock, mut m) = rig(chip([0.0; 3], [-300.0, 0.0, 0.0], 25.0, cfg), cfg);
        m.init(&clock).unwrap();
        assert!(Flags(m.read(&clock).unwrap().flags).contains(Flags::SATURATED));
        let (clock, mut m) = rig(chip([1.0; 3], [10.0; 3], 25.0, cfg), cfg);
        m.init(&clock).unwrap();
        assert!(!Flags(m.read(&clock).unwrap().flags).contains(Flags::SATURATED));
    }

    #[test]
    fn one_burst_read_per_sample_and_a_new_epoch_on_restart() {
        let cfg = Config::default();
        let (clock, mut m) = rig(chip([0.0; 3], [0.0; 3], 25.0, cfg), cfg);
        m.init(&clock).unwrap();
        let a = m.read(&clock).unwrap();
        let b = m.read(&clock).unwrap();
        assert_eq!((a.seq, a.epoch, b.seq), (0, 1, 1));
        assert!(Flags(a.flags).contains(Flags::NEW_EPOCH));
        assert!(!Flags(b.flags).contains(Flags::NEW_EPOCH));
        assert_eq!(
            (a.kind(), a.ts_source()),
            (Some(Kind::Imu), Some(TsSource::DriverRead))
        );
        m.init(&clock).unwrap();
        let c = m.read(&clock).unwrap();
        assert_eq!((c.seq, c.epoch), (0, 2));
        let bus = m.release();
        let bursts = bus.log.iter().filter(|t| t.write == [0x3B]).count();
        assert_eq!(bursts, 3);
        assert!(
            bus.log
                .iter()
                .filter(|t| t.write == [0x3B])
                .all(|t| t.read_len == 14)
        );
    }

    #[test]
    fn a_bus_error_is_passed_on() {
        let cfg = Config::default();
        let (clock, mut m) = rig(chip([0.0; 3], [0.0; 3], 25.0, cfg), cfg);
        m.init(&clock).unwrap();
        let mut bus = m.release();
        bus.fail_next = Some(BusError::Nak);
        let mut m = Mpu6050::new(bus, ADDR, cfg, 7, 1);
        assert_eq!(m.init(&clock), Err(Error::Bus(BusError::Nak)));
    }
}
