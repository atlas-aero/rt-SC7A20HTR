//! Sensor lifecycle, measurement acquisition and error handling.
//!
//! Constructors perform no I/O. Call [`SC7A20HTR::initialize`] once the board's
//! supply rails are stable. Configuration stops conversion, programs the mode and
//! control registers, waits 1 ms, drains old output, then starts conversion and
//! waits another 1 ms. The delay uses [`embedded_hal_async::delay::DelayNs`].
//!
//! These delays cover register settling, not a complete conversion or filter
//! settling at every rate. Poll data-ready or use an interrupt for acquisition;
//! allow additional samples to settle after changing mode, rate, range or filters.
//! The caller decides polling frequency and timeouts; the driver never busy-waits.
//!
//! A failed configuration write may have reached the sensor. The driver therefore
//! invalidates its cached configuration before writing and refuses measurements
//! until an entire configuration succeeds. Dropping an in-progress configuration
//! future also leaves the cache invalid. Ordinary read failures are retryable.
//! Cancellation of an individual bus operation follows the HAL implementation
//! contract; recover the bus there if needed before retrying configuration.

use core::fmt::{self, Display, Formatter};

use embedded_hal_async::{delay::DelayNs, i2c::I2c, spi::SpiDevice};

use crate::config::{Axes, Configuration, ConfigurationError, FullScale, I2cAddress, OutputDataRate};
use crate::interface::{I2cInterface, RegisterInterface, SpiInterface};
use crate::registers;

/// Driver error retaining the concrete HAL transport error.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Error<E> {
    /// The HAL could not complete a bus transaction.
    Bus(E),

    /// WHO_AM_I did not contain the expected value 0x11.
    UnexpectedDeviceId {
        /// Identification value returned by the sensor.
        actual: u8,
    },

    /// Configuration is inconsistent and was rejected before hardware changes.
    InvalidConfiguration(ConfigurationError),

    /// No complete configuration is known, including after a partial bus failure.
    NotConfigured,

    /// Conversion is disabled in the current configuration.
    PoweredDown,
}

impl<E: Display> Display for Error<E> {
    fn fmt(&self, formatter: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::Bus(error) => write!(formatter, "SC7A20H bus error: {error}"),
            Self::UnexpectedDeviceId { actual } => {
                write!(formatter, "expected SC7A20H ID 0x11, received {actual:#04x}")
            }
            Self::InvalidConfiguration(error) => write!(formatter, "invalid SC7A20H configuration: {error:?}"),
            Self::NotConfigured => formatter.write_str("SC7A20H requires a successful configuration"),
            Self::PoweredDown => formatter.write_str("SC7A20H is powered down"),
        }
    }
}

impl<E: core::error::Error + 'static> core::error::Error for Error<E> {
    fn source(&self) -> Option<&(dyn core::error::Error + 'static)> {
        match self {
            Self::Bus(error) => Some(error),
            _ => None,
        }
    }
}

/// Signed 12-bit acceleration counts, right-aligned and sign-extended.
///
/// Each enabled axis is in -2048..=2047. Values for disabled axes are undefined.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct RawAcceleration {
    /// X-axis count.
    pub x: i16,

    /// Y-axis count.
    pub y: i16,

    /// Z-axis count.
    pub z: i16,
}

impl RawAcceleration {
    /// Converts counts to g using the range active when the sample was acquired.
    pub fn to_g(self, full_scale: FullScale) -> Acceleration {
        let scale = full_scale.g_per_count();

        Acceleration {
            x: f32::from(self.x) * scale,
            y: f32::from(self.y) * scale,
            z: f32::from(self.z) * scale,
        }
    }

    /// Decodes the fixed little-endian, left-aligned 12-bit output format.
    pub(crate) fn from_bytes(bytes: [u8; 6]) -> Self {
        Self {
            x: i16::from_le_bytes([bytes[0], bytes[1]]) >> 4,
            y: i16::from_le_bytes([bytes[2], bytes[3]]) >> 4,
            z: i16::from_le_bytes([bytes[4], bytes[5]]) >> 4,
        }
    }
}

/// Acceleration in g, including gravity and any enabled self-test excitation.
///
/// This is nominal scaling without application-specific offset or gain calibration.
/// Values for disabled axes are undefined, just as in [`RawAcceleration`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Acceleration {
    /// X-axis acceleration in g.
    pub x: f32,

    /// Y-axis acceleration in g.
    pub y: f32,

    /// Z-axis acceleration in g.
    pub z: f32,
}

impl Acceleration {
    /// Converts to an `[x, y, z]` vector in m/s² using standard gravity, 9.80665 m/s².
    pub fn to_m_s2(self) -> [f32; 3] {
        [self.x * 9.806_65, self.y * 9.806_65, self.z * 9.806_65]
    }
}

/// Snapshot of the data availability and overrun register (0x27).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Status {
    /// Individual axes with unread output.
    pub data_ready: Axes,

    /// The hardware ZYXDA flag: all three axes have new data.
    pub all_data_ready: bool,

    /// Individual axes whose unread output was overwritten.
    pub overrun: Axes,

    /// The hardware ZYXOR flag: at least one axis overran.
    pub any_overrun: bool,
}

impl Status {
    /// Decodes the eight status bits independently.
    pub(crate) fn from_byte(byte: u8) -> Self {
        Self {
            data_ready: Axes::from_bits(byte),
            all_data_ready: byte & 0x08 != 0,
            overrun: Axes::from_bits(byte >> 4),
            any_overrun: byte & 0x80 != 0,
        }
    }
}

/// SC7A20HTR client owning its transport and last successful configuration.
#[derive(Debug)]
pub struct SC7A20HTR<IF> {
    /// I²C or SPI register transport, exclusively controlled by this driver.
    interface: IF,

    /// Known hardware configuration; absent until a complete configuration succeeds.
    configuration: Option<Configuration>,
}

impl<I: I2c> SC7A20HTR<I2cInterface<I>> {
    /// Creates an unconfigured I²C client without accessing the bus.
    ///
    /// Use a bus frequency at most 400 kHz and keep CS high. `address` is a
    /// seven-bit address; it must not include the read/write bit.
    pub fn new_i2c(bus: I, address: I2cAddress) -> Self {
        Self {
            interface: I2cInterface {
                bus,
                address: address as u8,
            },
            configuration: None,
        }
    }

    /// Releases the I²C bus without changing the sensor's operating state.
    pub fn release(self) -> I {
        self.interface.bus
    }
}

impl<S: SpiDevice<u8>> SC7A20HTR<SpiInterface<S>> {
    /// Creates an unconfigured four-wire SPI client without accessing the bus.
    ///
    /// The HAL must use mode 3, MSB first, at most 10 MHz. The device must be in
    /// its reset/default lower register bank; three-wire SPI is not supported.
    pub fn new_spi(device: S) -> Self {
        Self {
            interface: SpiInterface { device },
            configuration: None,
        }
    }

    /// Releases the SPI device without changing the sensor's operating state.
    pub fn release(self) -> S {
        self.interface.device
    }
}

impl<IF: RegisterInterface> SC7A20HTR<IF> {
    /// Checks WHO_AM_I and applies a complete measurement configuration.
    ///
    /// Waits 1 ms before reading the identity register. The board must already
    /// provide stable supplies. An identity or transport failure invalidates the
    /// previous configuration; an invalid argument leaves it unchanged.
    /// This does not perform a software reset or check the extended VERSION register.
    pub async fn initialize<D: DelayNs>(
        &mut self,
        configuration: Configuration,
        delay: &mut D,
    ) -> Result<(), Error<IF::Error>> {
        configuration.validate().map_err(Error::InvalidConfiguration)?;
        self.configuration = None;
        delay.delay_ms(1).await;

        let actual = self.device_id().await?;

        if actual != registers::DEVICE_ID {
            return Err(Error::UnexpectedDeviceId { actual });
        }

        self.configure(configuration, delay).await
    }

    /// Applies configuration while conversion is stopped and discards old output.
    ///
    /// This replaces all mode/CTRL1–CTRL6 settings, including interrupt routing.
    /// It does not check identity; use [`Self::initialize`] when first attaching.
    /// After any bus failure, retry the complete operation before reading samples.
    /// On success, wait for new data and allow the selected filters to settle.
    pub async fn configure<D: DelayNs>(
        &mut self,
        configuration: Configuration,
        delay: &mut D,
    ) -> Result<(), Error<IF::Error>> {
        configuration.validate().map_err(Error::InvalidConfiguration)?;
        self.configuration = None;

        // Stop conversion before changing range, mode, byte order or filtering.
        self.write(registers::CTRL1, 0x07).await?;
        self.write(registers::MODE, configuration.mode_register()).await?;
        self.write(registers::CTRL2, 0x00).await?;
        self.write(registers::CTRL3, configuration.ctrl3()).await?;
        self.write(registers::CTRL4, configuration.ctrl4()).await?;
        self.write(registers::CTRL5, 0x00).await?;
        self.write(registers::CTRL6, configuration.ctrl6()).await?;
        delay.delay_ms(1).await;

        // Reading both bytes of each axis releases BDU and clears stale data-ready.
        let mut discarded = [0; 6];
        self.interface
            .read(registers::OUT_X_L, &mut discarded)
            .await
            .map_err(Error::Bus)?;

        self.write(registers::CTRL1, configuration.ctrl1()).await?;
        delay.delay_ms(1).await;
        self.configuration = Some(configuration);

        Ok(())
    }

    /// Returns the last successfully applied configuration, if still known.
    pub fn configuration(&self) -> Option<&Configuration> {
        self.configuration.as_ref()
    }

    /// Reads WHO_AM_I without requiring initialization or changing configuration.
    pub async fn device_id(&mut self) -> Result<u8, Error<IF::Error>> {
        self.read_byte(registers::WHO_AM_I).await
    }

    /// Reads data-ready and overrun flags without consuming acceleration output.
    ///
    /// Available before initialization and in power-down mode.
    pub async fn status(&mut self) -> Result<Status, Error<IF::Error>> {
        self.read_byte(registers::STATUS).await.map(Status::from_byte)
    }

    /// Reads all six output bytes in one burst and decodes signed 12-bit counts.
    ///
    /// BDU prevents an axis's high/low bytes being replaced before both are read.
    /// This method does not check data-ready and can return an earlier sample.
    /// Disabled-axis values are undefined. Requires a known, active configuration.
    pub async fn read_raw(&mut self) -> Result<RawAcceleration, Error<IF::Error>> {
        self.active_configuration()?;

        let mut bytes = [0; 6];
        self.interface.read(registers::OUT_X_L, &mut bytes).await.map_err(Error::Bus)?;

        Ok(RawAcceleration::from_bytes(bytes))
    }

    /// Reads output and converts it to g using the last successful configuration.
    ///
    /// Like [`Self::read_raw`], this does not wait for or check fresh data.
    pub async fn read_acceleration(&mut self) -> Result<Acceleration, Error<IF::Error>> {
        let full_scale = self.active_configuration()?.full_scale;

        self.read_raw().await.map(|sample| sample.to_g(full_scale))
    }

    /// Returns a sample in g only when every enabled axis has unread data.
    ///
    /// Returns `Ok(None)` immediately if data is not ready. Status and output are
    /// separate transactions; new data may arrive between them. To monitor missed
    /// samples, inspect [`Self::status`] and its overrun flags separately.
    pub async fn read_if_ready(&mut self) -> Result<Option<Acceleration>, Error<IF::Error>> {
        let enabled = self.active_configuration()?.axes.bits();

        if self.status().await?.data_ready.bits() & enabled != enabled {
            return Ok(None);
        }

        self.read_acceleration().await.map(Some)
    }

    /// Ensures measurement decoding uses a known configuration with active conversion.
    fn active_configuration(&self) -> Result<&Configuration, Error<IF::Error>> {
        let configuration = self.configuration.as_ref().ok_or(Error::NotConfigured)?;

        if configuration.output_data_rate == OutputDataRate::PowerDown {
            return Err(Error::PoweredDown);
        }

        Ok(configuration)
    }

    /// Reads a single register and preserves its concrete transport error.
    async fn read_byte(&mut self, register: u8) -> Result<u8, Error<IF::Error>> {
        let mut byte = [0];
        self.interface.read(register, &mut byte).await.map_err(Error::Bus)?;

        Ok(byte[0])
    }

    /// Writes a single register and preserves its concrete transport error.
    async fn write(&mut self, register: u8, value: u8) -> Result<(), Error<IF::Error>> {
        self.interface.write(register, value).await.map_err(Error::Bus)
    }
}
