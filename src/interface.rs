//! Transport adapters for asynchronous `embedded-hal-async` I²C and four-wire SPI.
//!
//! Adapters are constructed by [`crate::SC7A20HTR::new_i2c`] and
//! [`crate::SC7A20HTR::new_spi`]. The sealed trait is an implementation detail of
//! the generic driver; applications use the sensor API.

use embedded_hal_async::{i2c::I2c, spi::SpiDevice};

/// Prevents implementations with unsupported register protocols.
mod sealed {
    /// Marker implemented only by the built-in transports.
    pub trait Sealed {}
}

/// Register transport used by the sensor driver.
#[allow(async_fn_in_trait)]
pub trait RegisterInterface: sealed::Sealed {
    /// Original HAL bus error, preserved by the driver.
    type Error;

    /// Reads consecutive registers in the default register bank.
    #[doc(hidden)]
    async fn read(&mut self, register: u8, data: &mut [u8]) -> Result<(), Self::Error>;

    /// Writes one register in the default register bank.
    #[doc(hidden)]
    async fn write(&mut self, register: u8, value: u8) -> Result<(), Self::Error>;
}

/// I²C transport using a seven-bit device address.
#[derive(Debug)]
pub struct I2cInterface<I> {
    /// Owned HAL bus or shared-bus proxy.
    pub(crate) bus: I,

    /// Unshifted seven-bit slave address.
    pub(crate) address: u8,
}

impl<I> sealed::Sealed for I2cInterface<I> {}

impl<I: I2c> RegisterInterface for I2cInterface<I> {
    type Error = I::Error;

    async fn read(&mut self, register: u8, data: &mut [u8]) -> Result<(), Self::Error> {
        // I²C bit 7 enables address auto-increment for a burst read.
        let command = register | if data.len() > 1 { 0x80 } else { 0 };

        self.bus.write_read(self.address, &[command], data).await
    }

    async fn write(&mut self, register: u8, value: u8) -> Result<(), Self::Error> {
        self.bus.write(self.address, &[register, value]).await
    }
}

/// Four-wire SPI transport with chip select managed by `SpiDevice`.
#[derive(Debug)]
pub struct SpiInterface<S> {
    /// Owned SPI device, including its chip-select policy.
    pub(crate) device: S,
}

impl<S> sealed::Sealed for SpiInterface<S> {}

impl<S: SpiDevice<u8>> RegisterInterface for SpiInterface<S> {
    type Error = S::Error;

    async fn read(&mut self, register: u8, data: &mut [u8]) -> Result<(), Self::Error> {
        use embedded_hal_async::spi::Operation;

        // SPI bit 7 selects reading; bit 6 independently enables auto-increment.
        let command = [register | 0x80 | if data.len() > 1 { 0x40 } else { 0 }];

        self.device
            .transaction(&mut [Operation::Write(&command), Operation::Read(data)])
            .await
    }

    async fn write(&mut self, register: u8, value: u8) -> Result<(), Self::Error> {
        self.device.write(&[register, value]).await
    }
}
