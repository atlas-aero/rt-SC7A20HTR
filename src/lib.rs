//! Platform-independent driver for the Silan SC7A20HTR three-axis accelerometer.
//!
//! The driver uses asynchronous [`embedded_hal_async`] 1.0 I²C or four-wire SPI, requires
//! neither an allocator nor `std`, and supports all four ranges and operating modes.
//! See [`config`] for configuration and [`sensor`] for acquisition and timing.
//!
//! # I²C example
//!
//! ```no_run
//! use embedded_hal_async::{delay::DelayNs, i2c::I2c};
//! use sc7a20htr::{Configuration, Error, I2cAddress, SC7A20HTR};
//!
//! async fn measure<I: I2c, D: DelayNs>(i2c: I, delay: &mut D) -> Result<(), Error<I::Error>> {
//!     let mut sensor = SC7A20HTR::new_i2c(i2c, I2cAddress::High);
//!     sensor.initialize(Configuration::default(), delay).await?;
//!
//!     // Allow the first conversion and filter settling after configuration.
//!     delay.delay_ms(100).await;
//!     if let Some(acceleration) = sensor.read_if_ready().await? {
//!         let metres_per_second_squared = acceleration.to_m_s2();
//!         let _ = metres_per_second_squared;
//!     }
//!
//!     let i2c = sensor.release();
//!     let _ = i2c;
//!     Ok(())
//! }
//! ```
//!
//! # SPI example
//!
//! Configure the HAL for **mode 3**, MSB first, at most **10 MHz**. A
//! [`embedded_hal_async::spi::SpiDevice`] owns chip-select handling and keeps CS low
//! across the command and data phases. Shared buses can use `embedded-hal-bus`.
//!
//! ```no_run
//! use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
//! use sc7a20htr::{Configuration, Error, SC7A20HTR};
//!
//! async fn setup<S: SpiDevice<u8>, D: DelayNs>(spi: S, delay: &mut D) -> Result<(), Error<S::Error>> {
//!     let mut sensor = SC7A20HTR::new_spi(spi);
//!     sensor.initialize(Configuration::default(), delay).await?;
//!     Ok(())
//! }
//! ```
//!
//! # Hardware assumptions
//!
//! This driver targets the SC7A20H register map (Silan datasheet v1.1). Attach it
//! after power-on/reset, with the SPI register bank at its default (0x00–0x3f).
//! The sensor must not be reconfigured outside this driver while it is in use.
//! Initialization checks WHO_AM_I = 0x11; this alone does not distinguish silicon
//! revisions. FIFO, motion/click interrupts and extended register banking are
//! not exposed. Configuration disables FIFO and high-pass filtering.
#![cfg_attr(not(test), no_std)]
#![cfg_attr(feature = "strict", deny(warnings))]
#![deny(missing_docs)]
#![forbid(unsafe_code)]

pub mod config;
pub mod interface;
pub mod sensor;

mod registers;

pub use config::{Configuration, I2cAddress};
pub use sensor::{Acceleration, Error, RawAcceleration, Status, SC7A20HTR};

#[cfg(test)]
mod mocks;

#[cfg(test)]
mod tests;
