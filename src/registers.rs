//! Register addresses in the default SPI bank, shared with the I²C interface.

/// Device identification register.
pub(crate) const WHO_AM_I: u8 = 0x0f;

/// Expected SC7A20H identification value.
pub(crate) const DEVICE_ID: u8 = 0x11;

/// Oversampling, digital low-pass filter and high-performance mode control.
pub(crate) const MODE: u8 = 0x1f;

/// Output data rate, low-power mode and axis enables.
pub(crate) const CTRL1: u8 = 0x20;

/// High-pass filter control.
pub(crate) const CTRL2: u8 = 0x21;

/// INT1 routing and FIFO data width.
pub(crate) const CTRL3: u8 = 0x22;

/// Block data update, byte order, range, filter, self-test and SPI mode.
pub(crate) const CTRL4: u8 = 0x23;

/// FIFO and motion interrupt control.
pub(crate) const CTRL5: u8 = 0x24;

/// INT2 routing, pin polarity and output driver.
pub(crate) const CTRL6: u8 = 0x25;

/// Data availability and overrun flags.
pub(crate) const STATUS: u8 = 0x27;

/// First byte of the six-byte, little-endian acceleration output.
pub(crate) const OUT_X_L: u8 = 0x28;
