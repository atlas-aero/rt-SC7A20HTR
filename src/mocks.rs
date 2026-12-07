//! Async HAL mocks and ordered transaction expectations shared by unit tests.

use embedded_hal_async::{delay::DelayNs, i2c, spi};
use mockall::{mock, Sequence};

/// Distinguishable transport error used to verify unchanged error propagation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BusError {
    /// Simulated bus failure.
    Fault,
}

impl i2c::Error for BusError {
    fn kind(&self) -> i2c::ErrorKind {
        i2c::ErrorKind::Other
    }
}

impl spi::Error for BusError {
    fn kind(&self) -> spi::ErrorKind {
        spi::ErrorKind::Other
    }
}

mock! {
    /// Async I²C bus exposing the actual embedded-hal-async transaction boundary.
    pub I2c {}

    impl i2c::ErrorType for I2c { type Error = BusError; }

    impl i2c::I2c for I2c {
        async fn transaction<'a>(&mut self, address: u8, operations: &mut [i2c::Operation<'a>]) -> Result<(), BusError>;
    }
}

mock! {
    /// Async SPI device; one transaction represents one chip-select assertion.
    pub Spi {}

    impl spi::ErrorType for Spi { type Error = BusError; }

    impl spi::SpiDevice<u8> for Spi {
        async fn transaction<'a>(&mut self, operations: &mut [spi::Operation<'a, u8>]) -> Result<(), BusError>;
    }
}

mock! {
    /// Async delay whose timing and ordering are checked without sleeping.
    pub Delay {}

    impl DelayNs for Delay {
        async fn delay_ns(&mut self, ns: u32);
    }
}

/// Expected register writes before the initial output drain, from datasheet §13.
pub const DEFAULT_WRITES: [[u8; 2]; 7] = [
    [0x20, 0x07],
    [0x1f, 0x01],
    [0x21, 0x00],
    [0x22, 0x00],
    [0x23, 0x80],
    [0x24, 0x00],
    [0x25, 0x00],
];

/// Expects one combined register-address/data I²C write.
pub fn i2c_write(
    bus: &mut MockI2c,
    sequence: &mut Sequence,
    address: u8,
    bytes: [u8; 2],
    result: Result<(), BusError>,
) {
    bus.expect_transaction()
        .times(1)
        .in_sequence(sequence)
        .returning(move |actual_address, operations| {
            assert_eq!(actual_address, address);
            assert_eq!(operations.len(), 1);

            match &operations[0] {
                i2c::Operation::Write(actual) => assert_eq!(*actual, bytes),
                _ => panic!("expected a single I²C write"),
            }

            result
        });
}

/// Expects an I²C register read with a repeated start in the same transaction.
pub fn i2c_read(
    bus: &mut MockI2c,
    sequence: &mut Sequence,
    address: u8,
    command: u8,
    data: &[u8],
    result: Result<(), BusError>,
) {
    let data = data.to_vec();

    bus.expect_transaction()
        .times(1)
        .in_sequence(sequence)
        .returning(move |actual_address, operations| {
            assert_eq!(actual_address, address);
            assert_eq!(operations.len(), 2);

            match &operations[0] {
                i2c::Operation::Write(actual) => assert_eq!(*actual, [command]),
                _ => panic!("expected I²C register selection"),
            }

            match &mut operations[1] {
                i2c::Operation::Read(buffer) => buffer.copy_from_slice(&data),
                _ => panic!("expected I²C read after repeated start"),
            }

            result
        });
}

/// Expects one SPI command and value within a single CS assertion.
pub fn spi_write(device: &mut MockSpi, sequence: &mut Sequence, bytes: [u8; 2], result: Result<(), BusError>) {
    device
        .expect_transaction()
        .times(1)
        .in_sequence(sequence)
        .returning(move |operations| {
            assert_eq!(operations.len(), 1);

            match &operations[0] {
                spi::Operation::Write(actual) => assert_eq!(*actual, bytes),
                _ => panic!("expected a single SPI write"),
            }

            result
        });
}

/// Expects SPI command and read phases under the same chip-select assertion.
pub fn spi_read(device: &mut MockSpi, sequence: &mut Sequence, command: u8, data: &[u8], result: Result<(), BusError>) {
    let data = data.to_vec();

    device
        .expect_transaction()
        .times(1)
        .in_sequence(sequence)
        .returning(move |operations| {
            assert_eq!(operations.len(), 2);

            match &operations[0] {
                spi::Operation::Write(actual) => assert_eq!(*actual, [command]),
                _ => panic!("expected SPI command"),
            }

            match &mut operations[1] {
                spi::Operation::Read(buffer) => buffer.copy_from_slice(&data),
                _ => panic!("expected SPI read with CS still asserted"),
            }

            result
        });
}

/// Expects the specified number of nanoseconds at this point in the bus sequence.
pub fn delay(mock: &mut MockDelay, sequence: &mut Sequence, ns: u32) {
    mock.expect_delay_ns()
        .with(mockall::predicate::eq(ns))
        .times(1)
        .in_sequence(sequence)
        .return_const(());
}

/// Expects a complete default I²C configuration, including clearing old output.
pub fn default_i2c_configuration(bus: &mut MockI2c, timer: &mut MockDelay, sequence: &mut Sequence, address: u8) {
    for bytes in DEFAULT_WRITES {
        i2c_write(bus, sequence, address, bytes, Ok(()));
    }

    delay(timer, sequence, 1_000_000);
    i2c_read(bus, sequence, address, 0xa8, &[0; 6], Ok(()));
    i2c_write(bus, sequence, address, [0x20, 0x57], Ok(()));
    delay(timer, sequence, 1_000_000);
}

/// Expects a complete default SPI configuration with the SPI burst command 0xe8.
pub fn default_spi_configuration(device: &mut MockSpi, timer: &mut MockDelay, sequence: &mut Sequence) {
    for bytes in DEFAULT_WRITES {
        spi_write(device, sequence, bytes, Ok(()));
    }

    delay(timer, sequence, 1_000_000);
    spi_read(device, sequence, 0xe8, &[0; 6], Ok(()));
    spi_write(device, sequence, [0x20, 0x57], Ok(()));
    delay(timer, sequence, 1_000_000);
}
