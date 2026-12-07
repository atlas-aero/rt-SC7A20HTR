//! End-to-end async bus protocol, lifecycle, recovery and cancellation tests.

use core::{future::Future, task::Context};

use embedded_hal_async::delay::DelayNs;
use futures::{executor::block_on, task::noop_waker_ref};
use mockall::Sequence;

use crate::config::*;
use crate::mocks::*;
use crate::{Error, RawAcceleration, SC7A20HTR};

/// Constructors and release neither access the bus nor implicitly configure hardware.
#[test]
fn constructors_and_release_perform_no_io() {
    let sensor = SC7A20HTR::new_i2c(MockI2c::new(), I2cAddress::High);
    assert!(sensor.configuration().is_none());
    let _bus = sensor.release();

    let sensor = SC7A20HTR::new_spi(MockSpi::new());
    assert!(sensor.configuration().is_none());
    let _device = sensor.release();
}

/// Both seven-bit I²C addresses use repeated-start reads and the 0xa8 burst command.
#[test]
fn initialize_and_measure_over_i2c() {
    for (address, wire_address) in [(I2cAddress::Low, 0x18), (I2cAddress::High, 0x19)] {
        let mut bus = MockI2c::new();
        let mut timer = MockDelay::new();
        let mut sequence = Sequence::new();

        delay(&mut timer, &mut sequence, 1_000_000);
        i2c_read(&mut bus, &mut sequence, wire_address, 0x0f, &[0x11], Ok(()));
        default_i2c_configuration(&mut bus, &mut timer, &mut sequence, wire_address);
        i2c_read(&mut bus, &mut sequence, wire_address, 0x27, &[0x0f], Ok(()));
        i2c_read(
            &mut bus,
            &mut sequence,
            wire_address,
            0xa8,
            &[0, 0x40, 0, 0xc0, 0xf0, 0x7f],
            Ok(()),
        );

        block_on(async {
            let mut sensor = SC7A20HTR::new_i2c(bus, address);
            sensor.initialize(Configuration::default(), &mut timer).await.unwrap();

            assert_eq!(sensor.configuration(), Some(&Configuration::default()));

            let sample = sensor.read_if_ready().await.unwrap().unwrap();
            assert_eq!([sample.x, sample.y, sample.z], [1.0, -1.0, 2047.0 / 1024.0]);
        });
    }
}

/// SPI reads set the read bit and use auto-increment only for multi-byte output.
#[test]
fn initialize_and_measure_over_spi() {
    let mut device = MockSpi::new();
    let mut timer = MockDelay::new();
    let mut sequence = Sequence::new();

    delay(&mut timer, &mut sequence, 1_000_000);
    spi_read(&mut device, &mut sequence, 0x8f, &[0x11], Ok(()));
    default_spi_configuration(&mut device, &mut timer, &mut sequence);
    spi_read(&mut device, &mut sequence, 0xa7, &[0xff], Ok(()));
    spi_read(
        &mut device,
        &mut sequence,
        0xe8,
        &[0, 0x80, 0xf0, 0xff, 0x10, 0],
        Ok(()),
    );

    block_on(async {
        let mut sensor = SC7A20HTR::new_spi(device);
        sensor.initialize(Configuration::default(), &mut timer).await.unwrap();

        let status = sensor.status().await.unwrap();
        assert!(status.any_overrun);
        assert!(status.all_data_ready);
        assert_eq!(
            sensor.read_raw().await.unwrap(),
            RawAcceleration { x: -2048, y: -1, z: 1 }
        );
    });
}

/// Unexpected identity and failed identity reads never write configuration registers.
#[test]
fn initialization_rejects_bad_identity_and_bus_errors() {
    for (id, result, expected) in [
        (0x33, Ok(()), Error::UnexpectedDeviceId { actual: 0x33 }),
        (0x11, Err(BusError::Fault), Error::Bus(BusError::Fault)),
    ] {
        let mut bus = MockI2c::new();
        let mut timer = MockDelay::new();
        let mut sequence = Sequence::new();

        delay(&mut timer, &mut sequence, 1_000_000);
        i2c_read(&mut bus, &mut sequence, 0x19, 0x0f, &[id], result);

        block_on(async {
            let mut sensor = SC7A20HTR::new_i2c(bus, I2cAddress::High);
            assert_eq!(
                sensor.initialize(Configuration::default(), &mut timer).await,
                Err(expected)
            );
            assert_eq!(sensor.read_raw().await, Err(Error::NotConfigured));
            assert!(sensor.configuration().is_none());
        });
    }
}

/// Read methods reject unconfigured clients without issuing transactions.
#[test]
fn measurements_require_configuration() {
    block_on(async {
        let mut sensor = SC7A20HTR::new_i2c(MockI2c::new(), I2cAddress::High);

        assert_eq!(sensor.read_raw().await, Err(Error::NotConfigured));
        assert_eq!(sensor.read_acceleration().await, Err(Error::NotConfigured));
        assert_eq!(sensor.read_if_ready().await, Err(Error::NotConfigured));
    });
}

/// Invalid parameters preserve the existing configuration and perform no extra I/O.
#[test]
fn invalid_configuration_preserves_previous_state() {
    let mut bus = MockI2c::new();
    let mut timer = MockDelay::new();
    let mut sequence = Sequence::new();
    default_i2c_configuration(&mut bus, &mut timer, &mut sequence, 0x19);

    block_on(async {
        let mut sensor = SC7A20HTR::new_i2c(bus, I2cAddress::High);
        sensor.configure(Configuration::default(), &mut timer).await.unwrap();

        let invalid = Configuration {
            operating_mode: OperatingMode::LowPower,
            output_data_rate: OutputDataRate::Hz4434,
            ..Configuration::default()
        };
        let expected = Err(Error::InvalidConfiguration(ConfigurationError::HighPerformanceRequired));

        assert_eq!(sensor.configure(invalid, &mut timer).await, expected);
        assert_eq!(sensor.initialize(invalid, &mut timer).await, expected);
        assert_eq!(sensor.configuration(), Some(&Configuration::default()));
    });
}

/// No output transaction is performed until all enabled axes have unread data.
#[test]
fn not_ready_does_not_consume_output() {
    let mut bus = MockI2c::new();
    let mut timer = MockDelay::new();
    let mut sequence = Sequence::new();
    default_i2c_configuration(&mut bus, &mut timer, &mut sequence, 0x19);
    i2c_read(&mut bus, &mut sequence, 0x19, 0x27, &[0x03], Ok(()));

    block_on(async {
        let mut sensor = SC7A20HTR::new_i2c(bus, I2cAddress::High);
        sensor.configure(Configuration::default(), &mut timer).await.unwrap();
        assert_eq!(sensor.read_if_ready().await, Ok(None));
    });
}

/// Alternate configuration reaches the correct registers and polls only enabled axes.
#[test]
fn non_default_configuration_and_axis_selection() {
    let mut bus = MockI2c::new();
    let mut timer = MockDelay::new();
    let mut sequence = Sequence::new();
    let configuration = Configuration {
        full_scale: FullScale::G16,
        operating_mode: OperatingMode::Enhanced,
        output_data_rate: OutputDataRate::Hz800,
        output_divider: OutputDivider::Div32,
        low_pass_filter: LowPassFilter::C16,
        axes: Axes {
            x: true,
            y: false,
            z: true,
        },
        self_test: SelfTest::Test1,
        interrupts: InterruptConfig {
            data_ready: DataReadyInterrupt::Both,
            active_low: true,
            open_drain: true,
        },
    };

    for bytes in [
        [0x20, 7],
        [0x1f, 0x53],
        [0x21, 0],
        [0x22, 0x10],
        [0x23, 0xbc],
        [0x24, 0],
        [0x25, 0x0b],
    ] {
        i2c_write(&mut bus, &mut sequence, 0x18, bytes, Ok(()));
    }

    delay(&mut timer, &mut sequence, 1_000_000);
    i2c_read(&mut bus, &mut sequence, 0x18, 0xa8, &[0; 6], Ok(()));
    i2c_write(&mut bus, &mut sequence, 0x18, [0x20, 0x8d], Ok(()));
    delay(&mut timer, &mut sequence, 1_000_000);
    i2c_read(&mut bus, &mut sequence, 0x18, 0x27, &[0x05], Ok(()));
    i2c_read(&mut bus, &mut sequence, 0x18, 0xa8, &[0, 0x40, 0, 0, 0, 0xc0], Ok(()));

    block_on(async {
        let mut sensor = SC7A20HTR::new_i2c(bus, I2cAddress::Low);
        sensor.configure(configuration, &mut timer).await.unwrap();

        assert_eq!(sensor.configuration(), Some(&configuration));

        let sample = sensor.read_if_ready().await.unwrap().unwrap();
        assert_eq!(sample.x, 8.0);
        assert_eq!(sample.z, -8.0);
    });
}

/// Power-down disallows stale measurement reads but leaves status accessible.
#[test]
fn power_down_and_resume() {
    let mut bus = MockI2c::new();
    let mut timer = MockDelay::new();
    let mut sequence = Sequence::new();

    for bytes in DEFAULT_WRITES {
        i2c_write(&mut bus, &mut sequence, 0x19, bytes, Ok(()));
    }

    delay(&mut timer, &mut sequence, 1_000_000);
    i2c_read(&mut bus, &mut sequence, 0x19, 0xa8, &[0; 6], Ok(()));
    i2c_write(&mut bus, &mut sequence, 0x19, [0x20, 0x07], Ok(()));
    delay(&mut timer, &mut sequence, 1_000_000);
    i2c_read(&mut bus, &mut sequence, 0x19, 0x27, &[0], Ok(()));
    default_i2c_configuration(&mut bus, &mut timer, &mut sequence, 0x19);
    i2c_read(&mut bus, &mut sequence, 0x19, 0xa8, &[0; 6], Ok(()));

    block_on(async {
        let mut sensor = SC7A20HTR::new_i2c(bus, I2cAddress::High);
        let stopped = Configuration {
            output_data_rate: OutputDataRate::PowerDown,
            ..Configuration::default()
        };
        sensor.configure(stopped, &mut timer).await.unwrap();

        assert_eq!(sensor.read_raw().await, Err(Error::PoweredDown));
        assert_eq!(sensor.read_acceleration().await, Err(Error::PoweredDown));
        assert_eq!(sensor.read_if_ready().await, Err(Error::PoweredDown));
        assert!(!sensor.status().await.unwrap().all_data_ready);

        sensor.configure(Configuration::default(), &mut timer).await.unwrap();
        assert_eq!(sensor.read_raw().await.unwrap(), RawAcceleration::default());
    });
}

/// Every failing configuration transaction invalidates state and permits a full retry.
#[test]
fn configuration_failure_at_every_transaction_and_recovery() {
    for failed_transaction in 0..9 {
        let mut bus = MockI2c::new();
        let mut timer = MockDelay::new();
        let mut sequence = Sequence::new();
        default_i2c_configuration(&mut bus, &mut timer, &mut sequence, 0x19);

        for (index, bytes) in DEFAULT_WRITES.into_iter().enumerate().take(failed_transaction + 1) {
            let result = if index == failed_transaction {
                Err(BusError::Fault)
            } else {
                Ok(())
            };
            i2c_write(&mut bus, &mut sequence, 0x19, bytes, result);
        }

        if failed_transaction >= 7 {
            delay(&mut timer, &mut sequence, 1_000_000);
            let result = if failed_transaction == 7 {
                Err(BusError::Fault)
            } else {
                Ok(())
            };
            i2c_read(&mut bus, &mut sequence, 0x19, 0xa8, &[0; 6], result);
        }

        if failed_transaction == 8 {
            i2c_write(&mut bus, &mut sequence, 0x19, [0x20, 0x57], Err(BusError::Fault));
        }

        default_i2c_configuration(&mut bus, &mut timer, &mut sequence, 0x19);

        block_on(async {
            let mut sensor = SC7A20HTR::new_i2c(bus, I2cAddress::High);
            sensor.configure(Configuration::default(), &mut timer).await.unwrap();

            assert_eq!(
                sensor.configure(Configuration::default(), &mut timer).await,
                Err(Error::Bus(BusError::Fault))
            );
            assert!(sensor.configuration().is_none());
            assert_eq!(sensor.read_raw().await, Err(Error::NotConfigured));

            sensor.configure(Configuration::default(), &mut timer).await.unwrap();
            assert_eq!(sensor.configuration(), Some(&Configuration::default()));
        });
    }
}

/// Ordinary acquisition errors preserve the known configuration and can be retried.
#[test]
fn i2c_status_and_sample_errors_are_retryable() {
    let mut bus = MockI2c::new();
    let mut timer = MockDelay::new();
    let mut sequence = Sequence::new();
    default_i2c_configuration(&mut bus, &mut timer, &mut sequence, 0x19);
    i2c_read(&mut bus, &mut sequence, 0x19, 0x27, &[0], Err(BusError::Fault));
    i2c_read(&mut bus, &mut sequence, 0x19, 0xa8, &[0; 6], Err(BusError::Fault));
    i2c_read(&mut bus, &mut sequence, 0x19, 0xa8, &[0; 6], Ok(()));

    block_on(async {
        let mut sensor = SC7A20HTR::new_i2c(bus, I2cAddress::High);
        sensor.configure(Configuration::default(), &mut timer).await.unwrap();

        assert_eq!(sensor.read_if_ready().await, Err(Error::Bus(BusError::Fault)));
        assert_eq!(sensor.read_raw().await, Err(Error::Bus(BusError::Fault)));
        assert_eq!(sensor.configuration(), Some(&Configuration::default()));
        assert_eq!(sensor.read_raw().await.unwrap(), RawAcceleration::default());
    });
}

/// SPI propagates read and write failures without disguising the HAL error.
#[test]
fn spi_bus_errors_and_recovery() {
    let mut device = MockSpi::new();
    let mut timer = MockDelay::new();
    let mut sequence = Sequence::new();
    spi_read(&mut device, &mut sequence, 0x8f, &[0], Err(BusError::Fault));
    spi_write(&mut device, &mut sequence, [0x20, 7], Err(BusError::Fault));
    default_spi_configuration(&mut device, &mut timer, &mut sequence);
    spi_read(&mut device, &mut sequence, 0xe8, &[0; 6], Err(BusError::Fault));
    spi_read(&mut device, &mut sequence, 0xe8, &[0; 6], Ok(()));

    block_on(async {
        let mut sensor = SC7A20HTR::new_spi(device);

        assert_eq!(sensor.device_id().await, Err(Error::Bus(BusError::Fault)));
        assert_eq!(
            sensor.configure(Configuration::default(), &mut timer).await,
            Err(Error::Bus(BusError::Fault))
        );
        assert_eq!(sensor.read_raw().await, Err(Error::NotConfigured));

        sensor.configure(Configuration::default(), &mut timer).await.unwrap();
        assert_eq!(sensor.read_raw().await, Err(Error::Bus(BusError::Fault)));
        assert_eq!(sensor.read_raw().await.unwrap(), RawAcceleration::default());
    });
}

/// A mock-backed delay that suspends the driver after validating the delay request.
struct SuspendedDelay<'a> {
    /// Mock checking the requested delay and its ordering relative to transactions.
    inner: &'a mut MockDelay,
}

impl DelayNs for SuspendedDelay<'_> {
    async fn delay_ns(&mut self, ns: u32) {
        self.inner.delay_ns(ns).await;
        core::future::pending::<()>().await;
    }
}

/// Dropping configuration at an actual suspension point cannot expose stale scaling.
#[test]
fn cancelled_configuration_invalidates_state_and_can_recover() {
    let mut bus = MockI2c::new();
    let mut timer = MockDelay::new();
    let mut sequence = Sequence::new();
    default_i2c_configuration(&mut bus, &mut timer, &mut sequence, 0x19);

    for bytes in DEFAULT_WRITES {
        i2c_write(&mut bus, &mut sequence, 0x19, bytes, Ok(()));
    }

    delay(&mut timer, &mut sequence, 1_000_000);
    default_i2c_configuration(&mut bus, &mut timer, &mut sequence, 0x19);

    let mut sensor = SC7A20HTR::new_i2c(bus, I2cAddress::High);
    block_on(sensor.configure(Configuration::default(), &mut timer)).unwrap();

    {
        let mut suspended = SuspendedDelay { inner: &mut timer };
        let mut future = Box::pin(sensor.configure(Configuration::default(), &mut suspended));
        let mut context = Context::from_waker(noop_waker_ref());

        assert!(future.as_mut().poll(&mut context).is_pending());
    }

    assert!(sensor.configuration().is_none());
    assert_eq!(block_on(sensor.read_raw()), Err(Error::NotConfigured));
    block_on(sensor.configure(Configuration::default(), &mut timer)).unwrap();
    assert_eq!(sensor.configuration(), Some(&Configuration::default()));
}
