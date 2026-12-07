# Async driver for the SC7A20HTR accelerometer

Platform-independent Rust driver for the Silan **SC7A20H**, ordering code
**SC7A20HTR**, using [`embedded-hal-async` 1.0](https://docs.rs/embedded-hal-async/1.0.0/embedded_hal_async/).
The crate follows the module and documentation conventions of
[rt-PCA9539](https://github.com/atlas-aero/rt-PCA9539) and
[rt-LTC681X](https://github.com/atlas-aero/rt-LTC681X).

Implemented features:

- Asynchronous I²C and four-wire SPI, including asynchronous configuration delays.
- `no_std`, no allocator, no runtime dependency and no unsafe code.
- ±2 g, ±4 g, ±8 g and ±16 g ranges; signed 12-bit output in every operating mode.
- Normal, low-power, high-performance and enhanced modes.
- All documented output data rates, output dividers and digital low-pass settings.
- Raw counts, acceleration in g and conversion to m/s².
- Per-axis data-ready/overrun status and optional data-ready routing to INT1/INT2.
- Self-test excitation selection, power-down and transport error propagation.
- Configuration validation and invalidation after failed or cancelled configuration.
- Unit tests with `mockall` implementations of the actual async HAL traits.


### I²C

Supply a HAL implementation of async `I2c` and `DelayNs`. The example works inside
an executor such as Embassy; the driver does not choose an executor for you.

```rust
use embedded_hal_async::{delay::DelayNs, i2c::I2c};
use sc7a20htr::config::{FullScale, OutputDataRate};
use sc7a20htr::{Configuration, Error, I2cAddress, SC7A20HTR};

async fn measure<I: I2c, D: DelayNs>(i2c: I, delay: &mut D) -> Result<(), Error<I::Error>> {
    let mut sensor = SC7A20HTR::new_i2c(i2c, I2cAddress::High);
    let configuration = Configuration {
        full_scale: FullScale::G4,
        output_data_rate: OutputDataRate::Hz100,
        ..Configuration::default()
    };

    sensor.initialize(configuration, delay).await?;

    // Allow initial conversions and filter settling for this configuration.
    delay.delay_ms(100).await;

    if let Some(acceleration) = sensor.read_if_ready().await? {
        let [x, y, z] = acceleration.to_m_s2();
        // Consume acceleration in m/s² in the application.
        let _ = (x, y, z);
    }

    // Returns the bus; the sensor continues running in its configured mode.
    let i2c = sensor.release();
    let _ = i2c;

    Ok(())
}
```

Use the **seven-bit** address `I2cAddress::Low` (0x18, SDO/SA0 low) or
`I2cAddress::High` (0x19, SDO/SA0 high or floating). Keep CS high and use an I²C
clock of at most 400 kHz. With SA0 low, the internal SDO pull-up draws additional
current; configuring that pull-up through the extended registers is not exposed.

### SPI

Configure the HAL for **mode 3**, **MSB first**, at most **10 MHz**. Pass an async
`SpiDevice<u8>`, which manages chip select for the whole transaction. If the HAL
only provides `SpiBus`, use an async-capable device adapter, for example from
`embedded-hal-bus` or `embassy-embedded-hal`.

```rust
use embedded_hal_async::{delay::DelayNs, spi::SpiDevice};
use sc7a20htr::{Configuration, Error, SC7A20HTR};

async fn setup<S: SpiDevice<u8>, D: DelayNs>(spi: S, delay: &mut D) -> Result<(), Error<S::Error>> {
    let mut sensor = SC7A20HTR::new_spi(spi);
    sensor.initialize(Configuration::default(), delay).await?;
    Ok(())
}
```

Command and data phases share one CS assertion. Three-wire SPI and extended
SPI register banking are not supported; attach after reset in the default lower
register bank.

## Configuration and measurement

`Configuration::default()` selects all axes, ±2 g, 100 Hz, high-performance mode,
no additional output division, the C=1 digital low-pass filter and no interrupts.
Rates above 800 Hz require high-performance mode and are rejected in other modes.
An active configuration must enable at least one axis.

`initialize()` checks WHO_AM_I = 0x11 and applies the configuration. `configure()`
applies a new configuration without repeating the identity check. Both require an
async delay provider. Supply rails must already be stable before initialization.
Configuration stops conversions, replaces mode control and CTRL1–CTRL6, waits
1 ms, reads out stale output, starts the requested mode and waits another 1 ms.
It enables block data update (BDU), little-endian output and four-wire SPI, and
disables FIFO, high-pass filtering and previous interrupt routing.

The register delays do not cover a full sample period at every rate or filter
settling. Wait for data-ready and allow additional samples to settle after
configuration changes. The example's 100 ms delay is for its 100 Hz/default filter
settings, not a universal settling time. Poll at an application-defined interval
or connect INT1/INT2 using an async GPIO input. The driver has no polling loop.

| Method | Result |
| --- | --- |
| `device_id().await` | WHO_AM_I byte, available before initialization |
| `status().await` | Per-axis and aggregate data-ready/overrun flags |
| `read_raw().await` | Signed, right-aligned 12-bit counts (-2048 through 2047) |
| `read_acceleration().await` | Acceleration in g using the applied full-scale range |
| `read_if_ready().await` | `Some(acceleration)` when every enabled axis is ready; otherwise `None` |
| `configuration()` | Last complete configuration, or `None` after failure/cancellation |
| `release()` | Original bus/device without changing sensor state |

`read_raw()` and `read_acceleration()` do not check freshness. Disabled axes have
undefined output and must be ignored. Reads use a six-byte burst; BDU protects
the high/low bytes of each axis. Status and output reads are separate transactions.
Acceleration includes gravity and any selected self-test excitation.

Nominal conversion follows the explicit data-conversion table in datasheet §13.13:
1024 counts = 1 g at ±2 g; sensitivities are 1024, 512, 256 and 128 counts/g.
The mechanical characteristics table rounds these to 1, 2, 4 and 8 mg/count.
Conversion to m/s² uses standard gravity of 9.80665 m/s². Application-specific
offset/gain calibration is left to the caller.

To stop measurement, apply a configuration with `OutputDataRate::PowerDown`.
Measurement methods then return `Error::PoweredDown`. Apply an active rate again
to resume.

## Error handling and cancellation

HAL errors are returned unchanged inside `Error::Bus`. Invalid configuration is
rejected before any I/O and preserves the previous configuration. After a partial
configuration failure, or after dropping a polled configuration future, the
hardware may already have changed: the cached configuration is invalidated and
measurement methods return `Error::NotConfigured`. Retry a complete `configure()`
or `initialize()` operation to recover. Ordinary read errors preserve configuration.

Cancellation of an in-progress bus operation is governed by the HAL's contract;
recover the bus using that HAL if necessary. The driver requires exclusive control
of sensor registers while it is in use, including when using a shared-bus proxy.

## Scope and hardware validation

The implementation targets the SC7A20H **v1.1 datasheet**, not the SC7A20 or LIS3DH.
WHO_AM_I alone does not distinguish silicon revisions; the extended VERSION
register is not read. FIFO, motion/free-fall/6D/click interrupt generators,
high-pass filtering, extended registers and software reset are not exposed.
Self-test mode selection is provided; automated pass/fail evaluation is not.

Tests verify protocol bytes, configuration, scaling, errors and cancellation using
mocks. **This driver has not yet been validated on physical hardware.**

References:

- [Silan SC7A20H product page](https://www.silan.com.cn/en/index.php/product/details/3235.html).
- [Silan SC7A20H datasheet v1.1, distributor-hosted PDF](https://www.unikeyic.com/media/datasheet/202511/59f66cd3197e2534279e18eca6a9f806.pdf):
  §11 for bus protocols, §13.3–13.9 for configuration, §13.10–13.13 for output.

## Development

See [DEVELOPMENT.md](DEVELOPMENT.md) for checks, test organization and hardware
verification. Public APIs, fields and variants have Rustdoc comments. The `strict`
feature treats compiler warnings as errors; it does not change runtime behavior.

## License

Licensed under either the [MIT license](LICENSE) or the
[Apache License, Version 2.0](LICENSE-APACHE), at your option.
