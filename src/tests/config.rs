//! Datasheet-derived configuration, output-format and status checks.

use crate::config::*;
use crate::{RawAcceleration, Status};

/// Checks every operating-mode and output-rate combination against the mode table.
#[test]
fn mode_and_rate_validation() {
    let modes = [
        (OperatingMode::Normal, 0, 0),
        (OperatingMode::LowPower, 0, 8),
        (OperatingMode::HighPerformance, 1, 0),
        (OperatingMode::Enhanced, 1, 8),
    ];
    let rates = [
        OutputDataRate::PowerDown,
        OutputDataRate::Hz1_56,
        OutputDataRate::Hz12_5,
        OutputDataRate::Hz25,
        OutputDataRate::Hz50,
        OutputDataRate::Hz100,
        OutputDataRate::Hz200,
        OutputDataRate::Hz400,
        OutputDataRate::Hz800,
        OutputDataRate::Hz1480,
        OutputDataRate::Hz2660,
        OutputDataRate::Hz4434,
    ];

    for (mode, hr, lpen) in modes {
        for (rate_code, rate) in rates.into_iter().enumerate() {
            let config = Configuration {
                operating_mode: mode,
                output_data_rate: rate,
                ..Configuration::default()
            };
            let expected = if rate_code > 8 && mode != OperatingMode::HighPerformance {
                Err(ConfigurationError::HighPerformanceRequired)
            } else {
                Ok(())
            };

            assert_eq!(config.validate(), expected);
            assert_eq!(config.mode_register(), hr);
            assert_eq!(config.ctrl1(), (rate_code as u8) << 4 | lpen | 7);
        }
    }
}

/// Verifies that all output-divider and split DLPF encodings match the datasheet.
#[test]
fn divider_and_low_pass_bits() {
    let dividers = [
        OutputDivider::Div1,
        OutputDivider::Div2,
        OutputDivider::Div4,
        OutputDivider::Div8,
        OutputDivider::Div16,
        OutputDivider::Div32,
    ];
    let filters = [
        (LowPassFilter::C1, 0, 0),
        (LowPassFilter::C4, 0, 8),
        (LowPassFilter::C8, 2, 0),
        (LowPassFilter::C16, 2, 8),
    ];

    for (code, divider) in dividers.into_iter().enumerate() {
        for (filter, high, low) in filters {
            let config = Configuration {
                output_divider: divider,
                low_pass_filter: filter,
                ..Configuration::default()
            };

            assert_eq!(config.mode_register(), (code as u8) << 4 | high | 1);
            assert_eq!(config.ctrl4(), 0x80 | low);
        }
    }
}

/// Checks both self-test modes with all ranges while preserving BDU and byte order.
#[test]
fn range_and_self_test_bits() {
    for (range, bits) in [
        (FullScale::G2, 0x00),
        (FullScale::G4, 0x10),
        (FullScale::G8, 0x20),
        (FullScale::G16, 0x30),
    ] {
        for (self_test, st_bits) in [(SelfTest::Disabled, 0), (SelfTest::Test0, 2), (SelfTest::Test1, 4)] {
            let config = Configuration {
                full_scale: range,
                self_test,
                ..Configuration::default()
            };

            assert_eq!(config.ctrl4(), 0x80 | bits | st_bits);
        }
    }
}

/// Verifies all axis combinations and permits disabling all axes only in power-down.
#[test]
fn axes_validation() {
    for bits in 0..8 {
        let mut config = Configuration {
            axes: Axes::from_bits(bits),
            ..Configuration::default()
        };

        assert_eq!(config.ctrl1(), 0x50 | bits);
        assert_eq!(
            config.validate(),
            if bits == 0 {
                Err(ConfigurationError::NoAxesEnabled)
            } else {
                Ok(())
            }
        );

        config.output_data_rate = OutputDataRate::PowerDown;
        assert_eq!(config.validate(), Ok(()));
    }
}

/// Verifies independent interrupt routing, polarity and open-drain fields.
#[test]
fn interrupt_bits() {
    for (routing, ctrl3, ctrl6) in [
        (DataReadyInterrupt::Disabled, 0, 0),
        (DataReadyInterrupt::Int1, 0x10, 0),
        (DataReadyInterrupt::Int2, 0, 8),
        (DataReadyInterrupt::Both, 0x10, 8),
    ] {
        for (active_low, open_drain, flags) in [(false, false, 0), (true, false, 2), (false, true, 1), (true, true, 3)]
        {
            let config = Configuration {
                interrupts: InterruptConfig {
                    data_ready: routing,
                    active_low,
                    open_drain,
                },
                ..Configuration::default()
            };

            assert_eq!(config.ctrl3(), ctrl3);
            assert_eq!(config.ctrl6(), ctrl6 | flags);
        }
    }
}

/// Covers all signed 12-bit outputs, including sign extension and ignored low bits.
#[test]
fn all_signed_output_values_decode() {
    for count in -2048_i16..=2047 {
        let bytes = ((count << 4) | 0x0f).to_le_bytes();
        let raw = RawAcceleration::from_bytes([bytes[0], bytes[1], bytes[0], bytes[1], bytes[0], bytes[1]]);

        assert_eq!(
            raw,
            RawAcceleration {
                x: count,
                y: count,
                z: count
            }
        );
    }
}

/// Reproduces the positive and negative conversion examples in datasheet §13.13.
#[test]
fn physical_units_follow_datasheet_conversion_table() {
    for (range, expected) in [
        (FullScale::G2, 1.0),
        (FullScale::G4, 2.0),
        (FullScale::G8, 4.0),
        (FullScale::G16, 8.0),
    ] {
        let raw = RawAcceleration::from_bytes([0, 0x40, 0, 0xe0, 0, 0xc0]);
        let acceleration = raw.to_g(range);

        assert_eq!(acceleration.x, expected);
        assert_eq!(acceleration.y, -expected / 2.0);
        assert_eq!(acceleration.z, -expected);
        assert_eq!(
            acceleration.to_m_s2(),
            [expected * 9.806_65, -expected / 2.0 * 9.806_65, -expected * 9.806_65]
        );
    }
}

/// Verifies each status bit independently, avoiding inferred aggregate flags.
#[test]
fn status_flags_decode_independently() {
    for bits in 0_u8..=255 {
        let status = Status::from_byte(bits);

        assert_eq!(status.data_ready.x, bits & 1 != 0);
        assert_eq!(status.data_ready.y, bits & 2 != 0);
        assert_eq!(status.data_ready.z, bits & 4 != 0);
        assert_eq!(status.all_data_ready, bits & 8 != 0);
        assert_eq!(status.overrun.x, bits & 16 != 0);
        assert_eq!(status.overrun.y, bits & 32 != 0);
        assert_eq!(status.overrun.z, bits & 64 != 0);
        assert_eq!(status.any_overrun, bits & 128 != 0);
    }
}
