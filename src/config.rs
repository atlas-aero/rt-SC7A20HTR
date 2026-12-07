//! Typed measurement configuration for the SC7A20H register map.
//!
//! Defaults select ±2 g, 100 Hz, high-performance mode, all axes and no interrupts.
//! Block data update and little-endian, 12-bit output are always enabled by the
//! driver. All operating modes use the same signed, left-aligned output format.

/// I²C address selected by the SDO/SA0 pin.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum I2cAddress {
    /// SDO/SA0 connected to logic low: seven-bit address 0x18.
    Low = 0x18,

    /// SDO/SA0 floating or connected to logic high: seven-bit address 0x19.
    High = 0x19,
}

/// Symmetric full-scale measurement range.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum FullScale {
    /// ±2 g, 1024 counts per g.
    #[default]
    G2 = 0,

    /// ±4 g, 512 counts per g.
    G4 = 1,

    /// ±8 g, 256 counts per g.
    G8 = 2,

    /// ±16 g, 128 counts per g.
    G16 = 3,
}

impl FullScale {
    /// Nominal g per signed 12-bit count, following the datasheet §13.13 table.
    ///
    /// The mechanical characteristics table rounds these values to 1/2/4/8 mg.
    pub const fn g_per_count(self) -> f32 {
        match self {
            Self::G2 => 1.0 / 1024.0,
            Self::G4 => 1.0 / 512.0,
            Self::G8 => 1.0 / 256.0,
            Self::G16 => 1.0 / 128.0,
        }
    }
}

/// Operating mode selected by HR in 0x1f and LPen in 0x20.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum OperatingMode {
    /// HR = 0, LPen = 0.
    Normal,

    /// HR = 0, LPen = 1.
    LowPower,

    /// HR = 1, LPen = 0; required for rates above 800 Hz.
    #[default]
    HighPerformance,

    /// HR = 1, LPen = 1.
    Enhanced,
}

/// Nominal output rate before the optional output-rate divider (datasheet v1.1).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum OutputDataRate {
    /// Stop conversions while retaining configuration.
    PowerDown = 0,

    /// 1.56 Hz in all operating modes.
    Hz1_56 = 1,

    /// 12.5 Hz in all operating modes.
    Hz12_5 = 2,

    /// 25 Hz in all operating modes.
    Hz25 = 3,

    /// 50 Hz in all operating modes.
    Hz50 = 4,

    /// 100 Hz in all operating modes.
    #[default]
    Hz100 = 5,

    /// 200 Hz in all operating modes.
    Hz200 = 6,

    /// 400 Hz in all operating modes.
    Hz400 = 7,

    /// 800 Hz in all operating modes.
    Hz800 = 8,

    /// 1.48 kHz, high-performance mode only.
    Hz1480 = 9,

    /// 2.66 kHz, high-performance mode only.
    Hz2660 = 10,

    /// 4.434 kHz, high-performance mode only.
    Hz4434 = 11,
}

/// Output-rate reduction selected by OSR in register 0x1f.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum OutputDivider {
    /// Output at the configured data rate.
    #[default]
    Div1 = 0,

    /// Output at one half of the configured data rate.
    Div2 = 1,

    /// Output at one quarter of the configured data rate.
    Div4 = 2,

    /// Output at one eighth of the configured data rate.
    Div8 = 3,

    /// Output at one sixteenth of the configured data rate.
    Div16 = 4,

    /// Output at one thirty-second of the configured data rate.
    Div32 = 5,
}

/// Digital low-pass coefficient; cutoff depends on mode, rate and divider.
///
/// Refer to the tables in datasheet §13.7; the coefficient is not a fixed cutoff
/// frequency and is not simply a divisor of the output rate in all modes.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum LowPassFilter {
    /// DLPF = 00, coefficient C = 1.
    #[default]
    C1 = 0,

    /// DLPF = 01, coefficient C = 4.
    C4 = 1,

    /// DLPF = 10, coefficient C = 8.
    C8 = 2,

    /// DLPF = 11, coefficient C = 16.
    C16 = 3,
}

/// Electrostatic self-test excitation; this does not evaluate pass/fail criteria.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
#[repr(u8)]
pub enum SelfTest {
    /// Normal measurement without self-test excitation.
    #[default]
    Disabled = 0,

    /// Datasheet self-test 0 (ST = 01).
    Test0 = 1,

    /// Datasheet self-test 1 (ST = 10).
    Test1 = 2,
}

/// Enabled measurement axes or per-axis status flags.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Axes {
    /// X-axis enable or status flag.
    pub x: bool,

    /// Y-axis enable or status flag.
    pub y: bool,

    /// Z-axis enable or status flag.
    pub z: bool,
}

impl Axes {
    /// All three axes enabled.
    pub const ALL: Self = Self {
        x: true,
        y: true,
        z: true,
    };

    /// Encodes the three flags in the register's least significant bits.
    pub(crate) const fn bits(self) -> u8 {
        self.x as u8 | (self.y as u8) << 1 | (self.z as u8) << 2
    }

    /// Decodes the three flags from the least significant bits.
    pub(crate) const fn from_bits(bits: u8) -> Self {
        Self {
            x: bits & 1 != 0,
            y: bits & 2 != 0,
            z: bits & 4 != 0,
        }
    }
}

impl Default for Axes {
    fn default() -> Self {
        Self::ALL
    }
}

/// Routing of the data-ready signal to the interrupt pins.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum DataReadyInterrupt {
    /// Do not route data-ready to either interrupt pin.
    #[default]
    Disabled,

    /// Route data-ready to INT1.
    Int1,

    /// Route data-ready to INT2.
    Int2,

    /// Route data-ready to both interrupt pins.
    Both,
}

/// Common electrical configuration for INT1 and INT2.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct InterruptConfig {
    /// Pins receiving the data-ready signal.
    pub data_ready: DataReadyInterrupt,

    /// Assert interrupt outputs low instead of high.
    pub active_low: bool,

    /// Use open-drain outputs instead of push-pull; requires external pull-ups.
    pub open_drain: bool,
}

/// Complete configuration owned by this driver.
///
/// Applying this configuration resets CTRL1–CTRL6 and mode control, disables
/// FIFO/high-pass filtering and removes previous interrupt routing. It always
/// enables block data update, little-endian output and four-wire SPI.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct Configuration {
    /// Measurement range used for conversion to physical units.
    pub full_scale: FullScale,

    /// Power/performance tradeoff of the measurement engine.
    pub operating_mode: OperatingMode,

    /// Base output rate or power-down selection.
    pub output_data_rate: OutputDataRate,

    /// Additional output-rate reduction.
    pub output_divider: OutputDivider,

    /// Internal digital low-pass filter coefficient.
    pub low_pass_filter: LowPassFilter,

    /// Axes included in each measurement; disabled axes have no valid output.
    pub axes: Axes,

    /// Optional self-test excitation added to measured acceleration.
    pub self_test: SelfTest,

    /// Data-ready routing and interrupt pin electrical settings.
    pub interrupts: InterruptConfig,
}

/// A configuration rejected before any hardware register is changed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ConfigurationError {
    /// Rates above 800 Hz require high-performance mode.
    HighPerformanceRequired,

    /// An active measurement must enable at least one axis.
    NoAxesEnabled,
}

impl Configuration {
    /// Checks the operating-mode/rate combination and axis selection.
    pub fn validate(&self) -> Result<(), ConfigurationError> {
        if self.output_data_rate as u8 > 8 && self.operating_mode != OperatingMode::HighPerformance {
            return Err(ConfigurationError::HighPerformanceRequired);
        }

        if self.output_data_rate != OutputDataRate::PowerDown && self.axes.bits() == 0 {
            return Err(ConfigurationError::NoAxesEnabled);
        }

        Ok(())
    }

    /// Encodes HR, OSR and the high DLPF bit in mode control (0x1f).
    pub(crate) fn mode_register(self) -> u8 {
        let hr = matches!(
            self.operating_mode,
            OperatingMode::HighPerformance | OperatingMode::Enhanced
        );

        (self.output_divider as u8) << 4 | (self.low_pass_filter as u8 & 2) | u8::from(hr)
    }

    /// Encodes output rate, LPen and axes in CTRL1.
    pub(crate) fn ctrl1(self) -> u8 {
        let low_power = matches!(self.operating_mode, OperatingMode::LowPower | OperatingMode::Enhanced);

        (self.output_data_rate as u8) << 4 | u8::from(low_power) << 3 | self.axes.bits()
    }

    /// Encodes BDU, range, the low DLPF bit and self-test in CTRL4.
    pub(crate) fn ctrl4(self) -> u8 {
        0x80 | (self.full_scale as u8) << 4 | (self.low_pass_filter as u8 & 1) << 3 | (self.self_test as u8) << 1
    }

    /// Encodes INT1 data-ready routing in CTRL3.
    pub(crate) fn ctrl3(self) -> u8 {
        if matches!(
            self.interrupts.data_ready,
            DataReadyInterrupt::Int1 | DataReadyInterrupt::Both
        ) {
            0x10
        } else {
            0
        }
    }

    /// Encodes INT2 routing and common interrupt electrical settings in CTRL6.
    pub(crate) fn ctrl6(self) -> u8 {
        let int2 = matches!(
            self.interrupts.data_ready,
            DataReadyInterrupt::Int2 | DataReadyInterrupt::Both
        );

        u8::from(int2) << 3 | u8::from(self.interrupts.active_low) << 1 | u8::from(self.interrupts.open_drain)
    }
}
