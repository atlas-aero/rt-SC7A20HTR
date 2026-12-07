# Development

Use stable Rust with `rustfmt` and `clippy`. The driver uses native async trait
methods and depends on `embedded-hal-async` 1.0. Keep code `no_std`, allocation-free
and independent of any particular MCU or executor. `mockall` and `futures` are
development dependencies only.

## Structure

| Module | Responsibility |
| --- | --- |
| `src/lib.rs` | Crate documentation, compiling async examples and re-exports |
| `src/config.rs` | Typed configuration, validation and register encoding |
| `src/interface.rs` | Async I²C and SPI transaction framing |
| `src/registers.rs` | Private register addresses |
| `src/sensor.rs` | Initialization, configuration state, acquisition and units |
| `src/mocks.rs` | `mockall` HAL mocks and ordered transaction expectations |
| `src/tests/` | Datasheet-derived unit and protocol tests |

Document structs, fields, variants, methods and non-obvious protocol decisions.
Separate logical sections with blank lines and run `cargo fmt` before submitting
changes. Update both README and Rustdoc when changing the API or supported scope.

## Checks

```sh
cargo fmt --all -- --check
cargo test --locked --all-features
cargo clippy --locked --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps --all-features
```

Check embedded builds without `std`, an allocator or atomics support:

```sh
rustup target add thumbv6m-none-eabi thumbv7em-none-eabihf
cargo build --locked --lib --release --no-default-features --features strict --target thumbv6m-none-eabi
cargo build --locked --lib --release --no-default-features --features strict --target thumbv7em-none-eabihf
```

`Cargo.lock` is included to make development and CI dependency resolution repeatable.
It does not constrain dependencies when this library is consumed by another crate.

## Tests

Tests execute async driver methods with the host-only `futures` executor and
`mockall` implementations of `embedded-hal-async::i2c::I2c`, `spi::SpiDevice` and
`delay::DelayNs`. Mocks assert operation kind, address, bytes, lengths, number of
transactions and ordering, including delays. They do not sleep or require hardware.

Coverage includes both I²C addresses, SPI CS transaction boundaries, read and
auto-increment bits, all operating-mode/rate combinations, register encodings,
all 4096 signed sample values, all 256 status values, physical-unit conversion,
invalid configurations, power-down, per-axis readiness, errors at every
configuration transaction and recovery. Cancellation tests explicitly poll a
future to `Pending` before dropping it to check cache invalidation.

Keep expected register values independent of production encoding helpers. Do not
replace hardware protocol assertions with mocks of the driver's own interface.
