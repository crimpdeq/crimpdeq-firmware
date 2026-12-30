# Crimpdeq Firmware

[![Rust CI](https://github.com/crimpdeq/crimpdeq-firmware/actions/workflows/rust_ci.yml/badge.svg)](https://github.com/crimpdeq/crimpdeq-firmware/actions/workflows/rust_ci.yml)
[![Documentation](https://img.shields.io/badge/Documentation-Book-orange.svg)](https://book.crimpdeq.com/)


Meet [Crimpdeq](https://crimpdeq.com), a portable digital force sensor designed for climbers, coaches, and therapists to measure and train finger strength, pulling power, and endurance.

Crimpdeq combines an ESP32-C3 [PCB](https://github.com/crimpdeq/crimpdeq-pcb) with an ADS1220 ratiometric load-cell front end and a MAX17048 fuel gauge, a WH-C100 crane scale, a 3D-printable [case](https://github.com/crimpdeq/crimpdeq-case), and open-source firmware written in Rust.


> [!NOTE]
> If you're interested in reproducing this project or giving it a try, please, reach out! You can contact me via email (sergio.gasquez@gmail.com), [Twitter](https://x.com/Sergio_Gasquez) or [Bluesky](https://bsky.app/profile/sergiogasquez.bsky.social).

## Specs

These specs describe PCB V4 with case [`v4.1.0`](https://github.com/crimpdeq/crimpdeq-case/releases/tag/v4.1.0) and firmware [`v4.1.0`](https://github.com/crimpdeq/crimpdeq-firmware/releases/tag/v4.1.0).

- Rechargeable battery with USB‑C charging, also while switched off
- Battery level reporting with a MAX17048 fuel gauge
- RGB status LED: blue while disconnected, green while connected, red on a low battery. A new color stays on for 2 seconds, then flashes every 3 seconds
- ADS1220 24-bit load-cell ADC
- Communicates via Bluetooth Low Energy (BLE)
- Open-source firmware written in Rust
- Source-available PCB design
- Source-available 3D case design
- Automatic sleep after 4 minutes without a connection, or 10 minutes connected without measuring or sending commands
- Compatible with Tindeq Progressor app ([Android](https://play.google.com/store/apps/details?id=com.progressor&hl=es_419) | [iOS](https://apps.apple.com/es/app/tindeq-progressor/id1380412428))
- Compatible with Frez app (formerly ClimbHarder) ([Android](https://play.google.com/store/apps/details?id=com.holdtight.climbharder&pcampaignid=web_share) | [iOS](https://apps.apple.com/us/app/climbharder-no-hang-training/id6730120024))
- Sampling frequency: 175 Hz by default, selectable from 20 to 1000 Hz with the Crimpdeq app and kept across reboots
- Linear, quadratic, or two-segment piecewise linear calibration, fitted on the device and selected with the Crimpdeq app (see [Calibration models](calibration/README.md))
- Design load: 1500 N (≈150 kg), full scale
- Precision:
    - 0.05 kg between 0 and 99 kg
    - 0.1 kg between 100 and 150 kg
- Operating temperature: 0–40 °C
- Dimensions: 87 × 50.5 × 26.3 mm
- Uses the [Tindeq Progressor API](https://tindeq.com/progressor_api/)

## Firmware Versions

Each PCB revision needs its own firmware; use the latest release for your revision:

| PCB revision | Firmware                                                                      |
| ------------ | ----------------------------------------------------------------------------- |
| V1           | [`v0.4.0`](https://github.com/crimpdeq/crimpdeq-firmware/releases/tag/v0.4.0) |
| V2           | [`v2.1.0`](https://github.com/crimpdeq/crimpdeq-firmware/releases/tag/v2.1.0) |
| V3           | [`v3.1.0`](https://github.com/crimpdeq/crimpdeq-firmware/releases/tag/v3.1.0) |
| V4           | [`v4.1.0`](https://github.com/crimpdeq/crimpdeq-firmware/releases/tag/v4.1.0) |

The `main` branch targets PCB V4 ([`v4.0.0`](https://github.com/crimpdeq/crimpdeq-pcb/releases/tag/v4.0.0)), which differs from PCB V3 in:

- Load cell E− returns to GND through the ADS1220 low-side switch, so the firmware sets `PSW = 1` and the bridge is only excited while the ADS1220 converts
- ADS1220 DRDY on GPIO0, which the firmware waits on before each read
- MAX17048 I2C on GPIO6 (SDA) and GPIO7 (SCL), swapped from PCB V3
- XL-2121RGBC-2812B status LED, which needs a 0 code high time of at most 300 ns

PCB V5 ([`v5.0.0`](https://github.com/crimpdeq/crimpdeq-pcb/releases/tag/v5.0.0), pre-release) is not supported yet: its status LED uses different pins ([#106](https://github.com/crimpdeq/crimpdeq-firmware/issues/106)).

## Building and Flashing

The [Crimpdeq Book](https://book.crimpdeq.com/) covers assembly, calibration, charging, and general usage. See [Flash with Web Tools](https://book.crimpdeq.com/firmware/web_tools) to flash a release binary and [Flash with Local Setup](https://book.crimpdeq.com/firmware/local) for prerequisites, flashing, and logs.

With the stable Rust toolchain, the `riscv32imc-unknown-none-elf` target, and [`probe-rs`](https://probe.rs/) installed:

```bash
cargo build --release                  # Build only
cargo run --release                    # Build, flash, and start the firmware
DEFMT_LOG=info cargo run --release     # Same, and open the log monitor
```

To try the firmware without a load cell or battery, build it with simulated readings. The mock build runs on PCB V4 or on an [ESP32-C3 Rust board](https://github.com/esp-rs/esp-rust-board). The load cell repeats pulls that rise from 0 to a peak of up to 30 kg, hold while tiring, and release; calibration reads the weight entered in the app; the battery discharges to 20 % and charges back; and the device logs the idle timeout instead of entering deep sleep:

```bash
cargo run --release --features mock
```

The advertised name, the Progressor ID, and the reported app version come from `DEVICE_NAME`, `DEVICE_ID`, and `DEVICE_VERSION_NUMBER` in [`.cargo/config.toml`](.cargo/config.toml). The calibration (model, curve and points) and the sampling rate are stored in the `calib` and `settings` partitions of [`partitions.csv`](partitions.csv), so erasing the flash also erases the calibration.

The calibration models, their fitting, the flash record and their BLE commands live in the [`calibration`](calibration/README.md) crate, which has no hardware dependencies. Run its tests on the host with:

```bash
cargo test-host
```

An experimental rewrite of this firmware in [Blood](https://blood-lang.org/) is in [`blood`](blood/README.md).

## Contributing
Contributions are welcome! Feel free to:
- Submit PRs for bug fixes or new features
- Test and report issues
- Suggest improvements to documentation

## Issues
If you encounter any issue or want to leave any feedback, please [open an issue](https://github.com/crimpdeq/crimpdeq-firmware/issues/new)

## License

The firmware code is available under [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option.

This README and its code examples keep the software licenses. For the
[Crimpdeq book](https://github.com/crimpdeq/crimpdeq-book) and
[project media](https://github.com/crimpdeq/crimpdeq-promo#license),
check the license notices in the version you use. Third-party material
retains its own terms.

The [PCB](https://github.com/crimpdeq/crimpdeq-pcb/blob/main/LICENSE) and
[case](https://github.com/crimpdeq/crimpdeq-case/blob/main/LICENSE) have separate
hardware licenses. Before placing an order, check the license shipped with
each revision. Fabricators need prior written permission unless that license
expressly allows the service. Check the terms separately before selling parts
or assembled devices.

## Kudos
- @bjoernQ for helping me during the development and developing the [`bleps`](https://github.com/bjoernQ/bleps) crate, which the first versions of this firmware were built on.
- [`trouble`](https://github.com/embassy-rs/trouble), the BLE host stack used by this firmware.
- [hangman](https://github.com/kesyog/hangman) for being an improved version of this project and a great source of inspiration for this project.
- Tindeq for having its API public and allowing for projects like this to exist!
