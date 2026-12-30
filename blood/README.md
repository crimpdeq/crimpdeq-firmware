# Crimpdeq firmware in Blood

The Crimpdeq firmware for PCB V4, rewritten in [Blood](https://blood-lang.org/). It is an experiment next to the Rust
firmware in this repository, which stays the one to use.

It has the same BLE protocol, commands, calibration models, flash records, LED states, sleep timeouts and advertising
intervals, so the same apps work with it, and it keeps the calibration and the sample rate that the Rust firmware
stored.

> [!WARNING]
> This firmware is new. It ran on one board, against a Mac, for a few minutes at a time. It never ran from the battery
> or with a phone.

## Build and flash

The build needs macOS on Apple silicon, or Linux on x86-64 or ARM64, and
[espflash](https://github.com/esp-rs/espflash) 4. Only macOS is tested. Run these in this directory:

```bash
scripts/setup.sh       # Once: downloads the compiler and the libraries, about 600 MB, to .toolchain
scripts/build.sh
espflash flash --chip esp32c3 --partition-table ../partitions.csv build/crimpdeq.elf
```

Or with esptool:

```bash
esptool --chip esp32c3 write_flash 0 build/crimpdeq-full.bin
```

Neither one touches the calibration and the sample rate, which are at the end of the flash. Erasing the flash does.

`DEVICE_NAME`, `DEVICE_ID` and `DEVICE_VERSION_NUMBER` replace the defaults of
[`src/config.blood`](src/config.blood). `MOCK=1` simulates the load cell and the battery, for boards without them:

```bash
DEVICE_NAME=Progressor_1234 MOCK=1 scripts/build.sh
```

## How it works

Blood has no RISC-V target. `scripts/build.sh` compiles to LLVM IR for 32-bit WebAssembly, retargets the IR to the
ESP32-C3, and links it with Espressif's clang. Espressif's BLE controller and PHY libraries, which the Rust firmware
uses too, and the functions of the boot ROM are the only code from elsewhere: there is no RTOS, HAL or BLE host
library.

| File                               | Contents                                                        |
| ---------------------------------- | --------------------------------------------------------------- |
| `src/main.blood`                   | Main loop, LED, USB check, links the parts                      |
| `src/kernel.blood`                 | Time, interrupts, the controller task, semaphores, queues, heap |
| `src/chip.blood`                   | Clocks and power at boot                                        |
| `src/sleep.blood`                  | Light and deep sleep                                            |
| `src/radio.blood`                  | Runs Espressif's BLE controller library and the PHY             |
| `src/ble.blood`                    | BLE host: advertising, connection, GATT server                  |
| `src/dev.blood`                    | Progressor protocol and the state of the device                 |
| `src/cell.blood`                   | ADS1220, commands that sample it, measurement                   |
| `src/gauge.blood`                  | MAX17048 fuel gauge and the low battery check                   |
| `src/cal.blood`, `wire.blood`      | Calibration models and their BLE payloads                       |
| `src/persist.blood`, `flash.blood` | Stored calibration and sample rate                              |
| `src/hw.blood`, `shim/`            | Access to the hardware: registers, assembly, linker script      |

## Tests

```bash
.toolchain/blood/blood test                             # Unit tests, on the computer
EMULATOR=1 MOCK=1 scripts/build.sh                      # The whole firmware, without the radio library, in
QEMU=.../qemu-system-riscv32 tests/emulator/client.py   # Espressif's QEMU, with a simulated phone
```

`build/crimpdeq.bin` is then the test build, so build again before flashing.
