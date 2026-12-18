# Firmware development and updates

[Project home](../README.md) · [Set up the SDK](../CONTRIBUTING.md#build-the-firmware) · [First installation](first-install.md)

## Build and update

The tested setup uses nRF Connect SDK 3.4.2, Zephyr 4.4.2 and Zephyr SDK 1.0.1. Run `./setup.sh --firmware` for a project-local SDK. The build script picks up the completed installation in `.tooling/ncs` automatically. Override `ZEPHYR_BASE`, `ZEPHYR_SDK_INSTALL_DIR` and `NCS_VENV` if your SDK is elsewhere. Without the local installation it defaults to `~/ncs/v3.4.2/zephyr`, `~/ncs/toolchains/zephyr-sdk-1.0.1` and `~/ncs/.venv`.

```bash
./imu_orientation/firmware/build_ncs.sh
.venv/bin/python tests/check_link_layout.py
```

This builds the custom bootloader and both application images, then checks addresses, sizes, version markers and HEX contents. It does not write to a device. The compact profile uses LTO and Zephyr’s experimental split Bluetooth controller. See the [radio timer workaround](hardware/xbox-controller-ble-hid.md#radio-and-reset-diagnostics) before changing SDK versions.

Images are under `imu_orientation/firmware/build/ncs/`. Use `proxi-initial.hex` only for a blank board. It contains the bootloader, slot A and the boot control record. For a Bluetooth update, park Proxi on a stable surface, release the controls, finish calibration, use a stable power source and close the dashboard. The firmware already running on the robot controls the update. **Build 47 and later** lock the drive for a backup or transfer, even with Xbox and CHERRY connected. For build 46 and earlier, first disconnect the controllers. Check the active slot and use the **inactive** slot’s `zephyr/zephyr.bin`. The two binaries have different link addresses.

```bash
# Read the active slot and run an optional link-only test on build 47 or later
.venv/bin/python tools/ota_upload.py --status
.venv/bin/python tools/ota_upload.py --benchmark 128
.venv/bin/python tools/ota_upload.py --backup
# Example only when slot A is active
.venv/bin/python tools/ota_upload.py imu_orientation/firmware/build/ncs/B/zephyr/zephyr.bin
```

The Mac automatically limits the number of unconfirmed blocks to the receiver's capacity. The current uploader supports two in flight when upgrading from build 47 and up to eight on builds 48 through 57. Use `--window 1` for the original one-at-a-time behavior. See [Bluetooth transfer speed](hardware/bluetooth-ota.md#transfer-speed-in-build-48) for timing, recovery and repeatable benchmarks.

Build 55 measures startup on the board from application entry, excluding the bootloader. Open **Input devices** or use `--status` for the recorded times. Before activation the receiver compares the entire image in flash with the CRC32 sent at initialization, including unchanged pages. See the [boot timings, reconnect results and readback verification](hardware/bluetooth-ota.md#build-55-boot-time-and-image-verification).

Build 54 starts Bluetooth without waiting for the LED version scroll. The checkmark and short build label appear while the main loop runs. See the [startup and reconnect comparison](hardware/bluetooth-ota.md#build-54-startup-and-reconnect-measurement).

Build 53 changes the wink on Xbox B. See the [small-update measurement](hardware/bluetooth-ota.md#build-53-small-update-measurement) for the comparison with build 52.

Build 52 groups version data, frequently edited code and constant tables to limit the number of pages rewritten for small changes. See the [linker layout and measurements](hardware/bluetooth-ota.md#build-52-stable-flash-layout). The first migration can change every page.

Build 51 keeps 256-byte writes as the default. A build 51 receiver can test 384 or 512 bytes with `--flash-batch`. The separate `--stage-only` option verifies the new image without requesting a reboot and replaces the previous inactive fallback. A build 50 receiver cannot use either feature until upgraded and restarted. See the [batch comparison and activation procedure](hardware/bluetooth-ota.md#build-51-flash-batches-and-deferred-activation).

Build 50 compares pages before erasing them and writes in batches of up to 256 bytes. See the [measured comparison and receiver repair](hardware/bluetooth-ota.md#build-50-update-and-two-axis-control) for the timing breakdown.

Use a higher build number for an upgrade. Check the running version and slot again after reboot. See the [Bluetooth OTA review](hardware/bluetooth-ota.md) for the transfer sequence, recovery and remaining risks.

The uploader checks the active slot and the image reset vector. `--resume BLOCK` uses the checkpoint confirmed by the device. After reset the last full 128-block checkpoint or completed final block determines the resume position. Without a matching checkpoint, start a new transfer. The legacy `build_flash.sh` requires a separate Zephyr workspace. Its `flash` command erases the entire chip, including bonds, profiles and settings.

| Flash addresses, end exclusive | Purpose | Size |
|---|---|---:|
| `0x00000–0x02000` | Bootloader | 8 KiB |
| `0x02000–0x3F000` | Slot A | 244 KiB |
| `0x3F000–0x7C000` | Slot B | 244 KiB |
| `0x7C000–0x7D000` | Boot control | 4 KiB |
| `0x7D000–0x7E000` | OTA checkpoint | 4 KiB |
| `0x7E000–0x80000` | Settings and bonds | 8 KiB |

**Security boundary.** Use a controlled environment. The Nordic UART Service accepts dashboard commands and updates without separate sender authentication. Xbox pairing protects the controller link only. The CRC32 checks the image stored in flash. Signed images and authenticated write access are still needed for a shared or untrusted environment.

## Tests

```bash
./tests/run.sh
.venv/bin/python -m unittest discover -s tests -p 'test_*.py'
.venv/bin/python tools/virtual_proxi.py --scene 2 --seconds 32 --seed 1
.venv/bin/python tests/hardware_check.py
```

Host tests require a compiler with AddressSanitizer and UndefinedBehaviorSanitizer. `hardware_check.py` defaults to simulation. To check a stationary physical unit, disconnect its controller, close the dashboard and pass `--device "<BLE-ID>"`. It reads version, IR, telemetry and radar, and aborts on motion or missing readings.

After the NCS build on macOS, use Xcode’s LLVM tools and coverage.py for the image and coverage checks.

```bash
.venv/bin/python tests/check_images.py
.venv/bin/python tests/check_coverage.py --check
```

The image test uploads both slots into temporary simulated flash. The coverage check writes `build/coverage/` and enforces 80% line coverage for firmware and telemetry and 95% for `nav_core.c`, `autonomous_nav.c` and `motor_driver.c`. Unexecuted application modules count as uncovered. SDK and bootloader code are excluded. The terrain suite tests 4,096 reproducible cases up to the first move or stop.

## Maintaining the translations

User-facing text keeps its original source string. Add the other language in `tools/telemetry_gui/locales/en.json` for German sources or `de.json` for English sources. Use `Message` from `tools/display_text.py` for text containing runtime values and `tr(widget, source)` for custom painting. The language-aware Qt controls keep the untranslated message for the next switch. Keep BLE identifiers, stored values, keyboard bindings and CSV fields outside the translation layer. Run `.venv/bin/python -m unittest discover -s tests -p 'test_language.py'` to check both languages.
