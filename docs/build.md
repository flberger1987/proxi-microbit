# Firmware development and updates

[Project home](../README.md) · [Set up the SDK](../CONTRIBUTING.md#build-the-firmware) · [First installation](first-install.md)

## Build and update

The tested setup uses nRF Connect SDK 3.4.2, Zephyr 4.4.2 and Zephyr SDK 1.0.1. Run `./setup.sh --firmware` for a project-local SDK. The build script picks up the completed installation in `.tooling/ncs` automatically. Override `ZEPHYR_BASE`, `ZEPHYR_SDK_INSTALL_DIR` and `NCS_VENV` if your SDK is elsewhere. Without the local installation it defaults to `~/ncs/v3.4.2/zephyr`, `~/ncs/toolchains/zephyr-sdk-1.0.1` and `~/ncs/.venv`.

```bash
./imu_orientation/firmware/build_ncs.sh
.venv/bin/python tests/check_link_layout.py
```

This builds the custom bootloader and both application images, then checks addresses, sizes, version markers and HEX contents. It does not write to a device. The compact profile uses LTO and Zephyr’s experimental split Bluetooth controller. See the [radio timer workaround](hardware/xbox-controller-ble-hid.md#radio-and-reset-diagnostics) before changing SDK versions.

Images are under `imu_orientation/firmware/build/ncs/`. The combined `proxi-initial.hex` contains the bootloader, slot A and the boot control record. Use it for [first installation](first-install.md). The two `zephyr.bin` files are linked for different slots.

For an existing robot, follow the [Bluetooth update procedure](hardware/bluetooth-ota.md). It covers target selection, automatic backups, staging and recovery. See the [archived measurements](archive/bluetooth-ota-47-56.md) for previous transfer speeds, timing and linker experiments.

## Flash layout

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
