# ProxiMicro

Zephyr firmware and a desktop dashboard for the **KOSMOS Proxi 620585** hexapod and BBC micro:bit V2. The robot advertises as **Ozzy**. It can connect to an Xbox BLE controller, a CHERRY keyboard and a telemetry client at the same time.

The firmware drives separate walking and turning motors. Two front IR receivers and a tilt-compensated compass support local navigation and heading-controlled dances. The desktop application provides live readings, calibration, radar replay, sound previews and a virtual robot.

**Current firmware** · `1.0.0-ble.43` for `bbc_microbit_v2`. The dashboard includes English and German. The instructions below use the English labels.

## Start with the virtual robot

Run these commands from the repository root on macOS. The simulator uses a host C compiler, Bash and Python 3.12. The dashboard uses PyQt6, pyqtgraph and qasync.

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r tools/requirements.txt -r tests/requirements.txt
./start_dashboard.sh --virtual-proxi
```

Choose **English** or **Deutsch** in the top-right menu. The default is German. The application remembers the selection on this Mac through Qt settings. Changing language keeps the connection, current tab, recordings and control values intact. BLE commands, filenames and CSV field names remain stable across languages.

1. Choose **Right clear** and click **Explore**. **IR radar** shows the map available to the controller. **Test area** shows the simulated obstacles and the actual path in the model. The firmware receives sensor readings only.
2. Use **Pause**, **+ 50 ms** and **Resume** to inspect a decision. **Reset** or changing the scene resets the virtual robot and ends any active recording. **Stop** presses the simulated micro:bit B button.
3. Try **Full scan** with **Turn motor jammed**. The drive should stop and stay blocked until you clear the fault and explicitly restart.
4. Compare **Wall** and **Dark wall**. A weak return can lead to contact. Compare the IR map with the contact count and the path in **Test area**.

The virtual robot runs application firmware with simulated BLE, HID reports, motion, ADC, IMU, PWM, flash and time. Simulation does not scan for nearby devices. Hardware timing, radio reliability, foot slip, stopping distance and the optical properties of real surfaces still need physical testing.

| Run from the repository root | Use |
|---|---|
| `./start_dashboard.sh --virtual-proxi` | Interactive robot, controls, faults and simulated firmware |
| `./start_dashboard.sh --radar-demo` | Eight navigation scenarios, replay and decision timeline |
| `./start_dashboard.sh --demo` | Offline P12 step-response and modulation experiment |
| `./start_dashboard.sh --mag-demo` | Compass and motor compensation with the firmware filter |
| `./start_dashboard.sh --fft-demo` | Magnetic spectra at rest, with no load and under load |
| `./start_dashboard.sh` | Connect to a real Ozzy over BLE |
| `.venv/bin/python tools/telemetry_receiver.py` | Console telemetry |

## Using the real robot

**Check the stop controls first.** For initial pairing and bench work, secure the body on a stand with the legs free. For navigation and heading-controlled dances, use a level floor with space all around. Keep stairs, edges, people and loose cables out of the path. Proxi has no rear or drop-off sensors. Manual motion does not include automatic collision avoidance.

1. Start without holding either board button. Leave the visor clear during startup. If the board needs firmware, see [Build and update](#build-and-update).
2. Connect with `./start_dashboard.sh`. Check the compass, both IR channels and the data rate in **Live**. If the compass has no valid profile, follow the [calibration procedure](docs/hardware/kosmos-proxi.md#compass-calibration).
3. [Pair the Xbox controller or CHERRY keyboard](docs/hardware/xbox-controller-ble-hid.md). **H** means that the Xbox input channel is subscribed and the first valid report is pending. With the controls neutral, tap the green Xbox A button and release it. Check **Inputs** for both links.
4. Test **B on the micro:bit** before running the robot on the floor. The Xbox B button plays a click. It is not the board stop button.

| Control | Action |
|---|---|
| Hold board A for about 1 s | Start gamepad pairing when idle, cancel the scan or disconnect the gamepad |
| Double-tap board A | Search for a CHERRY keyboard |
| Hold board B for 3 s | Begin compass calibration with the drive locked |
| Hold only board A at power-up until I appears | Enter the motor-disabled P12 measurement mode |
| Either vertical stick | Walk forwards or backwards. The left stick has priority |
| LT / RT | Turn left / right |
| D-pad up | Begin navigation from rest or retry after a block or survey |
| Hold View and press D-pad up | Survey 360° in place and stop near the starting heading |
| D-pad left / right / down during heading hold | Turn 90° left / 90° right / 180° and check the new path |
| Move a stick vertically or use a trigger | Take over from autonomous navigation |
| Share / double-tap Menu | Cycle the three standalone dances / start the selected routine |
| Board B, LB + RB, or both stick buttons | Stop drive and navigation. Release controls to re-enable |
| Hold board A + B for 5 s while idle | Clear all gamepad bonds recognized by this firmware. Use only for an intentional reset |

### Navigation and radar

The local planner makes decisions on the robot. The **IR radar** tab displays and records them. A disconnected dashboard can leave autonomous navigation running. Loss of the gamepad stops it.

Proxi starts with a slow probe. At an obstacle it checks seven bearings from −60° through +60° and can expand the search to 18 sectors of 20°. After each turn it waits for the robot to settle and takes four fresh measurement pairs. A passage needs at least three adjacent stable clear sectors. Proxi checks the centre again before advancing.

Red means at most 25 cm, amber means caution and green means at least 40 cm. Grey means unknown. The two bright squares show the latest front readings. Positive angles point left. **Heading up** follows the robot. A previous scan may remain visible for orientation while moving. A new search starts with an empty map. A star marks a distance limit. A dark or angled obstacle can also produce a weak echo.

Stale sensors, a stalled turn, a timeout or a failed search can block the drive. Check the reason, inspect the path, then use D-pad up to retry. **Export** saves a PNG, `radar.json` and sector CSV data in `messungen/radar/`. Use **Load** to replay a recording and **Decision** to jump to a decision.

### Measurements, sound and dance

- [IR, compass, motor field and FFT](docs/hardware/kosmos-proxi.md) covers wiring, calibration, reference measurements and limits. **IR · P12 → Live signal** saves one pair at a time. Fit both curves, test them in RAM and verify independent distances before saving permanently.
- [Controller pairing and recovery](docs/hardware/xbox-controller-ble-hid.md) covers BLE profiles, keyboard shortcuts, the first input report and targeted recovery of a missing key.
- [Dance and heading control](docs/hardware/dance.md) covers all five routines and the single-turn command. **Preview on Mac** leaves the drive off. **Start on Proxi** requires confirmation and can move the robot. During real motion the robot plays the melody and the Mac stays silent.
- **Sound** sets the speaker volume for the current boot. At 0% even alerts are silent. Use **● REC** to record telemetry. The dashboard logs telemetry at about 20 Hz and marks stale readings with `heading_stale` and `ir_stale`. The analysis tab reads existing `*_telemetrie.csv` files.

The dashboard, probes and simulations share file formats. Keep personal sessions under `messungen/`. Build directories, caches, captures and device backups are ignored by Git. The six processed motor samples and two stereo tracks in `tools/assets/` are runtime resources for previews.

## Build and update

The tested setup uses nRF Connect SDK 3.4.2, Zephyr 4.4.2 and Zephyr SDK 1.0.1. Install `west` and `intelhex` in the NCS Python environment. Override `ZEPHYR_BASE`, `ZEPHYR_SDK_INSTALL_DIR` and `NCS_VENV` if your SDK is elsewhere. The script defaults to `~/ncs/v3.4.2/zephyr`, `~/ncs/toolchains/zephyr-sdk-1.0.1` and `~/ncs/.venv`.

```bash
./imu_orientation/firmware/build_ncs.sh
```

This builds the custom bootloader and both application images, then checks addresses, sizes, version markers and HEX contents. It does not write to a device. The compact profile uses LTO and Zephyr’s experimental split Bluetooth controller. See the [radio timer workaround](docs/hardware/xbox-controller-ble-hid.md#radio-and-reset-diagnostics) before changing SDK versions.

Images are under `imu_orientation/firmware/build/ncs/`. Use `proxi-initial.hex` only for a blank board. It contains the bootloader and slot A. For an update, disconnect the controller, close the dashboard, stop all motion and check the active slot. Choose the **inactive** slot’s `zephyr/zephyr.bin`. The two binaries have different link addresses.

```bash
.venv/bin/python tools/ota_upload.py --status
.venv/bin/python tools/ota_upload.py --backup
# Example only when slot A is active
.venv/bin/python tools/ota_upload.py imu_orientation/firmware/build/ncs/B/zephyr/zephyr.bin
```

The uploader checks the active slot and the image reset vector. `--resume BLOCK` uses the checkpoint confirmed by the device. After reset the last full 128-block checkpoint or completed final block determines the resume position. Without a matching checkpoint, start a new transfer. The legacy `build_flash.sh` requires a separate Zephyr workspace. Its `flash` command erases the entire chip, including bonds, profiles and settings.

| Flash addresses, end exclusive | Purpose | Size |
|---|---|---:|
| `0x00000–0x02000` | Bootloader | 8 KiB |
| `0x02000–0x3F000` | Slot A | 244 KiB |
| `0x3F000–0x7C000` | Slot B | 244 KiB |
| `0x7C000–0x7D000` | Boot control | 4 KiB |
| `0x7D000–0x7E000` | OTA checkpoint | 4 KiB |
| `0x7E000–0x80000` | Settings and bonds | 8 KiB |

**Security boundary.** Use a controlled environment. The Nordic UART Service accepts dashboard commands and updates without separate sender authentication. Xbox pairing protects the controller link only. A CRC checks integrity in transit. Signed images and authenticated write access are still needed for a shared or untrusted environment.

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

## License

Apache-2.0.
