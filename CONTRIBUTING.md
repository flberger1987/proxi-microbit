# Contributing to ProxiMicro

You can work on navigation, the dashboard and many sensor algorithms without a robot. Start with the simulator. The [first installation guide](docs/first-install.md) is only needed for a physical board.

## Desktop setup

Clone the project into a short, writable path. On Windows, use an x64 system. On macOS, the release target is Apple Silicon. You need Git, internet access and a shell. The setup scripts use an existing `uv` or download a checksum-pinned copy into `.tooling`. They install Python 3.12 if needed, create `.venv`, install the pinned desktop packages and test tools, and compile the simulator and four native helpers. The scripts do not flash a board.

```bash
git clone https://github.com/flberger1987/proxi-microbit.git
cd proxi-microbit
```

### macOS

```bash
./setup.sh
./start_dashboard.sh --welcome
```

For development, install Apple's Command Line Tools with `xcode-select --install` if needed. The desktop setup can use Zig for the helpers when no compiler is present. The full native test suite and coverage tools use Clang and Xcode.

### Windows

In PowerShell, run these commands from the project directory.

```powershell
.\setup.ps1
.\start_dashboard.bat
```

If local policy prevents running scripts, use an approved development environment or the prebuilt Windows package. The setup uses Zig from the Python environment to build the x64 helpers. Re-run setup after changing C sources. Native Windows runs the desktop and simulator. Use a separate Linux checkout in WSL for the firmware toolchain.

## A first change without hardware

1. Choose **Try the virtual Proxi**, then **Right clear → Explore**. Open **Overview** and observe a heading change. Compare **Radar** with **Test area**.
2. Change a caption in `tools/telemetry_gui/widgets/inputs.py`. A German source string needs an English entry in `tools/telemetry_gui/locales/en.json`. An English source string needs a German entry in `de.json`. Use `Message` for runtime substitutions. Leave protocol and CSV field names unchanged.
3. Restart the app, switch languages and check the same page. Run the tests below. For a firmware change start in `imu_orientation/firmware/src/nav_core.c` and add a deterministic case to `tests/test_navigation.c` or `tests/test_virtual.py`.
4. Send a focused pull request with the observed behavior, what changed and how you tested it. Mark simulation and hardware results separately. For a hardware report include board revision, firmware build, active slot, controller model and test conditions. Omit IDs, private keys, passkeys and raw flash backups.

## Privacy and secret scanning

Before the first commit in this checkout, check both `git var GIT_AUTHOR_IDENT` and `git var GIT_COMMITTER_IDENT`. To keep your personal email out of new commits, copy your [GitHub-provided noreply address](https://docs.github.com/en/account-and-profile/how-tos/email-preferences/setting-your-commit-email-address) into `git config --local user.email "YOUR_NOREPLY_ADDRESS"`. Your Git display name remains visible.

Review `git diff --cached`. Keep real device IDs, Bluetooth traces, passkeys, backups and personal measurements out of shared test fixtures. Use synthetic values in examples. Ignore rules apply only to untracked files.

The [secret scan workflow](.github/workflows/secret-scan.yml) runs [Gitleaks](https://github.com/gitleaks/gitleaks) on pushes, pull requests and manual runs. It checks all fetched history, including merge changes. Findings fail the check. Logs report the rule, commit, file and line with secret values redacted. This scan runs after a push and does not detect every type of personal information.

With Gitleaks installed, check your staged changes locally before committing.

```bash
gitleaks git --staged --redact=100 .
```

If a real credential has been published, revoke or rotate it immediately. Report the location privately without including the value.

## Where the code lives

| Path | Responsibility |
|---|---|
| `imu_orientation/firmware/src/main.c` | Startup, input arbitration, motion interlocks and local controls |
| `imu_orientation/firmware/src/ble_central.c` and `ble_keyboard.c` | Xbox and keyboard discovery, security, reports and reconnect |
| `imu_orientation/firmware/src/ble_output.c` and `smp_bt.c` | Dashboard NUS commands, notifications and advertising |
| `imu_orientation/firmware/src/ir_sensors.c` and `mag_service.c` | Sampling, calibration and live sensor data |
| `imu_orientation/firmware/src/nav_core.c` and `yaw_controller.c` | Local planning and heading regulation |
| `imu_orientation/firmware/bootloader/` and `src/ota_update.c` | Two firmware slots, validation and recovery |
| `tools/telemetry_receiver.py` and `tools/desktop.py` | Source and packaged entry points |
| `tools/telemetry_gui/` | Qt pages, localizations and one shared BLE connection |
| `tools/usb_install.py` and `tools/ota_upload.py` | Guarded first install and in-service updates |
| `tests/virtual/` and `tools/virtual_proxi.py` | C firmware with simulated radio, flash, clock, sensors, motors and environment |
| `tools/native.py` and `packaging/` | Desktop helper builds and the PyInstaller recipe |
| `binaries/` | Release artifacts only. Normal development builds leave this directory alone. |

## Verify a change

Run from the root of your checkout. The following macOS checks use no physical Bluetooth device.

```bash
./tests/run.sh
.venv/bin/python -m unittest discover -s tests -p 'test_*.py'
.venv/bin/python scripts/check_release.py
.venv/bin/python tools/desktop.py --self-test
```

On Windows use `.venv\Scripts\python.exe` for the desktop tests.

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -p test_first_run.py
.\.venv\Scripts\python.exe -m unittest discover -s tests -p test_bluetooth.py
.\.venv\Scripts\python.exe -m unittest discover -s tests -p test_dashboard_layout.py
.\.venv\Scripts\python.exe tools\desktop.py --self-test
```

The [desktop workflow](.github/workflows/desktop.yml) builds on macOS and Windows. Each packaged app must run `--self-test`, load its resources and virtual firmware, and open every dashboard page before the ZIP is uploaded. The test deliberately avoids BLE, USB writes and physical motion. See [the build guide](docs/build.md#tests) for coverage and optional hardware checks.

## Build the firmware

Use macOS or a Linux development environment with Git, Bash, curl, archive tools and a C compiler. On a Mac install Command Line Tools and `dtc`. The SDK download can take several gigabytes. The optional firmware step keeps Nordic SDK v3.4.2, its own Python environment and Zephyr SDK 1.0.1 inside `.tooling/ncs`. It uses Nordic's west manifest and the ARM toolchain. Skip the SDK setup step if you already have the tested [external workspace layout](docs/build.md).

```bash
./setup.sh
./setup.sh --firmware
./imu_orientation/firmware/build_ncs.sh
.venv/bin/python tests/check_link_layout.py
.venv/bin/python tests/check_images.py
```

The script builds the bootloader, slot A and slot B. Nothing is written to hardware. Review growth in both 244 KiB application slots. The stable layout check fails when a section grows beyond its reserved position. Investigate before changing the anchors. On macOS, `.venv/bin/python tests/check_coverage.py --check` measures application code and runs host tests.

For a new release, increment the firmware build number consistently in `build_ncs.sh`, `tests/virtual/build.sh`, `tools/native.py` and the build-specific checks. Rebuild, run `.venv/bin/python scripts/export_firmware.py`, then verify the files with `scripts/check_release.py`. The simulated same-build round-trip checks both link addresses. Use a strictly newer version for a physical OTA.

## Package the app

After desktop setup, run the following on the target operating system. Substitute `.venv\Scripts\python.exe` on Windows.

```bash
.venv/bin/python scripts/notices.py
.venv/bin/python -m PyInstaller --clean --noconfirm packaging/proxi.spec
```

Outputs are `dist/Proxi.app` on macOS and `dist/Proxi/Proxi.exe` with its supporting files on Windows. The versioned HEX, manifest, native libraries, simulation executable, music, motor samples and translations are included. Keep the whole Windows directory together. Packaged recordings are stored under `~/Proxi`. Source sessions use the working directory for CSVs and `messungen/` for measurements.

## Photos, videos and screenshots

Use `.venv/bin/python scripts/render_docs.py` to regenerate the English screenshots from the virtual robot with isolated preferences. Never substitute simulated readings for hardware evidence. The USB illustration uses a fictitious board ID.

For real photos, place a compressed overview in `docs/images/` with a short descriptive filename and add alt text to the README. A side-by-side video of the robot and its radar makes navigation easier to understand. Attach large videos to a GitHub release or link to a hosted clip. Include the environment, firmware build and whether the robot was on the floor or on a stand. Remove private details and publish only material you can share.

## Licensing

The project uses GPL-3.0-only for otherwise unmarked project code. Preserve SPDX notices and third-party terms when contributing. See [LICENSE](LICENSE) and [component licenses](LICENSES/README.md).
