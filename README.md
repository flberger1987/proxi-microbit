# ProxiMicro

**A walking robot, its firmware and a desktop simulator.** ProxiMicro gives the KOSMOS Proxi 620585 hexapod a BBC micro:bit V2 brain. Drive it with an Xbox controller or a Bluetooth keyboard, teach it about its sensors and watch it choose a way around obstacles.

[Download build 57](https://github.com/flberger1987/proxi-microbit/releases/tag/v1.0.0-ble.57) · [Install on a robot](docs/first-install.md) · [Dashboard guide](docs/dashboard.md) · [Start developing](CONTRIBUTING.md)

![Proxi dashboard showing simulated heading, front distances, motor output and the last ten seconds of motion](docs/images/overview.png)

*The screenshots use the virtual robot with English controls. You can switch between English and German at any time.*

## Start here

| I want to… | First step |
|---|---|
| Try it without hardware | Download the desktop app below and choose **Try the virtual Proxi**. No compiler, Bluetooth device or robot needed. |
| Put it on a new robot | Use a micro:bit V2 with the supported sensors, a USB data cable and the [first installation guide](docs/first-install.md). The app includes the initial firmware. |
| Update an existing Proxi | Check the active slot and current build. Use a newer [Bluetooth update](docs/hardware/bluetooth-ota.md#update-the-inactive-slot) for the other slot. |
| Change the code | Follow the [developer setup](CONTRIBUTING.md). The simulator runs the robot's C logic locally. |

### Downloads · Build 57 preview

| Platform | Download | Launch |
|---|---|---|
| macOS · Apple Silicon | [Proxi-macOS-arm64.zip](https://github.com/flberger1987/proxi-microbit/releases/download/v1.0.0-ble.57/Proxi-macOS-arm64.zip) | Unzip and open `Proxi.app`. |
| Windows · x64 | [Proxi-Windows-x64.zip](https://github.com/flberger1987/proxi-microbit/releases/download/v1.0.0-ble.57/Proxi-Windows-x64.zip) | Extract the whole ZIP. Keep `_internal` next to `Proxi.exe`. |
| micro:bit V2 · first install | [proxi-initial.hex](https://github.com/flberger1987/proxi-microbit/releases/download/v1.0.0-ble.57/proxi-initial.hex) | Use **USB setup** or copy this HEX to the `MICROBIT` drive. |

These preview builds have no publisher signature or Apple notarization. Check the [release checksums](https://github.com/flberger1987/proxi-microbit/releases/download/v1.0.0-ble.57/SHA256SUMS.txt) before opening them. You can also [run from source](CONTRIBUTING.md#desktop-setup). The USB tool and new controller pairing controls were tested with simulated devices. Physical verification of build 57 is pending.

## Watch a decision happen

1. In the simulator, pick **Right clear** and click **Explore**. The robot turns in steps and measures the space in front of it with two infrared receivers.
2. Open **Radar**. Each sector shows a direction sampled during the scan. Turn off **Heading up** to keep the original frame of reference.
3. Switch to **Test area**. This view reveals the actual simulated obstacles. Only the sensor readings reach the navigation code.
4. Choose **Dark wall**. Compare the obstacle in the test area with the weaker reflection in the radar. Pause and use **Test options → + 50 ms** to inspect one step at a time.

| What the robot measures | What the simulator knows |
|:---:|:---:|
| [![Sensor-based polar radar](docs/images/radar.png)](docs/images/radar.png) | [![Ground truth in the simulated test area](docs/images/arena.png)](docs/images/arena.png) |

## What runs where

The micro:bit runs a C application on Zephyr. It reads the two infrared channels and the accelerometer and magnetometer, drives separate walking and turning motors, and controls the speaker and LED matrix. The robot makes navigation decisions locally. It can keep a gamepad, a CHERRY keyboard and a dashboard connected at once.

The Python and Qt dashboard displays live telemetry, saves CSV recordings, calibrates the sensors and compares magnetic interference with the motors stopped, free-running or under load. You can also preview the robot's sounds and try five choreographies.

| Calibrate the infrared receivers | Preview a dance |
|:---:|:---:|
| [![Infrared readings and curve fitting controls](docs/images/infrared.png)](docs/images/infrared.png) | [![Dance controls and LED preview](docs/images/dance.png)](docs/images/dance.png) |

**Before physical movement**, secure the robot on a stand with its feet free. Test the stop button **B on the micro:bit**. For walking use a clear, level floor away from drops. Both IR receivers face forward. Dark objects, rear obstacles and edges can go undetected. The unencrypted dashboard service has no sender authentication. Operate in a controlled environment.

## Explore the project

- [First installation and recovery](docs/first-install.md) covers USB, Bluetooth discovery and first checks.
- [Controller pairing and key map](docs/hardware/xbox-controller-ble-hid.md) covers Xbox, CHERRY, neutral input and recovery.
- [Hardware and calibration](docs/hardware/kosmos-proxi.md) explains wiring, sensor limits and calibration procedures.
- [Dance and heading control](docs/hardware/dance.md) describes the routines, clearance checks and local sound.
- [Builds and tests](docs/build.md) and [Bluetooth updates](docs/hardware/bluetooth-ota.md) cover reproducible tests, the flash layout, timing and recovery.
- [Contributing](CONTRIBUTING.md) maps the source tree and explains how to propose a change or contribute a photo or video.

## License

Project code without a separate notice is [GPL-3.0-only](LICENSE). Existing SPDX notices, including Apache-2.0 on the firmware and simulator components, remain in effect. See [license scope and dependency notices](LICENSES/README.md) for the hardware-specific binaries and desktop dependencies. This is an independent community project.
