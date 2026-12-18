# Bluetooth firmware updates

[First USB installation](../first-install.md) · [Building the firmware](../build.md) · [Historical measurements](../archive/bluetooth-ota-47-56.md)

Use this procedure for a Proxi that already runs the dual-slot firmware. For a new micro:bit V2 use the [initial HEX](../../binaries/proxi-initial.hex). The desktop USB installer replaces the current program. Routine updates use the [Bluetooth uploader](../../tools/ota_upload.py) from a source checkout.

## Before you start

- Park the robot, release the controls, finish calibration, provide stable power and close the dashboard. Use a controlled environment. The update service accepts unsigned firmware without authenticating the sender.
- The **running build** controls the transfer. Build 47 and newer park the drive for a backup or upload. On build 46 and older disconnect both input devices first.
- Run the commands from the repository root after [desktop setup](../../CONTRIBUTING.md#desktop-setup). On Windows substitute `.venv\Scripts\python.exe` for `.venv/bin/python`.

## Select the robot

```bash
.venv/bin/python tools/ota_upload.py --status
```

Without a selector the uploader scans for ten seconds and requires exactly one matching Ozzy. On build 56 or newer, add `--proxi-id` with the eight hexadecimal digits displayed in **Settings → Bluetooth** to **each** command to select the same robot quickly. The CLI has its own selection and does not inherit the dashboard setting. `--address` selects an OS identifier and cannot be combined with `--proxi-id`.

The ID is public. Proxi derives it from a CRC32 of the two nRF52833 DEVICEID words and broadcasts it as service data. The uploader checks the advertised ID against the `LINK?` response before issuing OTA commands. The ID can be copied or collide. It provides no access control.

## Update the inactive slot

Check `VER` for the active slot and the versions in A and B. Use an image with a **higher build number than both slots**. The build 57 download is suitable for upgrading a lower build. If the robot already runs build 57, skip this upload.

| Running slot | Binary for an upgrade to build 57 | Locally compiled equivalent |
|---|---|---|
| A | [slot-B.bin](../../binaries/slot-B.bin) | `imu_orientation/firmware/build/ncs/B/zephyr/zephyr.bin` |
| B | [slot-A.bin](../../binaries/slot-A.bin) | `imu_orientation/firmware/build/ncs/A/zephyr/zephyr.bin` |

For example, if A is running, both slots are older than build 57 and the updater reports state 0, run the following command.

```bash
.venv/bin/python tools/ota_upload.py binaries/slot-B.bin
```

A fresh upload automatically saves the running application in the current directory. **`--backup` alone creates a backup and exits.** Keep that operation separate from uploads. The backup excludes the bootloader, inactive slot, pairings and calibration data. The upload replaces the previous contents of the inactive slot.

Keep power connected through validation and restart. Run `--status` again and verify the running version, the expected slot and idle state 0. An upload acknowledgement alone cannot confirm which build booted.

## Staging and recovery

- `--stage-only` requires `STAGE:1`. It writes and validates the inactive image but leaves it ineligible for boot. To activate it, use the same file with `--resume` and the positive block number printed by the uploader, omitting `--stage-only`.
- After an interruption check `--status` first. State 4 means suspended or staged. Use the original binary, the same target and a positive `--resume BLOCK` argument. The device supplies its last durable checkpoint. Resume uses 256-byte writes. Retain `--stage-only` to keep a staged transfer from activating.
- `--abort` discards a pending checkpoint. It cannot restore overwritten pages. Keep the known-good binary and start a fresh upload if necessary. After an interrupted transfer release the controls before issuing any new motion command.

## What gets verified

The uploader checks the target address and BLE write capacity. Each 224-byte payload has a CRC16. The receiver checks the vectors and computes the CRC32 over the exact image length read back from flash, including pages that matched and were skipped. A mismatch prevents activation. These checks detect corruption. No cryptographic signature is verified.

For a separate post-reboot byte comparison, use `--backup` and compare the resulting file to the selected slot binary. The [release verification test](../../scripts/check_release.py) exercises the first-install record and both readbacks using simulated flash.

## Transfer settings

| Option | Effect |
|---|---|
| `--window` | Up to eight outstanding blocks when `WIN:8` is advertised. The uploader limits build 47 to two and older receivers to one. |
| `--flash-batch` | Default 256 bytes. Experimental 384- and 512-byte writes require `WB:512` and a fresh transfer. |
| `--benchmark 128` | Tests the BLE link without an OTA write or slot switch on build 47 and later. |

[Timing and page comparisons](../archive/bluetooth-ota-47-56.md) include build-specific measurements. The first events shown by `--status` on build 55 and newer are timed from application entry and exclude bootloader execution.

## Device selection and reconnect

Open **Bluetooth** under **Settings** in the live dashboard. The manager shares the telemetry client. Simulation and demo sessions keep radio controls disabled.

1. With no saved selection, automatic discovery follows the first Ozzy it sees. After a successful handshake with build 56 or newer the app remembers that board's eight-digit ID in the local Qt settings. Older firmware supports name discovery and its existing P12 handshake.
2. To pick a different board, click **Stop** during discovery or **Disconnect** on an active connection. Click **Scan**, choose by ID and signal strength, then click **Connect selected**. The manual list scans for four seconds. Closing the window keeps the session open.
3. **Reconnect** targets the saved ID. Clearing the automatic connection checkbox turns off startup and retry. A manual disconnect stays disconnected until a new connection request or the next launch. **Forget Proxi** removes only the local selection. Controller bonds and sensor profiles stay on the robot.
4. The panel separates discovery, GATT connection and subscription / ID confirmation. They describe the last successful attempt. Link parameters refresh every three seconds while the window is open in normal mode. Discovery signal strength is a snapshot.

### Radio roles and public ID

The computer is the central on the dashboard link. Proxi advertises as a peripheral and is simultaneously a central for the gamepad and keyboard. No computer address is stored on the robot. A saved choice is local application state. It creates no Bluetooth bond or access control.

The 31-byte legacy advertising payload includes flags (3 bytes), service data (22 bytes including the NUS UUID and four little-endian ID bytes) and the complete Ozzy name (6 bytes). The old advertisement listed the SMP service while the application uses NUS. External scanners filtering only for the old SMP UUID must switch to the new service data. The dashboard filters locally using the fresh advertised name and service data. It does not depend on a cached peripheral object.

The NCS 3.4.2 build retains `CONFIG_BT_PRIVACY=y` for the Xbox identity key exchange. See the [key distribution logic](https://github.com/nrfconnect/sdk-zephyr/blob/9133dab6b066f9d43a04aa6f645473f499d97522/subsys/bluetooth/host/smp.c#L62-L66). Forcing a static random address for legacy advertising while this feature is active can block parallel HID scans in this [Zephyr configuration](https://github.com/nrfconnect/sdk-zephyr/blob/9133dab6b066f9d43a04aa6f645473f499d97522/subsys/bluetooth/host/id.c#L720-L800).

On a tagged connection the dashboard checks `LINK?` before forwarding notifications or enabling commands. The response has the form `LINK:1,ID,interval_us,latency,timeout_10ms,ATT_MTU,mode`. N indicates active telemetry, S indicates disabled telemetry and P identifies the P12 probe. The client sends TELEON only when needed. Both endpoints must agree on the ID. A saved ID never falls back to another device with the same name. To connect to untagged older firmware, clear the local selection or use manual selection.

## Findings that remain open

| Priority | Finding and consequence | Recommended next change |
|---|---|---|
| High | The NUS update path does not authenticate the sender or verify a manufacturer signature. The Xbox bond protects a different connection. A CRC can detect transmission errors but cannot establish who supplied an image. | Use the updater only in a controlled environment. Require an authorized maintenance session and signed images checked by a trusted bootloader before broader use. |
| High | The boot record occupies one erase page at 0x7C000. A power cut between erase and write can lose both slot descriptions. The bootloader source can fall back to vector checks when neither image has a usable CRC. | Use redundant, generation-numbered boot records with an atomic commit and a validated recovery image. This requires a coordinated bootloader and flash-layout migration. |
| Medium | When both slots pass CRC validation, the bootloader source prefers the higher build number and prefers A on a tie. A completed transfer can boot a different slot. A higher-numbered image can be selected again after fallback. | Assign increasing build numbers. Verify the running build after each restart. Persist failed trial boots and explicitly select the last confirmed image. |
| Medium | The checkpoint journal occupies one page. Losing all its records or the first record can require a clean transfer. A radio failure still requires explicit recovery. | Keep the matching binary until verification. Check device status before resuming. |
| Medium | A public Proxi ID can be duplicated. It protects against accidental mix-ups but cannot prove who owns a device. | Confirm the target on a trusted bench and authenticate future maintenance sessions. |

For dashboard pairing see [Xbox and CHERRY](xbox-controller-ble-hid.md#pair-from-the-dashboard).
