# First installation on a micro:bit V2

[Project home](../README.md) · [Desktop app](https://github.com/flberger1987/proxi-microbit/releases/tag/v1.0.0-ble.57) · [Controls](hardware/xbox-controller-ble-hid.md)

## Check the hardware first

Use a KOSMOS Proxi 620585 and a BBC micro:bit **V2** with an LSM303AGR. Check [wiring and sensor support](hardware/kosmos-proxi.md). A V1 board is incompatible. The USB installer checks the micro:bit generation. It cannot identify the robot wiring or sensor variant.

**The first-install image overwrites the program on the board.** Keep a copy of the previous project. Assume pairings and profiles may be lost. For an existing Proxi, use the [inactive-slot update procedure](hardware/bluetooth-ota.md#update-the-inactive-slot).

1. Switch off the robot and disconnect motor power. Use a USB cable that carries data. Connect only one micro:bit. Leave both buttons released.
2. Start the extracted app and choose **Set up a micro:bit via USB**. The same tool appears in **Settings → USB setup** in hardware mode. If Bluetooth is active, stop the scan or disconnect in **Bluetooth** first. Hardware functions are disabled in simulation.
3. Wait for the `MICROBIT` drive. Click **Scan again**. Check the volume and device ID suffix against `DETAILS.TXT`. Confirm that the motor supply is off and click **Install now** once.
4. Leave the USB cable connected until the activity LED stops flashing. The volume may disappear and return. A successful file copy does not prove that the robot has booted.

![USB installer with a simulated example board and the confirmation still unchecked](images/usb.png)

The app accepts a DAPLink interface volume with a supported [V2 board prefix](https://github.com/pyocd/pyOCD/blob/main/pyocd/board/board_ids.py) from 9903 through 9906. It verifies the bundled HEX, linked slot, start vectors and boot record. It rechecks the board before creating `PROXI.HEX`. A failed transfer does not trigger an automatic retry.

### Manual alternative

Use the [initial HEX download](https://github.com/flberger1987/proxi-microbit/releases/download/v1.0.0-ble.57/proxi-initial.hex) or `binaries/proxi-initial.hex` from a checkout. Copy it to `MICROBIT` as in the [micro:bit USB transfer guide](https://www.microbit.org/get-started/user-guide/transfer-code-to-the-microbit/). The two `.bin` files are linked for different OTA slots. Neither is a standalone USB image.

## Verify the first boot

Keep motor power disconnected. Look for the check mark and build label on the LED matrix. Close USB setup, open **Bluetooth** and click **Connect**. Grant Bluetooth permission if the OS asks. The robot advertises as **Ozzy**. Check that the **Overview** receives fresh data. For an independent version check close the dashboard and run `.venv/bin/python tools/ota_upload.py --status` from a checkout. On Windows the interpreter is `.venv\Scripts\python.exe`. Expect `VER:1.0.0-ble.57,SLOT:A` after this first installation.

With the body secured, use [Input devices](hardware/xbox-controller-ble-hid.md#pair-from-the-dashboard) to pair a controller. Calibrate the [compass and infrared sensors](hardware/kosmos-proxi.md) before relying on navigation. Restore motor power only in an appropriate test setup.

## If something goes wrong

| Symptom | Check |
|---|---|
| No drive or no board recognized | Use a data cable, connect directly and check for `DETAILS.TXT`. A `MAINTENANCE` volume is the interface bootloader. Disconnect and reconnect without holding reset. |
| Drive reports a failure | Read [FAIL.TXT](https://support.microbit.org/support/solutions/articles/19000129890-fail-txt) or `ASSERT.TXT`. Save the error and reconnect before trying again. |
| File copied but reboot unconfirmed | Check the LED matrix, then read the running version. Avoid repeating a successful installation. |
| No discovery | Close other telemetry clients. Check Bluetooth permissions. **Forget Proxi** clears just the dashboard selection. |
| Pairing controls disabled | Use real hardware in normal mode, build 57 or later and fresh telemetry. Release the controls and stop measurements. A connected device does not need pairing. |
