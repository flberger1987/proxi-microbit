# Xbox and CHERRY over BLE

Proxi can hold three simultaneous links. It acts as a BLE central for one gamepad and one keyboard, and as a peripheral called **Ozzy** for the dashboard. The keyboard’s three channel keys select stored hosts. Use a spare channel for Proxi so you can switch back to your Mac.

## Pair an Xbox controller

Use a BLE-capable Xbox Wireless Controller. The intended targets are model 1914 and the Bluetooth-capable 1708 with BLE firmware. See [Microsoft’s firmware announcement](https://news.xbox.com/en-us/2021/09/08/xbox-controller-firmware-update-rolling-out-to-insiders-starting-today/) and the [Bluepad32 model notes](https://github.com/ricardoquesada/bluepad32/blob/main/docs/supported_gamepads.md). The firmware speaks BLE HID. Controllers limited to Bluetooth Classic or proprietary Xbox Wireless need a different connection.

1. Secure Proxi on a stand with its legs free. Turn off other gamepads. Leave sticks, triggers and the D-pad neutral.
2. With the robot idle, hold **A on the micro:bit** for about one second and release. A rotating dot indicates the 30-second search. Turn on the Xbox controller and hold its small Pair button until the logo flashes rapidly.
3. In **Inputs**, check each stage separately. Radio connection, encryption and HID subscription can succeed before the first usable report arrives. **H** means the firmware is waiting for input. Tap and release the **green A button on the controller**. Eyes indicate a valid report. Drive still requires neutral controls.
4. To change controllers, hold board A for one second to disconnect, turn off the previous controller and pair the new one. The firmware stores up to four BLE bonds shared between devices.

### Reconnect and recover a missing key

For an existing profile, simply switch the controller on. The firmware checks the saved identity and bond. After eight seconds without a scan match it can try the saved Xbox identity directly. Upgrading from a firmware version that did not save controller profiles may require one manual connection. The firmware saves the profile after a valid HID report.

If the Xbox keeps blinking, inspect **Inputs**. On a stand, with the dashboard closed, run `.venv/bin/python tests/xbox_check.py` for a BLE status check. Use `--seconds 30` for a longer observation. The optional `--usb` trace uses 115200 baud. Closing a serial monitor has restarted the micro:bit on the test Mac. A BLE disconnect on its own does not prove a reboot.

| Observation | Interpretation and action |
|---|---|
| No candidate | Check the model, battery and pairing mode. Ensure the controller has not joined another host. |
| `Connection status=2` | The connection attempt timed out. Check reachability before changing any bonds. |
| `Security level=1 error=2` | [Zephyr reports a missing PIN or key](https://docs.zephyrproject.org/latest/doxygen/html/group__bt__conn.html). Follow the targeted recovery below. |
| `HID: Subscribed` or H | Tap and release the green A button with the other inputs neutral. |
| `First valid input` | Check that the input counter changes. Release all controls before testing motion. |

**Targeted recovery** applies when a manual attempt with a saved Xbox bond reports `Xbox key missing`. Keep the controller in pairing mode. When the heart returns, hold board A for 1–2 seconds again within 90 seconds. This confirms renewal of the stale entry for that controller. The follow-up scan is restricted to that peer. Automatic reconnection never erases keys. Holding A and B together for five seconds while idle is broader and clears all recognized gamepad bonds.

An early test with build 25 observed a delay of about 119 seconds between subscription and the first valid 16-byte report. Treat this as one historical observation. Newer builds exchange identity information, request a 7.5 ms interval and distinguish subscription from actual input. See [xpadneo’s notes on Xbox BLE](https://atar-axis.github.io/xpadneo/).

## Pair a CHERRY KW 7100 MINI BT

1. Keep the body on a stand and the Xbox controls neutral. Double-tap **A on the micro:bit**. The two releases must fall within 500 ms. Proxi stops the motors and shows **K**. Holding A instead initiates gamepad pairing.
2. On the [CHERRY keyboard](https://www.cherry.de/de-de/produkt/kw-7100-mini-bt/downloads), hold Fn and a free F1, F2 or F3 channel key for about five seconds.
3. Type all six digits shown on the LED matrix directly on the CHERRY, including leading zeros. Press Enter. Each digit stays visible for 1.6 s, with a 300 ms blank between digits. A 2.5 s pause separates repeats. Restart pairing after a timeout. Board B cancels the search.
4. Tap and release Esc. Check **Inputs** for valid reports and the keyboard enable state. If Xbox shows H, also tap and release green A. For future sessions, select the saved Proxi channel and tap Esc.

### Keyboard controls

| Key | Command |
|---|---|
| ↑, Q or W | Walk forward |
| ↓ or S | Walk backward |
| ← or A | Turn left |
| → or D | Turn right |
| Hold Option or Alt before a direction | Use 68% PWM instead of 88% |
| Space or Esc | Stop both motors and navigation. Drive stays locked while held |
| F5 or Command + R | Toggle CSV recording on the connected dashboard |
| F6 or Command + Tab | Switch between Live and IR radar |

A key press selects one direction. Release, conflicting inputs, loss of the keyboard link or the 450 ms limit plus up to one 50 ms control cycle ends the pulse. Release and press again to move farther. The controller takes priority over keyboard motion. A change of input source stops the current movement first. Loss of the Xbox link stops active travel. The keyboard can request short steps again after neutral input.

**Switch the keyboard back to the Mac channel before typing.** On the Proxi channel these keys are live manual drive commands. There is no automatic obstacle check for manual movement. Use the function-key layer for F5 and F6 if the keyboard sends media commands.

## HID implementation

Discovery checks Xbox names in advertisements and scan responses. A scan response must match a previously observed connectable address. A name alone cannot authenticate a peer. Xbox discovery proceeds after encryption at Zephyr security level 2 or higher. First pairing has no numeric comparison on the controller. Pair in a controlled environment.

The HID service is `0x1812`. For Xbox the firmware checks notifying `0x2A4D` characteristics, requires input report reference `01 01` on `0x2908` and writes the associated CCC descriptor `0x2902`. The [subscription callback](https://docs.zephyrproject.org/latest/doxygen/html/structbt__gatt__subscribe__params.html) confirms subscription. Xbox reports are 16 bytes or 17 with a leading report ID of 1. A 16-byte payload beginning with 1 retains that byte.

| Bytes excluding ID | Interpretation |
|---|---|
| 0–7 | LX, LY, RX, RY as little-endian 16-bit integers. Centre is 32768. Up decreases Y |
| 8–11 | LT and RT, each 10 bits in a 16-bit field |
| 12 | D-pad neutral 0, up 1, right 3, down 5, left 7 |
| 13 | A, B, X, Y, LB, RB on bits 0, 1, 3, 4, 6, 7 |
| 14 | View, Menu, Xbox, L3, R3 on bits 2–6 |
| 15 | Share on bit 0 where supported |

The neutral model 1914 vector from [ESP32-XboxBLE](https://github.com/rear16/ESP32-XboxBLE) is covered by `tests/test_core.c`. The CHERRY link has separate authentication, GATT handles and report parsing. The firmware reads the Report Map and Report Reference to find a six-key input report and can fall back to boot keyboard protocol. Unsupported reports do not become commands. The dashboard receives state and counters, not typed text or the pairing PIN.

## Radio and reset diagnostics

**Inputs** shows boot and fault counts for the current RAM session. A power loss or firmware change can reset those counters. Use the matching ELF to interpret saved exception addresses. For a connection test, check both inputs with the dashboard connected, restart the board, then verify neutral input and the emergency stop again.

The NCS build contains a scoped workaround for [Zephyr issue 106450](https://github.com/zephyrproject-rtos/zephyr/issues/106450) based on [timer fix 108980](https://github.com/zephyrproject-rtos/zephyr/pull/108980). CMake patches a build-directory copy of the known radio source for the affected configuration. The installed SDK remains unchanged. On SDK upgrades check CMake diagnostics and `compile_commands.json`.

See [Dance and heading control](dance.md) for the Share and Menu buttons and [the README](../../README.md) for drive and navigation.
