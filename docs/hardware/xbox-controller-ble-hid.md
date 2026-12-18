# Xbox and CHERRY over BLE

Proxi can hold three simultaneous links. It acts as a BLE central for one gamepad and one keyboard, and as a peripheral called **Ozzy** for the dashboard. The keyboard’s three channel keys select stored hosts. Use a spare channel for Proxi so you can switch back to your Mac.

## Pair from the dashboard

Build 57 adds **Settings → Input devices** pairing for both devices. Connect to the real robot over Bluetooth. Put the body on a stable stand with the feet free and release all controls. Stop navigation, measurements and dances. Choose one device at a time.

1. Click **Pair Xbox**, then hold the controller’s small pair button until the Xbox light flashes rapidly. At **H**, press and release Xbox A once. Check for **Input active** and the first report.
2. Click **Pair keyboard**. At **K**, hold Fn and a free CHERRY channel (F1, F2 or F3) for five seconds. Type all six digits shown on the micro:bit, including leading zeroes, on the CHERRY. Press Enter. Tap and release Esc once to provide a neutral report. Leave the Xbox controls neutral throughout.
3. Check both panels. A successful request starts discovery. Connection, encryption, subscription and the first input are separate stages. A saved device should reconnect when switched on.

If a button is disabled, check the firmware build, the live link and the current device state. Both buttons stay disabled in the simulator, in P12 mode, when the target is already connected or while motion data is unavailable. The firmware checks its own interlocks before opening a search. A dashboard request never approves key removal. Missing Xbox keys still require the physical recovery gesture below.

![Pairing controls in the offline dashboard. The buttons are disabled in simulation.](../images/controllers.png)

## Pair an Xbox controller

Use a BLE-capable Xbox Wireless Controller. The intended targets are model 1914 and the Bluetooth-capable 1708 with BLE firmware. See [Microsoft’s firmware announcement](https://news.xbox.com/en-us/2021/09/08/xbox-controller-firmware-update-rolling-out-to-insiders-starting-today/) and the [Bluepad32 model notes](https://github.com/ricardoquesada/bluepad32/blob/main/docs/supported_gamepads.md). The firmware speaks BLE HID. Controllers limited to Bluetooth Classic or proprietary Xbox Wireless need a different connection.

1. Secure Proxi on a stand with its legs free. Turn off other gamepads. Leave sticks, triggers and the D-pad neutral.
2. With the robot idle, hold **A on the micro:bit** for about one second and release. A rotating dot indicates the 30-second search. Turn on the Xbox controller and hold its small Pair button until the logo flashes rapidly.
3. In **Input devices**, check each stage separately. Radio connection, encryption and HID subscription can succeed before the first usable report arrives. **H** means the firmware is waiting for input. Tap and release the **green A button on the controller**. Eyes indicate a valid report. Drive still requires neutral controls.
4. To change controllers, hold board A for one second to disconnect, turn off the previous controller and pair the new one. The firmware stores up to four BLE bonds shared between devices.

### Reconnect and recover a missing key

For an existing profile, simply switch the controller on. The firmware checks the saved identity and bond. After eight seconds without a scan match it can try the saved Xbox identity directly. Upgrading from a firmware version that did not save controller profiles may require one manual connection. The firmware saves the profile after a valid HID report.

If the Xbox keeps blinking, inspect **Input devices**. On a stand, with the dashboard closed, run `.venv/bin/python tests/xbox_check.py` for a BLE status check. Use `--seconds 30` for a longer observation. The optional `--usb` trace uses 115200 baud. Closing a serial monitor has restarted the micro:bit on the test Mac. A BLE disconnect on its own does not prove a reboot.

| Observation | Interpretation and action |
|---|---|
| No candidate | Check the model, battery and pairing mode. Ensure the controller has not joined another host. |
| `Connection status=2` | The connection attempt timed out. Check reachability before changing any bonds. |
| `Security level=1 error=2` | [Zephyr reports a missing PIN or key](https://docs.zephyrproject.org/latest/doxygen/html/group__bt__conn.html). Follow the targeted recovery below. |
| `HID: Subscribed` or H | Tap and release the green A button with the other inputs neutral. |
| `First valid input` | Check that the input counter changes. Release all controls before testing motion. |

**Targeted recovery** applies when a manual attempt with a saved Xbox bond reports `Xbox key missing`. Keep the controller in pairing mode. When the heart returns, hold board A for 1–2 seconds again within 90 seconds. This confirms renewal of the stale entry for that controller. The follow-up scan is restricted to that peer. Automatic reconnection never erases keys. Holding A and B together for five seconds while idle is broader and clears all recognized gamepad bonds.

An early test with build 25 observed a delay of about 119 seconds between subscription and the first valid 16-byte report. Treat this as one historical observation. Newer builds exchange identity information, request a 7.5 ms interval and distinguish subscription from actual input. See [xpadneo’s notes on Xbox BLE](https://atar-axis.github.io/xpadneo/).

## Analogue steering

From build 50, either stick controls both axes. Tilt up or down for forward or reverse. Tilt left or right to turn in place. Move diagonally to walk and turn together. Each axis has a 10% dead zone. The left stick takes priority only on axes you move, so you can also walk with one stick and steer with the other.

A trigger above its threshold overrides the horizontal sticks. LT turns left, RT turns right. Their difference sets the turn rate. Full deflection requests up to 40°/s. The actual speed depends on the motor and surface. Release both triggers and centre both sticks to stop manual motion. LB + RB or the micro:bit B button remains the emergency stop. Manual driving has no automatic obstacle or edge protection.

## Quarter turns

The Xbox shoulder buttons request a 90° turn relative to the starting heading. Start from rest on a level floor with space all around. Release sticks, triggers and the D-pad. The controller does not need a dashboard connection.

| Gesture | Result |
|---|---|
| Tap LB | Turn 90° left from the starting heading and stop |
| Tap RB | Turn 90° right from the starting heading and stop |
| Keep LB or RB down | Turn once, verify the heading and walk at 68% or 80% PWM while the same button remains down |
| Release during the turn or verification | Complete only the turn. No forward motion |
| Release during forward travel | Stop both motors |
| Both bumpers, both stick buttons, or B on the micro:bit | Emergency stop, including during the turn |

The turn starts after a short guard interval for the two-button stop. A single held button never repeats the turn. An extra press or conflicting input cancels the manoeuvre. Return to neutral before requesting another movement. Disconnecting the Xbox stops the drive. The firmware requests a 600 ms BLE supervision timeout. Detection of a radio failure can take time.

The turn controller requests **36°/s** for the main part of the turn. This leaves 10% of the nominal drive command available for feedback before saturation. The target speed decreases over the final 27°. The firmware estimates how far the robot will coast and cuts power up to 8° early. The actual speed depends on the floor, battery and motor. The dashboard's **YAW_MAX** still applies to heading hold and autonomous navigation. LB/RB turns use a separate speed profile.

When the magnetic heading advances by less than 3° in 350 ms, the controller can raise a low turn command to 31°/s for 100 ms at a time, at most once every 250 ms. If the heading fails to advance by 3° within 1.7 seconds, the robot stops. The pulses never extend that deadline.

The navigation loop uses the measured starting heading and handles the 0° boundary. It checks rotation against the magnetometer, waits for the robot to settle and checks four fresh pairs of readings. The acceptance limits are 6° for the estimated heading and 9° for the magnetic observation. Neither is an independent measure of mechanical angle.

With build 47 a single rejected IR or compass sample during a turn or its stationary check cuts motor power. Two fresh, valid pairs must arrive within 200 ms to continue. A second invalid reading during this check, a stale timestamp or a large angle jump blocks the manoeuvre. A sensor failure while walking latches the stop immediately. Release the controls and inspect the path before trying again.

| Minimum of both fast and filtered front readings | Held LB/RB |
|---|---|
| 25 cm or less | Stop the turn or walk |
| Above 25 cm through 27 cm | Turning permitted, walking blocked |
| Above 27 cm and below 40 cm | Walk at 68% PWM |
| At least 40 cm | Walk at 80% PWM after four clear readings |

Each turn still needs four stable readings before forward motion. A lower reading slows or stops the walk immediately. A blocked path never starts a scan or an automatic retry. These limits apply only to the held shoulder buttons. A short press never authorizes walking. Keep the floor clear in every direction. Both sensors estimate distance from reflected light. A floor reflection can look like a nearby obstacle and a dark object can look far away. There is no edge detection.

During navigation **I** means an IR reading was missing or invalid, **M** means the compass could not confirm motion, **!** indicates insufficient or unstable clearance and **X** covers other stops. See **Radar** for the last reason and live readings. Current readings can change after the stop.


## Pair a CHERRY KW 7100 MINI BT

1. Keep the body on a stand and the Xbox controls neutral. Double-tap **A on the micro:bit**. The two releases must fall within 500 ms. Proxi stops the motors and shows **K**. Holding A instead initiates gamepad pairing.
2. On the [CHERRY keyboard](https://www.cherry.de/de-de/produkt/kw-7100-mini-bt/downloads), hold Fn and a free F1, F2 or F3 channel key for about five seconds.
3. Type all six digits shown on the LED matrix directly on the CHERRY, including leading zeros. Press Enter. Each digit stays visible for 1.6 s, with a 300 ms blank between digits. A 2.5 s pause separates repeats. Restart pairing after a timeout. Board B cancels the search.
4. Tap and release Esc. Check **Input devices** for valid reports and the keyboard enable state. If Xbox shows H, also tap and release green A. For future sessions, select the saved Proxi channel and tap Esc.

### Keyboard controls

| Key | Command |
|---|---|
| ↑, Q or W | Walk forward |
| ↓ or S | Walk backward |
| ← or A | Turn left |
| → or D | Turn right |
| Hold Option or Alt before a direction | Use 68% PWM instead of 80% |
| Space or Esc | Stop both motors and navigation. Drive stays locked while held |
| F5 or Command + R | Toggle CSV recording on the connected dashboard |
| F6 or Command + Tab | Switch between Live and IR radar |

With build 44, hold a single direction key to keep moving at **80% PWM**. Release it to stop. Hold Option or Alt before pressing the direction for 68% PWM. The modifier is sampled at key-down. PWM controls motor power. Actual speed varies with battery voltage, load and floor friction. Proxi has no speed encoder. **Live → Motors** shows the signed PWM duty. The raw telemetry command is 75 for 80% duty and 60 for 68% duty.

A single HID press is enough. Proxi checks the motion interlocks every 50 ms while the key is held. This keeps the motor watchdog alive without requiring keyboard repeat events. If the main loop stalls, the motor worker still stops stale drive commands after 750 ms. A release, contradictory report, invalid input or keyboard disconnect stops keyboard motion. Radio loss is detected after BLE supervision times out. The firmware requests a 600 ms supervision timeout on the keyboard link. Keep B on the micro:bit within reach.

An active Xbox stick, trigger or D-pad has priority. Taking over from the keyboard or losing the Xbox link stops the current movement. After a stop release all direction keys before pressing a direction again.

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

**Input devices** shows boot and fault counts for the current RAM session. A power loss or firmware change can reset those counters. Use the matching ELF to interpret saved exception addresses. For a connection test, check both inputs with the dashboard connected, restart the board, then verify neutral input and the emergency stop again.

The NCS build contains a scoped workaround for [Zephyr issue 106450](https://github.com/zephyrproject-rtos/zephyr/issues/106450) based on [timer fix 108980](https://github.com/zephyrproject-rtos/zephyr/pull/108980). CMake patches a build-directory copy of the known radio source for the affected configuration. The installed SDK remains unchanged. On SDK upgrades check CMake diagnostics and `compile_commands.json`.

See [Dance and heading control](dance.md) for the Share and Menu buttons and [the README](../../README.md) for drive and navigation.
