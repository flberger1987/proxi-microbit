# Dashboard guide

[Project home](../README.md) · [USB setup](first-install.md) · [Development](../CONTRIBUTING.md)

![Start screen with offline, USB and Bluetooth choices](images/welcome.png)

## Try it offline

Choose **Try the virtual Proxi** in the app. It opens the radar. All sensor values and motion are simulated.

1. Choose **Right clear** and click **Explore**. **Radar** shows the map available to the controller. **Test area** shows the simulated obstacles and the actual path in the model. The firmware receives sensor readings only.
2. Click **Pause** and open **Test options** to step forward by **+ 50 ms**. **Reset simulation** or a scene change ends the current recording and resets the virtual robot. **Stop** presses the simulated micro:bit B button.
3. In **Test options**, choose **Turn motor jammed** and try **Full scan**. The drive should stop and stay blocked until you clear the fault and explicitly restart.
4. Compare **Wall** and **Dark wall**. A weak return can lead to contact. Compare the IR map with the contact count and the path in **Test area**.

The virtual robot runs application firmware with simulated BLE, HID reports, motion, ADC, IMU, PWM, flash and time. Simulation does not scan for nearby devices. Hardware timing, radio reliability, foot slip, stopping distance and the optical properties of real surfaces still need physical testing.

| Source command on macOS | Use |
|---|---|
| `./start_dashboard.sh --virtual-proxi` | Interactive robot, controls, faults and simulated firmware |
| `./start_dashboard.sh --radar-demo` | Eight navigation scenarios, replay and decision timeline |
| `./start_dashboard.sh --demo` | Offline P12 step-response and modulation experiment |
| `./start_dashboard.sh --mag-demo` | Compass and motor compensation with the firmware filter |
| `./start_dashboard.sh --fft-demo` | Magnetic spectra at rest, with no load and under load |
| `./start_dashboard.sh` | Connect to a real Ozzy over BLE |
| `.venv/bin/python tools/telemetry_receiver.py` | Console telemetry |

Use `.\start_dashboard.bat` with the same arguments on Windows. The source launcher offers the start menu with `--welcome`.

## Dashboard navigation

The language menu is at the bottom of the sidebar. On narrow windows, hover over a navigation icon to see its name. Recording and connection status stay in the header across pages.

| Section | Pages | Main actions |
|---|---|---|
| Operate | Overview, Radar, Sound, Dance | Check heading, IR and motor output, inspect a scan, preview sounds and run a routine. The simulator adds Test area. |
| Analysis | Recordings, Magnetic FFT, System | Review a CSV, compare motor spectra and inspect thread usage. |
| Settings | Input devices, Infrared, Magnetometer, Heading control, Bluetooth, USB setup | Read the controller pairing instructions, calibrate sensors, adjust PID values and select a board. |

**Overview** shows both front distances in centimetres and the corresponding reflection in millivolts. Expand **IR modes** for the modulation and baseline controls. **Infrared** holds calibration, curve fitting and device transfer. A dash indicates missing or stale data. An asterisk marks a measurement limit. The heading plot unwraps north crossings while retaining the original samples in CSV files.

The **Bluetooth** and **USB setup** buttons stay disabled in simulation. Navigating away from an active dashboard-controlled dance or automatic motor measurement stops it. Changing the language keeps the current page open.

## Bluetooth connection manager

Open **Bluetooth** under **Settings** in the live dashboard. Starting with build 56, the Mac remembers the confirmed Proxi ID and reconnects to that board even when the OS changes its Bluetooth identifier. To switch robots, stop the search or disconnect, click **Scan**, choose a device and click **Connect selected**. **Forget Proxi** clears just the local selection. The automatic connection preference is saved on this Mac.

The ID is public and stable. Nearby observers can recognize the robot. It provides no authentication. See the [radio roles, parameters and offline verification](hardware/bluetooth-ota.md#build-56-device-selection-and-reconnect).

![Input devices and controller mappings in the simulation](images/controllers.png)

## Using the real robot

**Check the stop controls first.** For initial pairing and bench work, secure the body on a stand with the legs free. For navigation and heading-controlled dances, use a level floor with space all around. Keep stairs, edges, people and loose cables out of the path. Proxi has no rear or drop-off sensors. Manual motion does not include automatic collision avoidance.

1. Start without holding either board button. Leave the visor clear during startup. If the board needs firmware, see [First installation](first-install.md).
2. Choose **Connect via Bluetooth** or start the dashboard from source. Check the compass, both IR channels and the data rate in **Overview**. If the compass has no valid profile, follow the [calibration procedure](hardware/kosmos-proxi.md#compass-calibration).
3. [Pair the Xbox controller or CHERRY keyboard](hardware/xbox-controller-ble-hid.md). **H** means that the Xbox input channel is subscribed and the first valid report is pending. With the controls neutral, tap the green Xbox A button and release it. Check **Input devices** for both links.
4. Test **B on the micro:bit** before running the robot on the floor. The Xbox B button plays a click and displays a wink.

| Control | Action |
|---|---|
| Hold board A for about 1 s | Start gamepad pairing when idle, cancel the scan or disconnect the gamepad |
| Double-tap board A | Search for a CHERRY keyboard |
| Hold board B for 3 s | Begin compass calibration with the drive locked |
| Hold only board A at power-up until I appears | Enter the motor-disabled P12 measurement mode |
| Either stick up / down | Walk forwards / backwards |
| Either stick left / right | Turn left / right. Move diagonally to walk and turn together |
| LT / RT | Turn left / right with priority over the horizontal stick axes |
| Tap Xbox LB / RB from rest | Turn 90° left / right at a target rate of 36°/s, slow down, verify the heading and stop |
| Keep LB / RB held through the turn | Walk on the new heading at 68% PWM above 27 cm or 80% from 40 cm. Release to stop walking |
| D-pad up | Begin navigation from rest or retry after a block or survey |
| Hold View and press D-pad up | Survey 360° in place and stop near the starting heading |
| D-pad left / right / down during heading hold | Turn 90° left / 90° right / 180° and check the new path |
| Move either stick or use a trigger | Take over from autonomous navigation |
| Share / double-tap Menu | Cycle the three standalone dances / start the selected routine |
| Board B, LB + RB, or both stick buttons | Stop drive and navigation. Release controls to re-enable |
| Hold board A + B for 5 s while idle | Clear all gamepad bonds recognized by this firmware. Use only for an intentional reset |

The left stick takes priority on each axis independently. Centring both sticks and releasing the triggers stops manual driving. A short shoulder press completes the turn even after release. To cancel during the turn, press both bumpers or B on the micro:bit. Leave room on all sides. See [Xbox quarter turns](hardware/xbox-controller-ble-hid.md#quarter-turns).

### Keyboard driving

On the CHERRY, tap and release Esc to enable input. Hold one arrow key or Q/W, A, S or D for continuous movement at 80% PWM. Release to stop. Hold Option/Alt first for 68%. Space, Esc or B on the micro:bit stops motion. See [keyboard controls](hardware/xbox-controller-ble-hid.md#keyboard-controls).

### Navigation and radar

The local planner makes decisions on the robot. The **Radar** page displays and records them. A disconnected dashboard can leave autonomous navigation running. Loss of the gamepad stops it.

Proxi starts with a slow probe. At an obstacle it checks seven bearings from −60° through +60° and can expand the search to 18 sectors of 20°. After each turn it waits for the robot to settle and takes four fresh measurement pairs. A passage needs at least three adjacent stable clear sectors. Proxi checks the centre again before advancing.

Red means at most 25 cm, amber means caution and green means at least 40 cm. Grey means unknown. The two bright squares show the latest front readings. Positive angles point left. **Heading up** follows the robot. A previous scan may remain visible for orientation while moving. A new search starts with an empty map. A star marks a distance limit. A dark or angled obstacle can also produce a weak echo.

During navigation the LED matrix shows **I** for an IR failure, **M** for a compass failure, **!** for a clearance stop and **X** for other failures. Stale sensors, a stalled turn, a timeout or a failed search can block the drive. Check the reason, inspect the path, then use D-pad up to retry. **Export** saves a PNG, `radar.json` and sector CSV data in `messungen/radar/`. Use **Load** to replay a recording and **Decision** to jump to a decision.

![Simulated heading controller and tracking error](images/heading.png)

### Measurements, sound and dance

- [IR, compass, motor field and FFT](hardware/kosmos-proxi.md) covers wiring, calibration, reference measurements and limits. **Infrared → Live signal** saves one pair at a time. Fit both curves, test them in RAM and verify independent distances before saving permanently.
- [Controller pairing and recovery](hardware/xbox-controller-ble-hid.md) covers BLE profiles, keyboard shortcuts, the first input report and targeted recovery of a missing key.
- [Dance and heading control](hardware/dance.md) covers all five routines and the single-turn command. **Preview on Mac** leaves the drive off. **Start on Proxi** requires confirmation and can move the robot. During real motion the robot plays the melody and the Mac stays silent.
- **Sound** sets the speaker volume for the current boot. At 0% even alerts are silent. Use **Record** to record telemetry. The dashboard logs telemetry at about 20 Hz and marks stale readings with `heading_stale` and `ir_stale`. The **Recordings** page reads existing `*_telemetrie.csv` files.

The dashboard, probes and simulations share file formats. Keep personal sessions under `messungen/`. Build directories, caches, captures and device backups are ignored by Git. The six processed motor samples and two stereo tracks in `tools/assets/` are runtime resources for previews.


![IR calibration with simulated readings](images/infrared.png)

![Dance controls in the simulation](images/dance.png)
