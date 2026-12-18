# Dance and heading control

Open **Dance** in the [telemetry dashboard](../../README.md). The language menu at the bottom of the sidebar switches between English and German without interrupting an active session. The routine names stay the same in both languages.

| Routine | Tempo | Duration | Movement |
|---|---:|---:|---|
| Pendel | 100 BPM | 19.2 s | 32 beats, 22 turn pulses in place, alternating eyes and a heart finale |
| Doppelbeat | 120 BPM | 20 s | 40 beats, 22 turn pulses and two step pairs with an octave riff |
| Orbit | ≈143 BPM | 20.16 s | 48 beats, 30 turn pulses and two step pairs with a rotating light pattern |
| Freilauf | 120 BPM | 73.15 s | 36 bars in E minor plus a tail, six step pairs and ±9° headings relative to the start |
| Kehrtwende | 120 BPM | 32.5 s | 16 bars in D minor plus a tail, four step pairs and mirrored turns through 10° and 20° |

## Start and stop

- **Preview on Mac** plays the selected routine locally. The drive stays off. For the three short routines **Motor sounds on/off** adds or removes recorded motor samples. For the two long routines you hear the stereo mix.
- **Start simulation** appears only in the virtual dashboard. Select **Open floor** and 1× speed. Simulated recordings use a separate filename prefix.
- **Start on Proxi** requests real motion. The firmware runs the choreography, LEDs and single-voice melody on the robot. The Mac player stays silent. The speaker volume is set under **Sound**.

For real motion, use a level floor with space on all sides and slack in any attached cable. Proxi has no rear or drop-off sensors. Leave more than 25 cm clear in front of both sensors for Pendel and at least 40 cm for everything else. A bench stand prevents a heading-controlled turn from making progress.

1. Connect the [Xbox controller](xbox-controller-ble-hid.md). Release the sticks, triggers and buttons. If H appears, tap and release green A. Check both readings in **Overview**.
2. Select a routine. **Share** on the controller cycles only the first three. For Freilauf and Kehrtwende, select the track directly in the dashboard and leave **Dance** open.
3. Click **Start on Proxi**, check the area again and click **Area clear · Confirm start** within eight seconds. A rapid double-click does not confirm the start. Alternatively, press and release Xbox Menu twice within 0.6 seconds. The long tracks have a one-second count-in.
4. To stop, press **Menu** once, **B on the micro:bit**, **Stop dance**, Esc or Space. A manual direction, a stick, a trigger, LB + RB or both stick buttons also stop the routine. Return controls to neutral before requesting movement again.

Leaving the Dance page stops a dashboard-started motion. The three short routines can run independently when started with the Xbox. Long tracks and single turns require the live dashboard. Missing heartbeats, loss of Xbox, blocked clearance, stale heading, conflicting activities or a timing failure can end a run. The controller does not resume a cancelled dance on its own.

## Single turns and step timing

For one turn, enter an absolute compass angle from 0 to 359° in **Target heading**, click **Set heading**, then confirm the start. Proxi takes the shorter route across north. For example, 355° to 5° is a 10° turn. Positive changes point left. The firmware waits at least 550 ms with no turn command before checking the result. It requires a filtered error of at most 3°, a direct magnetic error of at most 5° and a rate below 5°/s. A turn times out after 16 s.

For long dances, the target angles are relative to the initial heading. Proxi estimates turn duration separately for each direction. After the motor is off, it compares the requested and measured changes. Main pulses teach the controller about the surface. Correction pulses do not change this estimate. A new dance resets the learned response.

- Up to 5° of residual error requires no new pulse. At a bar boundary, an error above 10° in the filtered heading or 12° in the magnetic observation stops the routine. Both readings use the same magnetometer.
- With the fast floor response measured on the test robot, the first 9° turn takes roughly 150 ms. The main pulse is limited to about 200 ms and a single correction to about 100 ms. A sluggish initial response can select the longer turn controller. Control updates run in 50 ms steps.
- **Gentle** caps the long routines and single turns at 68% PWM. Walking pulses last 400 ms. Normal mode uses 300 ms at 88% for walking and up to 84% for turning. A step pair means forward then reverse. Proxi has no encoder to confirm the length of a step.
- A moderate foot strike during a walking bar cuts the current pulse short. The skipped part is discarded. A strong shock or three consecutive out-of-band samples stop the dance. Heading and IR checks remain active.
- In the short routines the two motors run separately. Doppelbeat walks forward on beats 7 and 27 and backwards on 9 and 29. Orbit uses beats 9 and 32 forward, 11 and 34 back. There is a full rest beat before reversing.

## Recording and interpretation

Freilauf, Kehrtwende and a single heading request automatically write a CSV to `messungen/tanz/` at completion or cancellation. The main REC button is independent. The file contains device time, bar, heading, target, signed error, yaw rate, motor duty derived from the command, IR readings, acceleration magnitude in mg, stale flags and stop reason. Here mg means one thousandth of standard gravity. The app records neither camera frames nor microphone audio.

The robot owns the time base. The player columns are empty during a real run. In simulation the app can adjust playback rate slightly or seek to follow the virtual device clock. Its reported offset excludes unmeasured loudspeaker latency.

**Build 43 floor trial.** Freilauf completed with Gentle selected. The log shows six forward and six reverse impulses. Over 26 bars with a heading target, the mean absolute end-of-bar error was 1.9° and the maximum was 5.3°. The compass reported 149.5° at the start and 147.6° at the end. Both motors and the speaker stopped. These are onboard readings from one run. Kehrtwende and the single-turn command were checked in simulation.

## How the music uses the motors

Six processed recordings from the robot on a stand live in `tools/assets/proxi_motors/`. The short patterns leave space for the gearbox at motor onset. Selected frequencies from the recordings were lowered by octaves to create response notes.

| Recording | Peak | Response |
|---|---:|---:|
| Left turn | 3,585 Hz | 448 Hz |
| Right turn | 3,629 Hz | 907 Hz |
| Forward | 1,706 Hz | 853 Hz |
| Reverse | 2,104 Hz | 526 Hz |
| Fast walk | 3,133 Hz | 783 Hz |
| Fast turn | 1,636 Hz | 818 Hz |

Eight short stand tests gave one pair per direction. At 68% PWM, recorded RMS level fell by 3.1 dB for right turns, 2.4 dB for left turns and 2.3 dB forwards. It rose by 1.7 dB in reverse. These relative microphone levels do not establish sound pressure or performance under load.

The real robot runs the score in `sound_bank.c` on PWM1 at 5 ms resolution. To recreate the stereo recordings from the project root, choose unused output paths.

```bash
.venv/bin/python music/freilauf.py Freilauf.wav
.venv/bin/python music/kehrtwende.py Kehrtwende.wav
```

## Dashboard protocol

`DANCE?` reads state. `DANCE:0` through `DANCE:2` select the short routines. `DANCE:F1` and `DANCE:R1` select the two long pieces. `DANCE:H1030` selects a single 30° turn. The first digit after F, R or H selects Gentle (1) or Normal (0). Selection does not start motion.

The reply contains index, state, elapsed milliseconds and acknowledgement. Long routines and single turns add the device start timestamp including count-in and twice the absolute bearing plus the profile bit. A routine has zero in the bearing field.

After operator confirmation, `DANCE:ARM` plus the index requests a one-use ticket. `DARM` returns the index, configuration and a four-digit ticket. The dashboard checks the selection and sends `DANCE:GO` plus that ticket within 900 ms on the same connection. `DANCE:K` renews the motion lease. It expires after 700 ms. `DANCE:STOP` cancels pending or active motion. This prevents accidental replays. The ticket does not authenticate the sender. Operate only in a controlled environment.
