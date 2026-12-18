# Hardware, sensors and calibration

The KOSMOS Proxi 620585 uses a walking motor and a turning motor. Both motors are fixed relative to the sensor board. The feet and chassis move. The firmware targets a micro:bit V2 fitted with an ST LSM303AGR on the internal I²C bus. Check the [micro:bit hardware list](https://tech.microbit.org/hardware/i2c/?board-version=v2) if your board has a different sensor.

| Function | micro:bit connector | SoC or bus |
|---|---|---|
| Walk forward / reverse | P13 / P14 | P0.17 / P0.01 |
| Turn left / right | P15 / P16 | P0.13 / P1.02 |
| Left / right IR | P0 / P1 | AIN0 / AIN1 |
| Both IR emitters | P12 | Active high, shared |
| Accelerometer / magnetometer | Internal I²C | 0x19 / 0x1E |

Use the [dashboard](../../README.md) with **English** selected to match the controls in this guide. A change of display language preserves the active sensor mode. File paths and protocol fields retain their original names.

## Infrared measurements

The [KOSMOS manual, page 38](https://fragkosmos.zendesk.com/hc/de/article_attachments/21353967189404#page=38) locates the sensors under the visor. [KOSMOS product notes](https://www.kosmos.de/pages/zusatzcontent_exkaesten/kosmos-proxi-weitere-produktinformationen) identify strong artificial lighting and direct sunlight as sources of interference. Neither source identifies an emitter part number, wavelength, beam angle, current limit or receiver transfer function. The firmware assumes no specific wavelength. The stock driver and optics remain unchanged.

A card measurement covers the entire optical path. Visor reflections, target material, surface angle, ambient light and the receiver all influence the result. A larger electrical input range does not imply a longer reliable optical range.

### ADC and ambient subtraction

Each receiver measures the emitter-off level, the emitter-on level and the off level again. Reflection is `on − (off₁ + off₂) / 2`. This reduces slowly varying ambient light. Rapid flicker, direct sunlight and clipping in the receiver can still affect the estimate. P12 switches both emitters together, so the two receiver readings cannot separate the individual emitters.

The [nRF52833 SAADC](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/saadc.html) uses 12-bit conversion and a 0.6 V reference. Nominal full scale is the reference divided by gain. Pin and circuit limits still apply.

| Gain | Nominal full scale | mV per count |
|---|---:|---:|
| 4 | 150 mV | 0.037 |
| 2 | 300 mV | 0.073 |
| 1 | 600 mV | 0.146 |
| 1/2 | 1,200 mV | 0.293 |
| 1/4 | 2,400 mV | 0.586 |
| 1/6 | 3,600 mV | 0.879 |

Each receiver has its own gain. A triplet reaching 3,900 counts triggers a wider range when available and a complete retry. A clipped value can skip one range. Six consecutive readings with adequate headroom allow a return to a narrower range. Each triplet is converted using the same gain. Normal sampling uses 4× oversampling and a 40 µs acquisition time.

The factory table normalizes levels to 4× gain and clips at 4,095 counts. The inherited points are 100, 350, 1,050, 3,000 and 4,000 counts for 550, 350, 250, 180 and 100 mm. Startup bias estimation accepts only small reflections below 100 normalized counts. Keep the front clear during startup. Factory distances are provisional. A maximum reading can mean a poor reflection, and a minimum reading may hide an even closer target.

### Choose a live mode

Start normally. In **Overview → IR modes** or **Infrared → Live signal**, choose a mode with the robot stationary and other measurements stopped. Wait for device confirmation. Both views show the reflection in mV and the filtered distance from the active curves in cm. A star marks the limit of the current curve. A dash means no usable distance. Changing modes clears old live samples and selects the corresponding profile.

| Mode | Emitter sequence |
|---|---|
| 1 × 200 µs | Off, on, off with 200 µs per phase. Factory default |
| 1 × 800 µs | Same triplet with 800 µs per phase |
| 4 × 200 µs | Nine alternating phases starting and ending off. Average four readings |
| 4 × 800 µs | Same four-pulse measurement with a longer settling interval |

These times are nominal waits before conversion. ADC and task scheduling add overhead. For precise timing use the dedicated P12 probe below. **Set baseline** remembers the median of the last five clear samples for each side in the selected mode. The displayed Δ is relative to that reference. It does not alter the firmware curve.

### Fit the two distance curves

1. Fix the robot in its normal orientation. Place the tape measure’s zero at the front of the visor. Centre a matte white card, preferably A3 landscape, perpendicular to the viewing direction. Keep lighting, material and pulse mode constant.
2. Enter each distance in cm in **Live signal** and click **Save level**. Each click immediately saves one fresh pair to a per-mode CSV under `messungen/ir/`. Small and negative returns are retained. The next click requires a new sample. Repeat distances and any order are allowed.
3. **Fit curve** works locally with two distinct valid distances per side. The app takes the median at each distance and fits a decreasing isotonic curve with shape-preserving interpolation. **Load** reopens measurements. **New series** keeps the previous file intact.
4. To upload, provide at least four distinct valid distances per side spanning 10 to at least 40 cm. Include extra points around 25 cm. The two tables share an interval from 100 mm to the last common distance, capped at 550 mm. Each table uses 17 evenly spaced distances, including both endpoints. Reflection is stored in units of 0.125 mV. Values must be positive, strictly decreasing after quantization and span at least 30 units.
5. **Test on Proxi** transfers both curves and selects the pulse mode in RAM. The firmware checks bounds, ordering and checksum before applying either side. Measure independent distances between the original points. If they agree, choose **Save permanently** to persist the profiles and mode. The firmware reads the record back to verify it.
6. Repeat for other surfaces before relying on the result. To remove the custom profile for the active mode, open **Device profile · 10–55 cm**, choose **Test factory curve**, verify the result and choose **Save on Proxi**.

The test robot used 13 pairs over seven distances between 10 and 50 cm at 4 × 800 µs. Its stored table ends at 50 cm. Those measurements belong to that robot and setup. They are separate from the firmware images.

### Fixed six-point profile

The alternative **Device profile · 10–55 cm** workflow uses the older normalized range. Select **Activate mode** and record a clear view. Use **Capture point** at 10, 18, 25, 35, 45 and 55 cm. Each point uses 16 separate sample pairs. Then measure 30 cm as an independent check and remove the card for a second baseline. **Back** repeats a point. The complete series is saved as JSON.

A drifting baseline, clipped readings, indistinguishable points or an error above 3.5 cm at the check distance prevent acceptance. **Test curves** activates the two tables in RAM. **Save on Proxi** persists all modified profiles. Use the free fit above when the older 150 mV normalized range is too narrow.

### P12 step response and modulation

Power on while holding only board A until **I** appears. This boots the dedicated probe with the drive disabled. Return to normal operation by restarting without holding a button. The dashboard identifies the probe automatically. Run `./start_dashboard.sh --demo` to practise without hardware.

1. With dim, uniform light, place the white card at 25 cm. Select **Measure card at 25 cm**, remove your hands and wait for confirmation. Remove the card and choose **Measure clear view**.
2. Optionally select **Start bright light comparison**, increase the lighting and repeat the two positions. Keep the light fixed within a pair. For a single trace choose a step response or frequency and **Measure selection once**.
3. Open the saved results. The dashboard generates a chart and summary in both languages for new sessions. Older folders with only `p12.png` and `ergebnis.txt` display their original results. Raw data and `einschwingen.csv` and `frequenzen.csv` remain under `messungen/ir/`.

The probe measures one ADC input per pulse train, alternating inputs while both emitters switch together. Each step is 2 ms off, 2 ms on, 2 ms off. The primary trace uses 50 µs spacing with 40 µs acquisition. A 20 µs trace with 10 µs acquisition checks for faster responses. Timing uses Nordic [TIMER](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/timer.html), [PPI](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/ppi.html), [GPIOTE](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/gpiote.html) and SAADC.

The sweep covers approximately 250 Hz to 5 kHz with four pulses at 50% duty within each burst. The 40 µs sampling window starts 48 µs before the next edge. The analysis evaluates settling to within 5% of the plateau. It rejects clipped traces and requires sufficient valid repeats, a window after settling, 80–120% of the reference swing and at least 12 dB signal-to-noise ratio. A shared recommendation has to work on both sides and under all recorded light levels. The experiment uses short bursts. It does not establish a safe continuous LED duty cycle.

### Command-line measurement tools

Close the dashboard before using a hardware probe. The CLI keeps the original German option names. Use `--weiter DIRECTORY` to resume or `--auswerten DIRECTORY` to analyse a saved session. Only one application should own the BLE dashboard link.

```bash
./ir-modulation.command --demo
./ir-modulation.command --wiederholungen 12
./ir-messreihe.command
./ir-messreihe.command --oberflaeche grau
.venv/bin/python tools/ir_compare.py simulate --plot ir.png
```

`ir-messreihe.command` uses normal IRADC mode. Press Enter at each position or q to pause. It collects 60 distinct pairs at each point. Start with a clear view, then train at 10, 18, 20, 25, 35, 45 and 55 cm. Check at 50, 40, 30 and 15 cm and finish with a clear view. Reply `j` for the brighter run. The tool uses a median and a scatter estimate of at least one ADC count. It requires 54 valid readings, tests separation from the baseline and keeps the widest strictly decreasing sequence of at least three distinguishable points. It interpolates within that interval only.

The files `rohdaten.csv`, `messpunkte.csv`, `kennlinien.csv`, `kennlinien.png` and `pruefung.csv` contain samples, point summaries, curves and independent checks. `hell_dunkel.csv` compares lighting conditions. The guided CLI does not change device settings.

## Compass calibration

The [LSM303AGR](https://www.st.com/resource/en/datasheet/lsm303agr.pdf) supplies acceleration and magnetic field. There is no independent yaw gyro. The firmware requests 100 Hz and normally processes a pair every 50 ms. It discards the first three startup samples before initializing the magnetic reference. A slowly varying gravity estimate reduces gait-induced tilt. The filter predicts yaw from motor command and corrects it with the compass. It rejects large field-strength changes, but a rotated magnetic field of similar strength can still bias the heading.

The current model assumes −0.4°/s per percent turn command, a 1 s effective time constant, process weights of 0.1 and 120 per second, and 16 deg² observation variance. A gap above 300 ms reinitializes the filter. To rerun the model offline use `.venv/bin/python tools/sensor_model.py --optimize --plot heading.png`.

1. Practise with `./start_dashboard.sh --mag-demo` or connect to a stationary Proxi in normal mode. Keep steel, magnetic mounts, loudspeakers and power cables away. Leave the micro:bit installed.
2. Open **Magnetometer → Calibration**. Select **Start calibration**, or **Lock drive and calibrate** when the Xbox is connected. Alternatively hold board B for 3 s. Leave the controls neutral.
3. Slowly turn the whole robot around all three axes. Pause briefly with the display, back, each side and both USB orientations facing up. Pass through intermediate angles. The six face indicators refer to gravity. The eight sectors refer to magnetic coverage.
4. Wait for 600 valid samples, normally about 30 s. The plot displays raw and corrected values. Drag to rotate and scroll to zoom. **Save CSV** exports up to 4,000 samples and a JSON snapshot of the parameters under `messungen/magnetometer/`.
5. A successful new static calibration replaces the previous compass profile and clears the old motor correction. Rejected measurements and failed writes retain the previous profile. Return the controller to neutral before enabling drive again.

The static fit removes the three outermost readings at each end of each axis, then estimates offsets and diagonal scale factors. It requires all six orientations and at least three samples in each corrected field octant. Corrected field variation must be at most 12% and may increase by at most 1.5 percentage points. The fit cannot correct an arbitrary rotated ellipsoid.

## Motor field compensation

Secure the body against rotation on a nonmagnetic stand. The legs must move freely. A valid static profile is required. Connect the Xbox, release all controls and check **Input devices**. If H appears, tap and release green A.

1. In **Magnetometer → Motor field** select automatic control, confirm the setup and choose **Start automatic motor test**. Stay on that tab. The firmware runs 17 phases, alternating rest with forward, reverse, right and left, first at 84% PWM and then at 52% for verification. A disturbed direction can be repeated. The automatic run is limited to 45 seconds with about 1.4 seconds per powered section.
2. **Cancel**, board B, a manual override or leaving the tab stops automatic drive. In manual mode use the stick for walking, RT for right and LT for left. Aim for 75–100% while training and 40–65% while verifying. Release the controls to stop manual motion. **Cancel** alone ends a manual measurement.
3. Inspect the dashed preview and directional coefficients. **Save and enable** accepts a validated model while stopped. **Discard** retains the old one. A saved correction can be disabled or re-enabled at rest.

Each phase needs 12 consecutive samples. The first four are discarded. The motor contribution is estimated from the mean field relative to the adjacent rest windows, divided by PWM fraction. Training and validation use different power levels. Directions with too little benefit can receive zero correction. The firmware requires at least 0.8 µT initial error, a reduction of at least 20% overall, and no direction worse by more than 0.30 µT. Each full-power vector is limited to 20 µT.

During use the firmware scales the applicable walk and turn vectors by their signed direction and duty. It subtracts the combined contribution before static correction. If the combined vector exceeds 20 µT, the sample uses static correction alone. PWM is a proxy for current. Ground load, battery state and friction can change the field at the same duty. For context see [PX4 compass power compensation](https://docs.px4.io/v1.14/en/advanced_config/compass_power_compensation) and [ArduPilot compass setup](https://loud.ardupilot.org/copter/docs/common-compass-setup-advanced.html).

## Magnetic FFT

Use `./start_dashboard.sh --fft-demo` for a synthetic comparison. On hardware choose one direction and duty for the entire series, for example **Walk forward** at 60%. Keep compass calibration, motor compensation, initial orientation, battery and environment as consistent as possible.

| State | Setup |
|---|---|
| At rest | Both motors stopped. Record this first |
| No load | Body secured on a stand, legs free |
| Under load | Feet on a clear, level path with enough room for the entire run |

With automatic control, confirm the setup for each powered measurement. Expect about six seconds of motion. Stay on the tab. Stop with board B or **Cancel**. In manual mode release the gamepad to stop motion. Never change the support while the motors run.

The firmware samples 512 consecutive readings after checking the required motor conditions. At 100 Hz this is nominally 5.12 s with approximately 0.195 Hz spacing. The actual rate comes from timestamps. The micro:bit computes a mean-subtracted, Hann-windowed FFT for each raw and corrected magnetic axis. The Mac compares this with its NumPy result. The default band ends at a quarter of the sample rate, about 25 Hz. **Up to Nyquist** extends the display to about 50 Hz, where the sensor response is attenuated. Higher frequencies can alias.

- **DC-Δ** compares the mean with the reference at rest. For combined XYZ it is the magnitude of the difference vector.
- **AC-RMS** measures fluctuations around the mean. The load comparison subtracts the unloaded RMS from the loaded RMS.
- **Peak** and **Amplitude** identify the strongest component in the selected band. Compare with acceleration to look for mechanical coupling. Rotation in Earth’s field can change individual axes.
- **Combined XYZ** combines the three per-axis amplitudes after transformation. **Magnitude** transforms the magnitude time series. They answer different questions.

Use **Export** for the session, CSV and plot under `messungen/fft/`. Use **Load** to reopen `session.json`. Inspect warnings about PWM mismatch, gaps, orientation and calibration before interpreting differences.

## Sound

The speaker starts at 100% software volume. The firmware adjusts the duty cycle nonlinearly up to 50%. The audible level depends on pitch, mounting and the speaker. See [micro:bit PWM sound generation](https://support.microbit.org/support/solutions/articles/19000125291-how-the-micro-bit-produces-sound-via-pwm).

Select a sound under **Sound**, use **Play on Mac** for the digital preview or **Play on Proxi** with the robot stopped. **Apply volume** changes all sounds until restart. A zero setting silences warnings as well. If the slider differs from the device, **Apply … & play** sends the volume first. Xbox A, B, X and Y trigger Call and response, Click, Pixel trill and Radar. For offline rendering run `.venv/bin/python tools/proxi_sounds.py Proxi-sounds.wav`. See [Dance and heading control](dance.md) for the longer routines.

## Wire formats and persistence

| Message | Contents |
|---|---|
| `IRADC` | 20 bytes, little-endian `<BBI2B6H`. Tag 0xAD, validity mask, timestamp, two gain indices and three ADC pairs |
| `IRFIT?` | Mode, distance limits, CRC32 and dirty flag |
| `IRFIT:` / `IRKEEP:` | Stage a pair in RAM / verify mode and checksum before saving. CRC32 covers one mode byte, two 16-bit bounds and 34 16-bit levels in little-endian order |
| `0xAE` | 36 bytes. Timestamp, raw and used magnetic vectors, acceleration, duty, progress, orientation coverage and state |
| `0xAF` | 20 bytes. Static offsets, scales and quality |
| `0xB0` | 32 bytes. Motor vectors, validation errors and profile type |
| `CAL` / `CALSAFE` / `MCANCEL` | Calibrate while disabled, lock the drive for calibration, cancel or discard |
| `MTRAIN` / `MAPPLY` | Measure the motor contribution / accept a verified proposal |
| `MON` / `MOFF` | Enable or disable a saved correction |

The magnetic record `mag_cal/profile1` stores static and motor parameters with a checksum. The older v3 profile can be imported. In the export, `raw` is the measured field, `used` is the filter input and `static` is recalculated with the current static profile. Magnetic components are in µT and acceleration in mg.
