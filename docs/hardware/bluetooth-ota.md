# Bluetooth OTA review · Builds 47–57

**Scope** · The Python uploader, Nordic UART Service (NUS) handler, firmware transfer and recovery state machine, motor interlocks, boot record and slot selection code. This review covers the local source tree. The installed bootloader was left intact.

## Build 57 first installation

The [initial HEX](../../binaries/proxi-initial.hex) contains the bootloader, application A and a 40-byte v2 boot control record at `0x7C000`. The record includes the declared size, CRC32 and build number of A. The first subsequent backup therefore knows the length of the image. `scripts/check_release.py` decodes that HEX into temporary flash, exercises the firmware with a virtual link, checks a full A readback and stages the other linked binary for the B readback test. This is a simulator test. A real update always needs a higher build number.

The dashboard can open an Xbox or CHERRY pairing window over NUS with `PAIR:X` or `PAIR:K`. Neither command can request a bond deletion. Keep the hardware in a controlled environment. The stable public ID selects a robot and provides no authentication. See the [pairing procedure](xbox-controller-ble-hid.md).

## Build 56 device selection and reconnect

**Offline release candidate.** The previous hardware run used build 55 in slot A and build 54 in B. Build 56 was compiled and tested on the host. There is no physical reconnect or power measurement for build 56.

### Using the connection manager

Open **Bluetooth** under **Settings** in the live dashboard. The manager shares the telemetry client. Simulation and demo sessions keep radio controls disabled.

1. With no saved selection, automatic discovery follows the first Ozzy it sees. After a successful build 56 handshake the app remembers that board's eight-digit ID in the local Qt settings. Older firmware supports name discovery and its existing P12 handshake.
2. To pick a different board, click **Stop** during discovery or **Disconnect** on an active connection. Click **Scan**, choose by ID and signal strength, then click **Connect selected**. The manual list scans for four seconds. Closing the window keeps the session open.
3. **Reconnect** targets the saved ID. Clearing the automatic connection checkbox turns off startup and retry. A manual disconnect stays disconnected until a new connection request or the next launch. **Forget Proxi** removes only the local selection. Controller bonds and sensor profiles stay on the robot.
4. The panel separates discovery, GATT connection and subscription / ID confirmation. They describe the last successful attempt. Link parameters refresh every three seconds while the window is open in normal mode. Discovery signal strength is a snapshot.

A firmware update from 55 to 56 still uses the build 55 receiver. Once running build 56, use the displayed ID for a targeted status check. Replace the example ID, which belongs to the simulator.

```bash
.venv/bin/python tools/ota_upload.py --status --proxi-id 1234ABCD
```

The targeted updater stops scanning on a match and checks the ID over NUS before issuing OTA commands. Without a selector it retains the ten-second multi-device check. A specified `--address` overrides automatic discovery and cannot be combined with `--proxi-id`. The command-line tool does not silently inherit the GUI selection.

### Radio roles and public ID

The Mac is the central on the dashboard link. Proxi advertises as a peripheral and is simultaneously a central for the gamepad and keyboard. No Mac address is stored on the robot. A saved choice is local application state. It creates no Bluetooth bond or access control.

The board publicly broadcasts a fixed identifier derived from the CRC32 of both nRF52833 DEVICEID words. This intentionally allows tracking by nearby observers across power cycles and rotating radio addresses. The eight digits are a selector. ID collisions and impersonation are possible. Use OTA only on a trusted bench.

The 31-byte legacy advertising payload includes flags (3 bytes), service data (22 bytes including the NUS UUID and four little-endian ID bytes) and the complete Ozzy name (6 bytes). The old advertisement listed the SMP service while the application uses NUS. External scanners filtering only for the old SMP UUID must switch to the new service data. The Mac filters locally using the fresh advertised name and service data. It does not depend on a cached peripheral object.

The NCS 3.4.2 build retains `CONFIG_BT_PRIVACY=y` for the Xbox identity key exchange. See the [key distribution logic](https://github.com/nrfconnect/sdk-zephyr/blob/9133dab6b066f9d43a04aa6f645473f499d97522/subsys/bluetooth/host/smp.c#L62-L66). Forcing a static random address for legacy advertising while this feature is active can block parallel HID scans in this [Zephyr configuration](https://github.com/nrfconnect/sdk-zephyr/blob/9133dab6b066f9d43a04aa6f645473f499d97522/subsys/bluetooth/host/id.c#L720-L800).

On a tagged connection the dashboard checks `LINK?` before forwarding notifications or enabling commands. The response has the form `LINK:1,ID,interval_us,latency,timeout_10ms,ATT_MTU,mode`. N indicates active telemetry, S indicates disabled telemetry and P identifies the P12 probe. The client sends TELEON only when needed. Both endpoints must agree on the ID. A saved ID never falls back to another device with the same name. To connect to untagged older firmware, clear the local selection or use manual selection.

### Parameter review

| Parameter | Build 55 | Build 56 |
|---|---|---|
| Time scheduled before advertising resumes after a dashboard disconnect | 100 ms | 20 ms |
| Primary advertising interval | 20 ms | 20 ms |
| Dashboard scan after a live link ends | Polling every 100 ms plus 250 ms delay | Immediate on disconnect callback |
| Preferred telemetry interval | 30–50 ms | 15–30 ms |
| Preferred peripheral latency | 0 | 0 |
| Preferred link supervision timeout | 420 ms | 2 s |
| OTA maintenance request | 15 ms, 4 s supervision | Unchanged |
| ATT MTU ceiling and controller data length | 247 and 80 bytes | Unchanged |
| Xbox and CHERRY supervision requests | 600 ms | Unchanged |

The dashboard asks [Bleak](https://bleak.readthedocs.io/en/latest/api/client.html) to resolve only NUS. Passing the fresh discovery object avoids a second implicit scan. Failed attempts retain exponential backoff. The advertising restart and Mac retry delays can overlap. Their reductions cannot be added to predict wall time.

The preferred values follow [Apple's published accessory recommendations](https://developer.apple.com/library/archive/qa/qa1931/_index.html). The central controls the actual link. Zephyr retains its five-second first parameter update timer. The new preferred interval can help ongoing traffic. It cannot guarantee faster discovery. The longer supervision preference can delay detection of an abrupt radio loss if accepted. A clean disconnect is handled separately. Motion heartbeats and controller link settings are unchanged. A shorter interval can increase power consumption.

### Verification

Both linked 249,532-byte images passed layout checks with 324 bytes free at the end of each slot. All 157 Python tests and native host checks passed. Offline tests covered changing OS identifiers, a same-name decoy, ID mismatch, the P12 mode, disabled telemetry, English/German controls, persistence and forgetting the local selection. Simulated flash initialized with the saved A55/B54 code accepted B56 using a window of eight and 512-byte writes. The replay changed 60 application pages and used 480 batch writes. The complete readback matched the slot B binary (CRC32 `DA77C952`). Slot A and simulated settings were preserved.

For a future hardware comparison, report the time from the Mac's disconnect event to first valid telemetry separately from the time from OTA validation to VER. Record median, slowest run, failed attempts, both HID link states, negotiated parameters after five seconds and first-frame time. Build 55's three warm reconnects took 2.408, 3.428 and 8.818 s to dashboard readiness. Its single post-update validation-to-VER interval was 6.780 s.

## Build 55 boot time and image verification

**17 December 2026.** The Mac installed build 55 in slot A over Bluetooth. Build 54 stayed in B. All 1,114 blocks were acknowledged on the first attempt. The drive remained stationary. Following reboot the board reported both HID bonds, matching IR calibration and magnetic calibration data, zero faults and an idle updater. The host did not change the bootloader.

### What gets verified

1. The uploader sends the byte length and IEEE CRC32 of the entire application binary in INIT. The receiver checks the CRC16 of each padded 224-byte block. Up to eight blocks were outstanding. The 512-byte setting controls flash programming, independently of BLE packet size.
2. Before staging or activating a build, the receiver reads the target slot from flash in 256-byte chunks. It includes every byte up to the exact image length, even on pages skipped during programming. The final CRC excludes transfer padding and unused slot space. The receiver checks that the target is inactive and validates the stack and reset vectors.
3. On a CRC mismatch the firmware returns the expected and measured CRC32 to the Mac and refuses activation. On success it sends a short acknowledgement. CRCs detect corruption. Sender authentication and firmware signatures are separate protections and are absent here.
4. For this run a separate Bluetooth readback of active A took 6.676 s. The Mac compared all 249,380 bytes with the original file and computed SHA-256 on both copies. This extra check is outside the normal upload and the timing table.

| Check | Local binary | Readback |
|---|---|---|
| Bytes | 249,380 | 249,380 |
| CRC32 | `98CF4417` | `98CF4417` |
| SHA-256 | `f630783a00e11609ba22acc5862f6ceb3fbed72c184c406d0536b9dc88d1fb55` | `f630783a00e11609ba22acc5862f6ceb3fbed72c184c406d0536b9dc88d1fb55` |

A regression test preloads incorrect bytes in the inactive virtual slot and sends the same data with valid per-block CRCs. The page comparison skips all application writes. A bit error at the end of the first page or the final byte of a partial page still blocks activation or staging and returns both CRCs. No deliberate corruption was introduced on the robot.

### Time measured by Proxi

Run `.venv/bin/python tools/ota_upload.py --status` with the dashboard disconnected. The **Input devices** tab also shows time to readiness, advertising and first connection. The NUS command `BOOT?` returns `BOOT:1,24,55,261,3762,5749,5869` on this boot. The six fields are elapsed milliseconds. Each records the first occurrence since application entry. A value of -1 indicates a pending event. Readings were stable across later connections.

| First event | Time from application entry |
|---|---:|
| Entry to main | 24 ms |
| BLE advertising started locally | 55 ms |
| Application startup confirmed | **261 ms** |
| Dashboard BLE link established | 3,762 ms |
| NUS notifications enabled | 5,749 ms |
| VER request received | 5,869 ms |

An early reset hook starts TIMER3 before kernel initialization. At main entry, the firmware transfers the offset to Zephyr uptime and releases TIMER3 for the IR probe. The timer configuration follows the [Nordic TIMER specification](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/timer.html). This interval excludes the previous image's 500 ms pre-reset delay and the existing bootloader. The 261 ms marker means the application confirmed startup. Sensor acquisition and neutral input checks can still be in progress. The link measurements describe the Mac's telemetry session, independent of the Xbox or keyboard.

### Update comparison

One hardware run per build with 512-byte writes, eight outstanding blocks and no transfer recovery. Times begin at INIT after the initial connection. Discovery means the first matching result observed by the Mac. VER means the first reply reporting the new build. The separate backup and verification reads are excluded.

| Phase | Build 53 | Build 54 | Build 55 |
|---|---:|---:|---:|
| Target | A | B | A |
| Changed pages out of 61 | 1 | 4 | 60 |
| Preparation | 0.330 s | 0.688 s | 0.362 s |
| Data including flash | 3.690 s | 5.189 s | 19.513 s |
| Final checks | 0.495 s | 0.495 s | 0.495 s |
| **INIT through validation** | **4.515 s** | **6.372 s** | **20.370 s** |
| Validation to discovery | 7.908 s | 4.560 s | 4.552 s |
| Discovery to VER | 1.377 s | 2.236 s | 2.228 s |
| **Validation to VER** | **9.285 s** | **6.796 s** | **6.780 s** |
| **INIT to VER** | **13.800 s** | **13.168 s** | **27.150 s** |

The 15 ms improvement after validation relative to build 54 is too small to establish a speedup. The previous builds lack on-device timestamps. This run's large change in upload time coincides with 60 changed pages relative to build 53 in A. The image grew by only eight bytes. The virtual replay using the previous slot contents required 60 application page erases and 480 batch writes. The physical transfer rate including flash work was 12.48 KiB/s.

### Reconnecting the dashboard

Build 55 places the complete device name in the primary advertisement and requests a 20 ms advertising interval. The change follows [Apple's advertising guidance](https://developer.apple.com/library/archive/qa/qa1931/_index.html) and avoids waiting for the name in a [scan response](https://bleak.readthedocs.io/en/latest/api/scanner.html). A higher advertising rate can increase power use between connections. The build 55 dashboard started a fresh scan 250 ms after detecting a disconnect, accepted an Ozzy match immediately and passed the discovered device directly to the client. A failed attempt uses increasing delays up to two seconds. The OTA tool retains its separate target selection checks.

A cached peripheral stalled during an initial experiment. The Mac returned different identifiers on later discoveries. One exploratory scan also timed out after ten seconds. These observations led to the fresh scan on each automatic attempt. The final dashboard BLE receiver was tested on the running board by dropping the Mac link three times. Each reconnected on the first attempt and returned the same boot report. No drive commands were sent. The initial row starts with discovery. The other rows start at the dashboard's disconnect event and include the retry delay. Scan duration is part of each interval. A telemetry frame can arrive before the dashboard finishes the subscription handshake.

| Trial | Scan duration | Dashboard ready | First frame | VER reply |
|---|---:|---:|---:|---:|
| Initial connection | 0.144 s | 2.497 s | 2.288 s | 2.617 s |
| Reconnect 1 | 6.285 s | 8.818 s | 8.639 s | 8.938 s |
| Reconnect 2 | 1.880 s | 3.428 s | 3.310 s | 3.488 s |
| Reconnect 3 | 0.054 s | 2.408 s | 2.198 s | 2.472 s |

Discovery varied from 54 ms to 6.285 s across the three reconnects. The small sample supports a working retry path, with substantial variability in discovery time. The median time to dashboard readiness was 3.428 s. These warm reconnects measure a different path from the update and reboot above.

## Build 54 startup and reconnect measurement

**17 December 2026.** The Mac updated slot B over Bluetooth. After that update Proxi ran build 54 in B and retained build 53 in A. The 249,372-byte readback matched the complete image (CRC32 2143891B). Both HID bonds, the IR curve checksum and the compass and motor field parameters were preserved. Both sensor streams were fresh, the motor commands were zero and the fault count was zero.

### Startup change

The previous normal startup blocked initialization for seven seconds to scroll the full version and paused the main loop for another second after showing the checkmark. The latter pause happened after Bluetooth advertising began. Build 54 removes both blocking waits. During an idle boot the checkmark is shown for about 300 ms, then the short build number scrolls in the background. The version and slot remain available over UART and the BLE VER command. Connection and pairing indicators have priority.

The bootloader, fallback warning, startup sound, IR bias sampling, compass warmup and neutral input interlocks remain in place. Bluetooth and automatic gamepad reconnection can begin earlier. Wait for fresh readings before requesting navigation.

### Physical timing comparison

Each run used a window of eight, up to 512 bytes per flash write, 1,114 BLE blocks and the same image length. Timings start at INIT and exclude device discovery before the transfer, one-time preparation of the previous destination and the separate backup after reboot.

| Phase | Build 52 | Build 53 | Build 54 |
|---|---:|---:|---:|
| Target | B | A | B |
| Changed application pages | 61 | 1 | 4 |
| Preparation | 0.360 s | 0.330 s | 0.688 s |
| Data including flash | 18.329 s | 3.690 s | 5.189 s |
| Final checks | 0.510 s | 0.495 s | 0.495 s |
| **Through validation** | **19.20 s** | **4.51 s** | **6.37 s** |
| Validation to first discovery on the Mac | 8.11 s | 7.91 s | 4.56 s |
| Discovery to version reply | 1.58 s | 1.38 s | 2.24 s |
| **Validation to version reply** | **9.69 s** | **9.29 s** | **6.80 s** |
| **INIT to new version reply** | **28.89 s** | **13.80 s** | **13.17 s** |

The interval from validation through reconnect fell by 2.49 seconds (26.8%) compared with build 53. The data and validation phase took 1.86 seconds longer overall. End-to-end time decreased by 0.63 seconds (4.6%). Each figure reflects a single hardware run. Radio scheduling, scan timing and the Mac's reconnection latency contribute to the interval. These measurements do not directly time the CPU reset or the moment the controller can drive.

Pages 1, 4, 5 and 6 changed relative to the build 52 contents of B. The virtual receiver replay used four page erases and 32 write batches. All 1,114 blocks were acknowledged without recovery on the robot. The additional Bluetooth readback took 6.69 seconds.

### Verification

Both linked binaries passed the vector and layout checks. All 146 Python tests and the native firmware checks passed. Three early-start simulation tests exercise a version query at 100 ms of virtual time, a held stick during reconnect and a turn request before fresh IR data. A real device can take longer. The hardware remained stationary during the test.

## Build 53 small-update measurement

**17 December 2026.** Proxi started on build 52 in B. It then ran build 53 in A and retained build 52 in B. The only visible change is the wink on the Xbox B button. The right eye is now a horizontal two-pixel line. The board B button remains the emergency stop. Steering and motor parameters are unchanged.

### Measurement design

A still held build 51, which used the old linker layout. To measure a small change on top of the stable layout, the Mac first staged the archived slot A build 52 image without activation. It then started an independent full transfer of the release build 53 to A on the same connection. Only the second transfer requested a restart. Both used eight outstanding blocks, 224 payload bytes per packet and a maximum flash write of 512 bytes.

| Phase | Prior installation of 52 in B | One-time preparation of A with 52 | Installation of 53 in A |
|---|---:|---:|---:|
| Starting image in destination | 50 | 51 | 52 |
| Image bytes | 249,372 | 249,372 | 249,372 |
| Packets acknowledged | 1,114 | 1,114 | 1,114 |
| INIT | 0.360 s | 0.419 s | 0.330 s |
| Data including flash | 18.329 s | 18.073 s | 3.690 s |
| Net payload | 13.29 KiB/s | 13.47 KiB/s | 66.00 KiB/s |
| Final checks | 0.510 s | 0.135 s | 0.495 s |
| **INIT through positive response** | **19.20 s** | **18.63 s** | **4.51 s** |
| **INIT through the first new version reply** | **28.89 s** | No reboot | **13.80 s** |
| Changed application pages | 61 | 61 | 1 |

Through validation the small update saved 14.68 seconds (76.5%) compared with the previous full installation. The time through the first version reply fell by 15.09 seconds (52.2%). From the start of the one-time preparation to the build 53 version response, the two transfers together took 34.44 seconds including a 2.01-second check between transfers. Initial discovery and the separate post-boot backup are excluded. Both slots now have the stable layout, so a future small change can be measured directly against the contents of the destination slot.

### What changed on flash

A byte comparison of the two slot A images found four changed bytes. Offsets 256 and 277 identify the release. Offsets 1,640 and 1,641 encode the wink. All four are on the first 4 KiB application page. The virtual receiver replay, initialized with the saved slot images, counted one application-page erase and eight flash writes for the small update. A full rewrite used 61 erases and 488 writes. Boot control and checkpoint operations are separate.

Physical transfers still sent both complete images. The 61 page-boundary acknowledgement intervals totalled 15.05 seconds during preparation and 0.75 seconds during the small update. These intervals include radio scheduling and other firmware activity. The physical receiver does not expose a page counter. Larger changes and different link conditions can give different results.

### Verification

Both transfers completed without negative acknowledgements or recovery. The robot reported A 53, B 52 and an idle updater. The full Bluetooth readback took 6.99 seconds and matched the released slot A image byte for byte (CRC32 8AE8A525). The robot reported both stored bonds, the original IR table checksum, unchanged compass and motor field parameters, one boot and zero faults. No motion was commanded.

The 143 Python tests and native firmware checks passed. Both NCS slot images passed the nine-anchor layout audit and the virtual uploader tests. The device was checked at rest. The LED pattern was verified in the linked image.

## Build 52 stable flash layout

**Hardware result, 17 December 2026.** Build 51 in A installed build 52 in B over Bluetooth. The robot booted B and reported A 51 and B 52. The 249,372-byte readback matched the release binary, CRC32 BBC6DDEF. Both saved HID bonds, the IR curve checksum, compass and motor field parameters were preserved. The device reported zero faults and the motors stayed off during verification.

| Measured phase | Upgrade to 51 | Upgrade to 52 |
|---|---:|---:|
| Receiver / slot written | 50 / A | 51 / B |
| Flash write limit | 256 bytes | 512 bytes |
| Maximum outstanding BLE packets | 8 | 8 |
| Image bytes | 249,292 | 249,372 |
| Blocks confirmed | 1,113 | 1,114 |
| Preparation | 0.54 s | 0.36 s |
| Data and flash | 25.86 s | 18.33 s |
| Payload rate | 9.41 KiB/s | 13.29 KiB/s |
| Final validation | 0.51 s | 0.51 s |
| **INIT through validation** | **26.91 s** | **19.20 s** |
| **INIT through first version reply** | **36.06 s** | **28.89 s** |

The completed update was 7.71 seconds shorter through validation (28.7%). Discovery, initial checks and separate readback are outside the measured interval. The first readback scan found no device. A second scan succeeded and the backup took 6.84 seconds. Neither upload needed any recovery. The 512-byte setting was requested only for this transfer. The default stays at 256 bytes.

This was the first migration to the new layout. Every page differed from the previous B image. The time difference cannot be attributed to skipping flash pages. The earlier 512-byte staging tests averaged 18.29 seconds for the data phase, close to the observed 18.33 seconds. At that point slot A still contained the original layout. Its migration is documented in the build 53 results.

### Keeping later changes local

The two 244 KiB slots still start at 0x02000 and 0x3F000. The bootloader and all storage partitions retain their addresses. The NCS build generates a linker script in the build directory using the Cortex-M template from the installed SDK. It retains the platform's vector handling, device iteration order and RAM sections. No SDK files are edited.

- The first 4 KiB page contains the original 256-byte vector area, a fixed 32-byte release record, sound, dance and display constants, and fixed math tables. The release record is shared by the startup text, version response and reset diagnostics. It has a four-byte build tag and a 28-byte marker field.
- Individual sound phrases use only their actual segments and a terminator. All 68,377 compared frames matched the previous frequency, duty and duration across the complete volume range.
- The controller, OTA, main loop, command, sensor, drive and output functions use slot-relative starting offsets. Small increases consume the gap before the next group. A larger section can push later entries forward. Remaining function and constant sections sort by alignment and name. The complete application still has to fit in the slot.
- The first page retains 168 bytes of internal padding. The current slot has another 484 bytes free at its end. These amounts belong to different regions. The release build uses 107,336 bytes of RAM, unchanged from build 51.

### Controlled same-slot experiments

The following counts come from linked slot B files and replay through the virtual receiver. The comparison used 512-byte writes, eight outstanding packets and byte-for-byte reconstruction. No experimental binary was installed on the physical robot.

| Edit | Old layout, changed pages | New layout, changed pages |
|---|---:|---:|
| Increment only the two-digit build number | 2 | 1 |
| Add one condition in controller mapping and increment the build number | 61 | 3 |
| Rebuild unchanged sources in a separate directory | — | 0 |

For the controller test, two isolated source copies received the same extra clamp after calculating the stick commands in hid_parser.c. The new layout changed 1,564 bytes in pages 1, 3 and 4, requiring 24 flash writes. The earlier layout changed 195,563 bytes in 61 pages and required 487 writes. These copies were used only to test growth. The release preserves the existing control mapping. A build-number-only change touched bytes at offsets 256 and 277. Other code, library, toolchain or LTO changes may affect more pages. The current uploader always transmits the complete file.

### Reproduce the layout audit

Use the standard NCS build script. Its image checks verify the slot addresses, the reset and interrupt vectors and the release record. The separate audit checks the placement of every anchor in A and B. Use the optional version pair check with two otherwise identical same-slot builds. Keep the two binary copies outside the build tree and restore the intended release version before packaging.

~~~
./imu_orientation/firmware/build_ncs.sh
.venv/bin/python tests/check_link_layout.py
.venv/bin/python tests/check_link_layout.py --version-pair previous-B.bin next-B.bin
.venv/bin/python tests/check_flash_batches.py --previous previous-B.bin --image next-B.bin
~~~

If an anchor moves, check the map and layout audit before deliberately rebalancing the offsets in imu_orientation/firmware/linker/text.ld. The application-specific layout is enabled by the NCS build script. Old images remain compatible with the original bootloader and the OTA packet format.

## Build 51 hardware results

**Installation and state on 17 December 2026.** The Mac installed build 51 in slot A using eight outstanding BLE blocks. The build 50 receiver used 256-byte flash writes. Preparation through activation acknowledgement took 26.91 s, including 25.86 s for the 249,292-byte data phase. The first new version response arrived after 36.06 s. Readback over Bluetooth matched all bytes of the released slot A image (CRC32 F2CBFCD1). Both stored HID bonds, the IR checksum and magnetic calibration parameters matched preflight.

The only planned reboot was the activation of build 51. The four subsequent writes to slot B were staged without activation. At the end A remained active and B held the verified build 50 image (CRC32 7CBC6F85). The pending checkpoint was complete at 1,113 blocks in OTA state 4. At that point B was excluded from automatic boot fallback. The build 52 installation subsequently replaced the staged image and restored B to service. No activation, abort or drive command followed the tests. Keep the saved slot images. For a future new upload, first inspect the pending session and choose whether to discard the checkpoint. Discarding it cannot restore fallback by itself.

### Controlled comparison

The test order was 384, 512, 512, 384 bytes per flash write. The target files alternated between the released B images for build 51 and build 50. Both sizes therefore saw each target exactly once, with the opposite image as the starting point. Each transfer touched all 61 pages and used 1,113 BLE packets with an eight-block window. The board checked the reset vector and CRC32 before acknowledging each staged image. Boot count remained one and the fault count remained zero. No negative acknowledgement or transfer recovery occurred.

| Run | Batch | Target in B | Data including flash | INIT to verified staging |
|---|---:|---|---:|---:|
| 1 | 384 bytes | 51 | 20.700 s | 21.225 s |
| 2 | 512 bytes | 50 | 18.195 s | 18.690 s |
| 3 | 512 bytes | 51 | 18.390 s | 18.882 s |
| 4 | 384 bytes | 50 | 20.715 s | 21.195 s |

| Batch | Mean data time | Mean staging time | Pooled payload rate | Median page-completion acknowledgement gap |
|---|---:|---:|---:|---:|
| 384 bytes | 20.71 s | 21.21 s | 11.75 KiB/s | 282.98 ms |
| 512 bytes | 18.29 s | 18.79 s | 13.31 KiB/s | 238.01 ms |

The 512-byte setting saved 2.42 seconds per staged image (11.4%). About 2.44 s of the data-phase difference coincided with the 61 page-completion acknowledgements. These times include radio scheduling and other firmware work. They do not measure raw programming time alone. Two runs per size cannot establish reliability under every load. Neither Xbox nor CHERRY was actively driving. The default remains 256 bytes.

### Comparing the bytes of slot B

The comparison uses identical link addresses and pads the old tail with erased bytes. Between builds 50 and 51, 51,691 out of 249,292 bytes match at the same address (20.74%). Of 974 aligned chunks of up to 256 bytes, 34 match in place, another 395 match at a different offset and 545 have no complete match. Many ranges moved by 96 bytes. Hashing only at fixed offsets could skip 8,704 bytes (3.49%) before accounting for hash exchange. The running firmware already compares whole pages byte for byte.

Both directions require changing a zero bit to one on every page. The [Nordic NVMC specification](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/nvmc.html) explains why that requires page erasure. After an erase the receiver must recreate the unchanged data too. No page could be skipped for either transition.

An **offline model** reconstructs each target page in RAM using literal runs and references to existing spans of at least 16 bytes within the same page. It uses two-byte literal lengths, four-byte copy instructions and a 40-byte page header including the original SHA-256, target CRC32, page index and stream size. Literal pages fall back to ordinary transfer. Every reconstructed page was checked byte for byte. The build 50 to 51 example uses 35,421 of 249,292 bytes (85.79% reduction, 190 payload packets). The reverse uses 35,368 of 249,180 bytes. This model excludes protocol negotiation and recovery traffic. It is not implemented in the installed receiver. The physical tests used complete images.

The most promising way to reduce erasure is to stabilize linker placement across builds. A future delta protocol should check the old page before using any copy reference, validate the reconstructed page before erasing and request the entire page on a base mismatch. Keep full-image validation. The current 512-byte runs spent about 15.64 of 18.29 seconds between the acknowledgement before a page boundary and the one completing it, so a payload reduction cannot be translated directly into the same percentage of time saved.

Reproduce the model with the two released slot B binaries.

~~~
python3 tests/check_ota_delta.py old/slot-B.bin new/slot-B.bin
~~~

## Build 51 flash batches and deferred activation

**Status** · Build 51 passed offline tests and was installed in slot A. The hardware measurements above supersede the pre-installation estimates.

### What changes

The sender keeps its eight-block BLE window and 224-byte payload. The receiver assembles a 4 KiB page before applying the selected write size. The default stays at 256 bytes. For a fresh transfer with a compatible receiver, the Mac can request 384 or 512 bytes via the optional two-byte little-endian extension to INIT. A regular upload still requests activation. The write size is independent of the decision to activate.

The receiver advertises its largest supported batch as WB and deferred activation as STAGE. The host checks both before starting an update. A missing capability rejects the requested option. The receiver rejects other batch sizes and only allows larger batches with Nordic radio synchronization. The experimental choice is never persisted. Every explicit resume uses 256 bytes, including after a radio failure or power loss.

### Offline comparison

The simulated destination initially contained the previous 248,820-byte build 48 B image. Each run staged the same 249,180-byte build 50 B image with its original CRC32 7CBC6F85. All three profiles replaced 61 pages and verified the image without requesting a reboot.

| Maximum bytes per write | Write calls | Explicit waits for erase and programming | Reduction from default | Word programming budget per full batch |
|---:|---:|---:|---:|---:|
| 256 | 974 | 5.785 s | — | 2.72 ms |
| 384 | 669 | 4.260 s | 1.525 s | 4.08 ms |
| 512 | 487 | 3.350 s | 2.435 s | 5.44 ms |

The timer totals count 15 ms per page erase and 5 ms per nonempty write. The last column uses the [Nordic nRF52833 NVMC electrical specification](https://docs.nordicsemi.com/r/bundle/ps_nrf52833/page/nvmc.html), 42.5 microseconds maximum per 32-bit word with HFXO. It excludes CPU, flash-driver and radio scheduling costs. The installed Zephyr driver, drivers/flash/soc_flash_nrf.c under NCS 3.4.2, requests a 7.5 ms write slot. A nominal time below that slot cannot guarantee an on-time Bluetooth event.

A 512-byte batch halves the write-call count for this image. The virtual clock does not model real NVMC programming or BLE latency. The measured 35.47 s installation of build 50 is a historical reference. A new total update time cannot be inferred by deducting the 2.435 s difference from that run. Start a supervised hardware trial at 384 bytes before evaluating 512. The larger sizes are experimental and may still cause timing faults.

### Run offline without a board

After building both images, run the following command at the repository root. It uses a temporary virtual flash file and the real OTA implementation. It never opens Bluetooth or USB. The default uses the freshly built slot B application and a zero-filled destination. The optional paths allow a repeatable comparison using a matched pair of slot B binaries.

~~~
.venv/bin/python tests/check_flash_batches.py
.venv/bin/python tests/check_flash_batches.py --image next-B.bin --previous previous-B.bin
~~~

### Stage a future upgrade with a build 51 receiver

**Staging replaces the inactive slot and removes the old fallback in that slot.** Keep a copy of the previous image if required. The running image stays selected and the motor interlock is released after verification, with the outputs off. A hardware fault can still reset the board.

Only after installing a compatible receiver, use a newer image linked for the inactive slot. The following example assumes B is active. The first command is read-only. The second writes flash and leaves the new image pending.

~~~
.venv/bin/python tools/ota_upload.py --status
.venv/bin/python tools/ota_upload.py next-A.bin --window 8 --flash-batch 384 --stage-only
~~~

The STAGE command checks the reset vector and CRC32 before returning a distinct acknowledgement. It does not mark the new slot bootable or switch the boot record. A power cycle between staging and activation therefore retains the old application. The Mac also verifies that the complete matching image is pending in state 4.

To **keep staging** after an interruption, supply the original file, use the positive block number reported by the uploader with --resume, retain --stage-only and omit --flash-batch. To **activate later**, use the same file with --resume and omit --stage-only. The receiver will recheck the complete image and restart. A fully staged image does not need another data transfer. The --abort command discards the pending checkpoint and cannot restore a previous image overwritten during staging.

### Test coverage

The suite exercised both linked images, CRC and reset-vector rejection, reconnect and cold recovery, refusal of invalid batch sizes before flash changes, recovery with 256-byte writes, deferred activation and no silent switch from staging to reboot. The legacy build 50 simulator rejected both unsupported requests without any flash operations. Full-image readback on the virtual device matched the source. 143 Python tests and the native firmware checks passed.

## Build 50 update and two-axis control

**17 December 2026.** The Mac installed build 50 over Bluetooth in slot B. Slot A contains the repaired build 49 receiver. The two completed runs both used a maximum of eight outstanding blocks, 224 payload bytes per block and 61 destination pages. Both confirmed all 1,113 blocks in order without a negative acknowledgement or a recovery during the measured run.

| Phase | Upgrade to 49 | Upgrade to 50 |
|---|---:|---:|
| Receiving firmware | 48 | 49 with 256-byte writes |
| Destination slot | A | B |
| Image bytes | 249,100 | 249,180 |
| Preparation | 11.160 s | 0.330 s |
| Data phase including page work | 20.025 s | 34.545 s |
| Final validation | 0.510 s | 0.600 s |
| **INIT through positive validation** | **31.695 s** | **35.475 s** |
| Net payload during the data phase | 12.15 KiB/s | 7.04 KiB/s |
| **INIT through first version reply after reboot** | **41.790 s** | **44.790 s** |
| Separate post-boot readback | 6.780 s | 6.720 s |
| Median acknowledgement gap at page completion | 263.62 ms | 494.34 ms |

The successful update took 3.78 seconds longer through validation (+11.9%) and 3.00 seconds longer through reconnection. Preparation became shorter because erasure moved into the data phase. The 61 page-completion intervals totalled 29.86 seconds during the second transfer. These timings include radio scheduling and acknowledgements. They do not measure raw flash latency in isolation. One run per configuration cannot separate all sources of timing variation.

### Interrupted attempts and recovery

The comparison excludes discovery, preflight checks, five failed attempts with the first build 50 image and the intervening repair. The original build 49 receiver restarted after blocks 146, 164, 201, 201 and 255. The recoverable checkpoint was block 128. The retained fault record from the last reset located a timing assertion in Zephyr's BLE peripheral event preparation while a page was only partly programmed. The page contained a matching prefix of 3,160 bytes. Waiting between pages alone did not resolve it.

After backup and verification, the receiver in A was repaired once over USB. Its build number remains 49. The repair caps each driver write at 256 bytes with a 5 ms pause between writes and a 15 ms pause after each required erase in the radio-synchronized configuration. The radio assertion remains enabled. Page comparison, readback, checkpoint records, CRC and motor interlocks remain active. The bootloader and previous checkpoint were checked after the repair.

The final build 50 includes the same write cap and the new stick controls. It has a different checksum from the interrupted image, so the Mac started a new transfer from the first block. Replaying the saved partial B image in the simulator showed that all 61 pages required replacement. The successful run used Bluetooth only for slot B. The complete readback matched the released image byte for byte (CRC32 7CBC6F85). Both bonds and the IR, compass and motor field profiles were preserved. The next update target is A.

### Controller checks

Both sticks can turn left or right, move forward or backward, or combine axes for diagonal steering. Each axis uses a 10% dead zone. Left-stick input takes priority per axis and active triggers have turn priority. The virtual tests covered both sticks, dead zone, diagonal movement, trigger priority, navigation takeover and emergency stop. All 139 Python tests and the native checks passed. The real robot stayed stationary throughout the update. A mechanical test of stick steering remains open.

## Build 49 flash writes and measured upgrade

The robot started on build 48 in slot B. The Mac used eight outstanding blocks to install build 49 into slot A on 17 December 2026. **Build 48 performed the flash writes.** The receiver described in this historical section was subsequently repaired before the successful build 50 update.

| Measurement | Result |
|---|---:|
| Image size | 249,100 bytes |
| Blocks confirmed | 1,113 |
| Negative acknowledgements or recovery events | 0 |
| Initialization including target erase | 11.160 s |
| Data transfer including page programming | 20.025 s |
| Net application throughput during transfer | 12.15 KiB/s |
| Final validation | 0.510 s |
| INIT to positive validation response | **31.695 s** |
| INIT to first new version response, including BLE reconnect | **41.790 s** |
| Separate post-boot backup and verification | 6.780 s |
| Image CRC32 | 293CC297 |

Initial discovery and preflight checks precede INIT. The Mac already had verified copies of both previous slot images. The separate post-boot readback matched the complete slot A image byte for byte. The device reported build 48 in B, both stored HID bonds and the same sensor profiles. No drive commands were issued.

The previous two-block installation took 55.02 seconds from preparation through validation. This installation took 42.4% less time. These two runs used different receiver builds and connection conditions. This comparison alone cannot isolate the effect of the window size.

### Where the transfer waited

The median gap between acknowledgements was 263.62 ms at the 61 page boundaries including the final partial page, versus 2.02 ms for the other 1,052 blocks. The 61 long intervals account for 17.079 seconds of the 20.025-second data phase. The measured intervals include scheduling, BLE traffic, checkpoint writes and application delays. They cannot directly measure physical programming time.

### Original build 49 receiver before repair

- Read the destination page after the replacement page arrives. Skip identical pages, skip erasure for blank pages and leave a blank tail on the last page. Verify every changed page before advancing the checkpoint.
- With the Nordic radio-synchronized driver enabled, pass up to one page per write to the driver. Its radio scheduler divides the work into time slots. Keep short pauses after erasing and writing. Builds without this synchronization retain smaller writes and longer pauses.
- Append checksummed checkpoint records in the existing 4 KiB page. A damaged trailing record can be skipped while retaining a previous intact checkpoint. The updater still verifies the complete image CRC and reset vector before switching slots.

A replay of the same image against the previous slot A contents changed all 61 pages. The virtual robot counted 61 image write calls with build 49, down from 974 calculated for build 48. Application-requested flash sleeps fell from 9.445 s to 0.244 s, excluding the unchanged 0.5 s reboot delay. Checkpoint-page erases fell from 12 to 2. The simulator does not model actual flash latency or radio contention. The full-page write experiment caused resets on hardware and was retired. See the build 50 comparison above.

The test suite passed 137 Python tests and native firmware checks. Specific tests cover unchanged and erased pages, stale padding, an erase failure, a corrupt page tail, a failed checkpoint write and recovery from a torn final record.

## Transfer speed in Build 48

Each upload uses the capabilities of the application **currently running on the robot**. The first transfer to build 48 still runs on the previous receiver. The Mac accepts ordered acknowledgements into a bounded queue. After the first burst it sends a replacement block for each accepted response. All uploads retain the 224-byte payload, block CRC16, full image CRC32, inactive slot checks and final validation.

| Receiver | Maximum pending writes during upload | Pending backup requests |
|---|---:|---:|
| Build 46 or earlier, unknown receivers without a window | 1 | 1 |
| Build 47 | 2 | 1 |
| Builds 48–57 advertising WIN:8 | 8 | 4 |

Build 48 queues eight packets plus one extra slot for status. A disconnect discards queued messages. The Mac requests the actual acknowledged block number if a write goes unanswered or a sequence error occurs. A matching slot, size, CRC, byte count and valid progress range allow a return to the single-block protocol. A mismatch stops the upload before validation. Backup requests can re-read a missed block. A complete radio disconnect still requires an explicit resume.

For the Mac connection only, build 48 requests a 15 ms interval on the first upload, backup or benchmark request. The central determines the resulting interval. The requested parameters follow [Apple's BLE connection parameter guidance](https://developer.apple.com/library/archive/qa/qa1931/_index.html). The existing controller links and 80-byte radio data length setting remain unchanged.

### Reproduce a link test

Park Proxi, keep the controls neutral and close other dashboard connections. The benchmark does not initialize an update, erase flash or switch slots. Build 47 returns status for 230-byte requests padded with zeros. Build 48 verifies a numbered test packet and returns its CRC. Rates use 224 bytes of equivalent payload per request. There is no page programming or reboot in these figures.

~~~
.venv/bin/python tools/ota_upload.py --benchmark 128 --window 1
.venv/bin/python tools/ota_upload.py --benchmark 128 --window 2
# With build 48 running, compare larger windows under the same conditions.
.venv/bin/python tools/ota_upload.py --benchmark 128 --window 4
.venv/bin/python tools/ota_upload.py --benchmark 128 --window 8
~~~

### Build 47 link measurements

On the Mac and Proxi, each row combines two sets of 96 padded requests. The run order was 1, 2, 2, 1. Normal telemetry remained enabled. The BLE interface reported a maximum write size of 244 bytes. OTA stayed idle and both motor commands stayed zero.

| In flight | First run | Second run | Combined time | Equivalent payload rate |
|---|---:|---:|---:|---:|
| 1 | 11.506 s | 11.430 s | 22.936 s | 1.83 KiB/s |
| 2 | 3.600 s | 4.560 s | 8.160 s | 5.15 KiB/s |

The rate ratio was 2.81 in this comparison. A separate 64-packet CLI run at window 2 returned 4.44 KiB/s. Compare these link tests with each other. The 3.0 KiB/s firmware measurement below included page programming and had different radio conditions. The virtual robot verifies both linked images, queue bounds, disconnects, CRC errors, lost replies, mismatched manifests, readback and resumption. Its in-process throughput cannot predict physical radio throughput.

## Findings that remain open

| Priority | Finding and consequence | Recommended next change |
|---|---|---|
| High | The NUS update path does not authenticate the sender or verify a manufacturer signature. The Xbox bond protects a different connection. A CRC can detect transmission errors but cannot establish who supplied an image. | Use the updater only in a controlled environment. Require an authorized maintenance session and signed images checked by a trusted bootloader before broader use. |
| High | The boot record occupies one erase page at 0x7C000. A power cut between erase and write can lose both slot descriptions. The bootloader source can fall back to vector checks when neither image has a usable CRC. | Use redundant, generation-numbered boot records with an atomic commit and a validated recovery image. This requires a coordinated bootloader and flash-layout migration. |
| Medium | When both slots pass CRC validation, the bootloader source prefers the higher build number and prefers A on a tie. A completed transfer can boot a different slot. A higher-numbered image can be selected again after fallback. | Assign increasing build numbers. Verify the running build after each restart. Persist failed trial boots and explicitly select the last confirmed image. |
| Medium | The checkpoint journal occupies one page. Losing all its records or the first record can require a clean transfer. A radio failure still requires explicit recovery. | Keep the matching binary until verification. Check device status before resuming. |
| Medium | The updater identifies candidates by name, service and slot. These properties are insufficient to establish device identity. A backup contains only the running application, not the bootloader, inactive image, bonds or calibration pages. | Check the selected robot in a controlled location. Keep a separate copy of the previous inactive image when it matters. |

## Changes made in Build 47

- A valid update or backup parks the drive before touching flash. The motor driver blocks rearming, the application cancels active motion and the HID handlers ignore drive reports. The gamepad and keyboard can stay powered. Status queries leave dances and measurement sessions alone. A completed update restarts the board, so live connections briefly drop.
- Link loss during a transfer leaves the drive locked. Resuming requires the same target, length, CRC and version. An abort or failure leaves the motors off. A held key cannot replay motion on exit. Release the controls before issuing a new command.
- Each 224-byte block uses CRC16. The host waits for the matching acknowledgement without an additional 30 ms delay. The original Build 47 uploader kept one block outstanding. Firmware still yields during erase and flash programming. A repeated final block can be acknowledged without writing twice.
- The firmware checks every written page, reports checkpoint write failures and validates the whole image CRC32 and reset vector before switching slots. A 128-block checkpoint covers exactly seven 4 KiB pages.
- The Mac checks for one matching device, the service, the inactive slot, the reset vector and support for 230-byte writes. It distinguishes flash, size and state errors, checks backup block lengths and stores raw application backups as binary files. The status command reads the running version and both slot versions.

## Operating procedure

1. Park Proxi, release controls, finish calibration, use a stable power source and close the dashboard. Build 46 and older require disconnected controllers for their update. The firmware already running handles the transfer.
2. Run the status command. For an active A, select the B binary. For an active B, select A. The combined HEX is for first installation only. Use a newer build number.
3. Run the uploader. The default CLI backs up the running application first. Allow the device to erase, receive, validate and reboot. Keep power connected. Confirm the new version and the running slot with the status command.
4. If interrupted, reconnect and check status. State 4 means suspended or staged. For intentional staging, keep --stage-only during recovery to avoid requesting activation. Use the same binary and a positive resume block argument. The device supplies the actual checkpoint. If you choose to discard an interrupted transfer, use the abort command. It erases the checkpoint. The inactive image may be incomplete until a new transfer succeeds.

~~~
.venv/bin/python tools/ota_upload.py --status
# Only when A is active
.venv/bin/python tools/ota_upload.py imu_orientation/firmware/build/ncs/B/zephyr/zephyr.bin
# Recovery only, with the original file and a matching suspended session
.venv/bin/python tools/ota_upload.py imu_orientation/firmware/build/ncs/B/zephyr/zephyr.bin --resume 128
# Discard a suspended transfer only if intentionally starting over
.venv/bin/python tools/ota_upload.py --abort
~~~

## Evidence and limits

The host suites exercise the actual firmware state machine, including both slot addresses, corrupt blocks, dropped acknowledgements, mismatched resumes, simulated resets, sensor faults, controller activity, abort and flash errors. The virtual tests use simulated flash and radio timing. No physical power interruption was induced.

Build 47 source entry points include tools/ota_upload.py, imu_orientation/firmware/src/ble_output.c, ota_update.c, boot_control.c, robot_state.c, motor_driver.c and imu_orientation/firmware/bootloader/src/main.c. Reproduce the integration tests with tests/check_images.py and tests/check_coverage.py --check after building both images.

### Original Build 47 installation on the robot

| Item | Result |
|---|---|
| Upgrade | Build 46 in B to build 47 in A, over Bluetooth |
| Image | 248,628 bytes in 1,110 blocks, CRC32 3E6A3D5F |
| Maximum write size reported by the Mac | 244 bytes |
| Data phase | 81.2 seconds, approximately 3.0 KiB/s, zero block retries |
| Initialization through validation | 91.4 seconds, excluding discovery, backup, reboot and reconnection |
| After reboot | Active A 47, fallback B 46, OTA idle, motor commands zero |
| Readback over Bluetooth | 72.1 seconds to download all blocks. The 248,628 bytes were identical to the slot A binary. The backup session closed in idle state. |
| Preserved state | Both HID bonds reported, IR table checksum unchanged, compass and motor-model parameters unchanged |

This run used the updated sender and the Build 46 receiver with the controllers off. The sender previously slept for 30 ms per acknowledged block, or 33.3 seconds of scheduled delay for this image. This is a calculation of the removed delay. A paired old-versus-new timing experiment was not performed. The receiver changes for concurrent controllers were exercised on the virtual robot. Actual radio timing with all three BLE links active remains unmeasured.

### Where to inspect the Build 47 findings

| Area | Source locations in this snapshot |
|---|---|
| Acceptance and authorization | firmware/src/ble_output.c line 97, firmware/src/ota_update.c lines 549 and 762 |
| Power failure and slot selection | firmware/src/boot_control.c line 54, firmware/bootloader/src/main.c lines 416–478 |
| Motor lock and queue flush | firmware/src/main.c line 589, firmware/src/motor_driver.c line 396 |
| Acknowledgements and resume | firmware/src/ota_update.c lines 644 and 1038, tools/ota_upload.py line 422 |
| Backup and transport limits | tools/ota_upload.py lines 521 and 612 |

Firmware paths in this table are relative to imu_orientation/. The Build 47 suite passed 130 Python tests as well as native firmware checks. Measured line coverage was 516/611 in ota_update.c and 380/547 in tools/ota_upload.py. The simulated transport tests include ambiguous device names, failed connections, insufficient write size, invalid backup responses and lost acknowledgements. Actual radio behavior during a power failure is untested.
