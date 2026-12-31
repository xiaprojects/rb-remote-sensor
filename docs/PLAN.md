# Development plan

## Status

| | |
|---|---|
| Updated | 2026-12-31 |
| Restore point | [RESTORE-POINT.md](RESTORE-POINT.md), the first commit |
| EMS model | started: nine type K probes, Phase 9. Builds and host tests only; no chip tried. RB-01 reads `$RBEMS`/`$RBCYL` and `$RBDIA` in the owner's uncommitted roastbeef changes (9.4, 2026-12-23), not tried with a node |
| Done | all the software of Phases 0-6 that needs no hardware: GPS, in-flight compass calibration, pitot, four IMUs, three barometers. Host tests pass plain and sanitized, all seven C3 images build, the PC sample runs end to end |
| Current phase | the `GNSS-USB` sample works on the bench and with RB-01 (owner, 2026-12-20) |
| **Next step** | the signs by hand and a calibration in the aircraft (4.6) |
| Certification | requirements, hazards and open points drafted 2026-12-20: [certification/](certification/README.md). To be reviewed |
| Needs the owner | Q11, Q13, Q14 and Q15 below; 7.6 and 7.7, asked for by the RB-01 session. **RB-09 (rb-esp) shows a level horizon when roll and pitch are empty** (7.5). RB-01 accepts them in the owner's uncommitted roastbeef changes |
| First hardware run | 2026-12-19, ESP32-C3 rev 1.1, GY-91 (MPU at 0x68, BMP280 at 0x76, no magnetometer answers). `NOGNSS`: `$RBATT` 10.3 Hz, `$RBAIR` 2.0 Hz, no bad line, roll and pitch empty. `GNSS-USB`: `$RBAIR` 2 Hz, **no `$RBATT`**: the accelerometer reads about 1.11 g at rest and the attitude settles only within 0.10 g of 1 g (Q14) |
| Second hardware run | 2026-12-20, same board, `GNSS-USB` without logs, no GNSS sent to it. Only the ROM text at the reset, then sentences: 60 s, `$RBATT` 10.0 Hz, `$RBAIR` 2.0 Hz, no bad line. **`$RBATT` started this time**, roll and pitch empty as they should be: the accelerometer read 1.02 g in this position, so its error seems to depend on the position (Q14 stays open) |
| Third hardware run | 2026-12-20, same C3, sensor board changed by the owner. BMP280 at 0x76 (ID 0x58) and `$RBAIR` 2.0 Hz, **no `$RBATT`**: a temporary diagnostic image found no IMU; only 0x76 answers of the twelve addresses tried (0x68, 0x69, 0x6A, 0x6B, 0x18, 0x19, 0x76, 0x77, 0x0C, 0x0D, 0x1E, 0x30). Not Q14. Check the board's NCS pin and wiring, or change it. The normal `GNSS-USB` image is back on the C3 |
| Fourth hardware run | 2026-12-20, same C3, a third sensor board: MPU-6500 (so no compass) and BMP280, named by `$RBDIA`. `GNSS-USB`, 75 s: `$RBATT` 10.0 Hz, `$RBAIR` 2.0 Hz, no bad line, no IMU error. **The accelerometer reads 1.0998 g at rest, at the very edge of the 0.10 g limit**: `$RBATT` took about 11 s to start and may not start next time (Q14). Longest loop in the first minute 218 ms, not yet explained; no gap in `$RBATT` after the start |
| Fifth hardware run | 2026-12-20, same C3, a GY-85 fitted by the owner. Image with the 1.0 g start-up limit (that limit not exercised: no IMU). `$RBDIA`: HMC5883L at 0x1E found; 0x53 and 0x68 (ID 0x69) answer but have no driver here, most likely the ADXL345 and ITG3205 of a GY-85; no barometer. So no `$RBATT` and no `$RBAIR`, as it should be. The owner suspects the Z axis of the magnetometer: not tested |
| Sixth hardware run | 2026-12-20, the same GY-85 with its new driver, `GNSS-USB`, 65 s: `$RBATT` 10.0 Hz, no bad line, no IMU error. `ATTRATE` 20, 5 and 10 gave 20.2, 5.0 and 10.0 Hz. **The magnetometer's Z axis is dead**: self test X 498, Y 466, Z 9, where each must be 243 to 575. The accelerometer reads 1.17 g at rest, so the old start-up limit would have kept it silent (Q14). The longest loop, 534 ms, is most likely the chip set-up and the self test at the start: no gap in `$RBATT` after it |
| Seventh hardware run | 2026-12-20, a GY-91 with a real MPU-9250: AK8963 self test ok (0, 2, -1551), BMP280, 1.01 g at rest. RMC forwarded from the u-blox 7 by a script on the PC: **roll and pitch sent for the first time**. Longest loop 5.8 ms of 50 in normal running, the compass calibration included. Moved by hand over 250 deg/s, `$RBATT` stopped and came back as designed. `MAGCAL,GROUND` ended with LOW COVERAGE: the node saw itself upside down (roll near 180) nearly all the time, and banks count only under 90. To find out: was it held so, or is the sensor board fitted chips down (then `RS_IMU_AXES`)? |
| Eighth hardware run | 2026-12-20, same board, second `MAGCAL,GROUND`, with the GNSS passed through. Coverage reached; ended `IMPLAUSIBLE` with a residual of 1.93%: an axis out of 10-120 µT, or axes more than 1.6 times apart. The image did not say which; the next one prints the half axes and the centre. The sensor board is fitted chips up. Longest loop 101 ms of 50, in the minute with the fit |
| Ninth hardware run | 2026-12-20, same board, image with D16 and the field before a calibration. Fields 13-15 sent from 84 s on (1497 sentences, length 50.0 µT, field 16 always empty). Third `MAGCAL,GROUND`: `LOW COVERAGE` after 241 s. Coverage was too low when it ended, most likely with its 600 samples used up: one is stored for every 3% the field moves, about two and a half circles of movement in all, so turning the board all ways uses them up. D16 not exercised. `no roll and pitch without GNSS` came and went with a 3D fix: D17 |
| Tenth hardware run | 2026-12-20, same board, image with D17. Roll and pitch never blank once shown (743 sentences, then 713 in the calibration). **Fifth `MAGCAL,GROUND`: OK**, residual 1.35%, 44 s, 24 of 24 sectors, one circle each way at about 30 degrees; half axes 33.1 30.8 34.5, centre -3.7 24.4 -20.7 uT. Field 16 filled 0.1 s later. The axes differ by 1.12 only, so D16 was not needed: the `IMPLAUSIBLE` of the eighth run is not explained. The field is weaker than the 47 uT or so expected in Italy, perhaps steel indoors. After a reset the settings were loaded and field 16 was filled. At rest the heading moved between 4.8 and 7.6 degrees. **Validated by the owner the same day: heading against an external certified compass, very good; and with RB-01, all functions working** |
| Eleventh hardware run | 2026-12-20, image `920e96ccf026` with the calibration commands. The calibration survived the update from settings version 2. Dump, `MAGCAL,RESET`, restore: the same text and the heading back. Axes turned by half a turn: roll and pitch reversed, heading 180 degrees away; then restored. Two resets over USB: the same dump, heading within 2 degrees, roll and pitch within 1 degree; all three back 12.7 s after the reset with the board still, 22.2 s when it moved during the gyro calibration. The node's roll and pitch stayed within about 0.3 degrees of the accelerometer. Not a real power-off |
| Twelfth hardware run | 2026-12-28, a bare ESP32-C3 rev 1.1 with an empty flash, new image `RB-11-C3-SIM-BENCH` (2.7). A whole circuit, 754 s, no bad line: `$RBATT` 10.0 Hz, `$RBAIR` 2.0 Hz, `$GNRMC` 5.0 Hz, `$RBCYL` and `$RBEMS` 1.0 Hz. In flight roll within 1.0 degree of the simulated flight, pitch 0.5, compass 5.7. Every command of both models confirmed, but `IASZERO` and the filters were not checked beyond that. Loop 9 ms of 50; **397 ms once, for the fit of a compass swing**: a gap of 0.49 s in `$RBATT`, on the ground, also on a real node. A second run: `MAGCAL,START` after take-off ended OK 232 s later, residual 0.23%, during the second full turn. Not tried with RB-01 |
| Thirteenth hardware run | 2026-12-30, bare ESP32-C3 rev 1.1: update over USB with `SIM-BENCH` 0.0.1, 0.0.2 and 0.0.1, settings and serial number the same each time. `KNOB`: boots, hello every 10 s, no key line in 180 s and in 120 s after a reset. Its own image is back. [Report](bench-2026-12-30.md) |
| Fourteenth hardware run | 2026-12-31, the same board and image: every `$RBCMD` but another `GPSBAUD`, with `tools/test_commands.py` (#18). All obeyed, 66 wrong lines dropped. `RESET,ALL` confirmed once: the image is older than the correction. **`PANEL` does not correct the compass**, up to 9 degrees with 5 of roll. [Report](bench-2026-12-31.md) |
| Remote commands (RBP-008) | the hello `$RBDSP` is built in both models (4.9): host tests and all C3 images. Seen on a board 2026-12-28, but from the simulator, which puts both groups in it; **not from a real node, nor with RB-01**. The confirmations are corrected in both models (4.8), 2026-12-29: host tests only |
| Knob model (RBP-015) | `RB-11-C3-KNOB` sends `$RBCMD,NAV` (Phase 10), 2026-12-29. On a board 2026-12-30: hello and silence only; **no contact tried** |
| Not verified | the contacts, pins and serial output of the knob model on hardware; the filter correction of #2 on hardware; the hello and the corrected confirmations on hardware; a real power-off; the udev rule of the tutorial; the GPS port; every other sensor |

**To resume:** read this block, then the first unticked step. Tick a step only when its check has
passed, and update this block in the same change.

## Goals and where they are met

| # | Purpose | Phase |
|---|---|---|
| 1 | Backup instrument sensors | 3 (attitude), 5 (air data) |
| 2 | Quorum based on redundancy | later, in RB-01. This repo supplies the extra probe |
| 3 | Magnetometer far from panel and engine | 4; correcting RB-01's own heading: 7, needs roastbeef |
| 4 | Android over USB | a future step in another project; the node needs nothing special |
| 5 | More expansions | 1 (interface), 6 (chips) |
| 6 | Plugin architecture | 1 |
| 7 | Bench and PC testing | 2 |

## Phase 0: project skeleton

- [x] 0.1 No issue per phase: one single commit and push when a sample works (owner, 2026-12-19).
- [x] 0.2 ESP-IDF v5.5.5 project for `esp32c3`: `CMakeLists.txt`, `main/`, `components/rs_core`,
      `partitions.csv`, `sdkconfig.defaults` (no logs, no
      console, task watchdog, brownout detector).
- [x] 0.3 Templates `main/BuildMachine-Template-<name>.h` and `BuildMachine.sh`, after rb-esp's:
      pattern arguments, `LIST_ONLY=1`, `RS_VERSION` from the git tag, merged image for `0x0`. Pass the
      template to CMake (`-DRS_TEMPLATE=`) rather than overwriting a tracked header, which is a known
      hazard in rb-esp.
- [x] 0.4 Host tests: `test/host` with Unity copied from rb-esp, `-DRS_SANITIZE=ON`, and a check that
      `rs_core` includes no ESP-IDF header.
- [ ] 0.5 CI: host tests (plain and sanitized) and a firmware build in `espressif/idf:v5.5.5`. Written, runs at the first push.
- [x] 0.6 Claude skills `host-test` and `firmware-build`, with commands that have been run. Put the
      same commands in `CLAUDE.md`.

**Check:** CI green; one merged image builds; the host test runs.

## Phase 1: plugin core

- [x] 1.1 Bus interface and driver registry in `rs_core`, generalised from `RB_Mag.h` and
      `RB_MagRegistry.c`.
- [x] 1.2 Port the five magnetometer drivers onto it, with their tests.
- [x] 1.3 **MPU-9250 driver** (GY-91 gyro and accelerometer), translated from `../goflying/mpu9250`.
      One driver owns the MPU and opens the bypass for the AK8963, whose probe today switches the
      gyro and accelerometer **off** ([reuse-map.md](reuse-map.md#gy-91)). Accept the MPU-6500 too,
      without a compass.
- [x] 1.4 BMP280 driver (ID check, read errors, compensation), tested with the datasheet example.
      On the GY-91, so address `0x76` or `0x77`.
- [ ] 1.5 ESP-IDF I2C adapter: timeouts, and recovery of a bus with SDA stuck low.
      Written (`components/rs_platform`) and compiles; tick it when it has run on a board.

- [ ] 1.6 With SDA and SCL held low, one loop takes **1.02 s** (measured on the C3): every probed address waits for its 20 ms
      timeout. It repeats at each search, every 5 s, and stops the GNSS passthrough and the commands meanwhile. Give up
      on a search after the first timeouts.

**Check:** host tests pass; each driver refuses a wrong chip ID without writing to it; a failed read
never produces a sample.

## Phase 2: USB link, bench node, RB-01 connection

- [x] 2.1 `$RBATT` / `$RBAIR` formatters and publish rules, tested against the vectors in roastbeef's
      format document.
- [ ] 2.2 USB writer that drops and counts when no host reads, and throws old sentences away. Written,
      not run on a board.
- [x] 2.2b Only sentences on USB. On the C3 the ROM copies every console character to USB, whatever `SECONDARY_NONE` says: seen on
      the board, log lines between the sentences. Now the ESP-IDF console is off (`CONSOLE_NONE`) and
      logs are compiled out (owner, 2026-12-20), both checked by `BuildMachine.sh`; `rs_log.c` is gone. In all six
      images only `rs_usb_send()` writes USB. Seen on the board, 2026-12-20.
      Still there: the chip's own ROM text at a reset, which only a permanent eFuse can stop: accepted by the owner. A crash
      prints nothing; the next start gives the reset reason in `$RBDIA`.
- [x] 2.2c `$RBDIA,level,component,text` (owner, 2026-12-20): messages, with an I2C scan every 10 s that names the chips found
      ([protocol.md](protocol.md#rbdia-messages)). Host tests, and seen on the board 2026-12-20.
- [ ] 2.2d **[roastbeef]** propose `$RBDIA` for the format document, for every device. To be decided there: whether RB-01 shows it.
- [x] 2.3 SIM plugin: a register-level GY-91 (`rs_sim`), in `BENCH` templates only: `BuildMachine.sh`
      fails if it reaches another image. `rb11_sim` is the same node on a PC pseudo terminal.
- [ ] 2.4 `tools/rb11.py`: checks checksum, rate and gaps, sends commands. Works on the pseudo
      terminal, not tried on a real port. Open the port with DTR on and
      RTS off, or the chip resets (seen on the RB-09).
- [ ] 2.5 **[roastbeef]** the owner adds a udev rule giving the node a stable name, so RB-01
      stops taking `303a:1001` for a GPS ([protocol.md](protocol.md#connecting-to-rb-01)).
- [x] 2.7 Flight simulator `RB-11-C3-SIM-BENCH` (owner, 2026-12-28; [simulator.md](simulator.md)): both nodes on one line over a simulated
      circuit, with GNSS and engine, and the commands of both. Also `rb11_sim --flight`. Host tests, and run on a board.
- [ ] 2.8 **To look at:** with one fix a second, in the simulation, roll was up to 12 degrees late while a turn of 25 degrees of bank began or
      ended in 4 s; under 1 degree with five fixes a second and 8 s. A real receiver at 1 Hz should do the same: check in flight, or set it to 5 Hz.
- [ ] 2.6 **[hardware]** SIM node on a bench RB-01: source becomes `RB-SERIAL`, and goes away within
      1 s of unplugging.

**Check:** one hour with the PC monitor: no gap over 500 ms, no bad checksum, no other text on the port.

This comes before the AHRS on purpose: the USB ID conflict is the main integration risk, and a SIM
node finds it early.

## Phase 3: attitude

- [x] 3.1 Port `RB02_AttitudeMath` and `madgwick` (state in a struct) with `test_attitude`,
      `test_madgwick` and the 2026-12-12 flight fixtures.
- [x] 3.2 Mounting: board-to-body rotation, with sign tests for roll, pitch, slip, G and turn rate.
- [x] 3.3 Boot gyro calibration; `$RBATT` withheld until it is accepted.
- [x] 3.4 Reset in flight: the node calibrates again and stays silent until then. With a GPS fix it waits for a
      straight track, so it cannot learn a turn as gyro offset. Without one it can: Q11
      ([architecture.md](architecture.md#validity)).
- [ ] 3.5 **[hardware]** measure the sensor loop time on the C3. This decides C3 or S3.
- [ ] 3.6 **[hardware]** bench: known tilts, sign of every axis, drift at rest, next to an RB-02.
      Roll and pitch need a fix: outdoors, or near a window.
- [x] 3.7 A gradient of exactly zero no longer drops the gyro sample (#2). Host tests only.
- [ ] 3.8 **[hardware]** the bench check of #2: level for 5 minutes, then 30 and 60 degrees of bank and nose up and down,
      against a level, with the same result as the version before.

**Check:** within 1° of the RB-02 at rest on the bench; every sign confirmed by hand; CPU load recorded.

## Phase 4: compass and calibration

- [x] 4.1 u-blox GPS on UART1: RMC parser in `rs_core` (`rs_gps`), search for the baud rate, loss of fix.
      Used for attitude compensation, as rb-esp does, the in-flight compass calibration and `MAGALIGN`.
      The port itself has not run on a board.
- [x] 4.1b GNSS passthrough: the receiver's sentences go to USB unchanged, to see its status (owner, 2026-12-19;
      [protocol.md](protocol.md#gnss-passthrough)). Host tests only.
- [x] 4.1c Three GY-91 builds (owner, 2026-12-19): `GNSS-TTL`, `GNSS-USB`, `NOGNSS`
      ([hardware.md](hardware.md#builds)). Host tests only.
- [x] 4.1d Roll and pitch empty while there is no GNSS fix, and for 10 s after it comes back (owner, 2026-12-19;
      [protocol.md](protocol.md#rbatt-without-roll-and-pitch)). Host tests only.
- [x] 4.2 Port `RB02_Compass` with `test_compass`.
- [x] 4.3 `$RBCMD` parser and the commands a node needs
      ([protocol.md](protocol.md#input-to-the-node-rbcmd)), shared with the RB-02.
- [x] 4.4 NVS storage, versioned and range-checked (NVS has its own CRC). On the board 2026-12-20: the compass calibration was back after a reset. Corrupt data reads as "not calibrated".
- [x] 4.2b The field in 13-15 before a calibration, heading empty (owner, 2026-12-20): `RS_MAG_BEFORE_CAL`
      ([protocol.md](protocol.md#the-field-before-a-calibration)). On by default; RB-01 has to change (Q15).
- [x] 4.5 Calibration driven by `$RBCMD`: `START` (in flight, above 55 km/h), `GROUND`, `LEVEL`, the swing and
      `MAGALIGN`, all in the host tests.
- [x] 4.7 `$RBCMD` to read and write the compass calibration and the axis mapping (owner, 2026-12-20;
      [protocol.md](protocol.md#reading-and-writing-the-calibration)). Host tests, and on the board 2026-12-20. Settings version 3: a stored version 2 is
      read, so an update keeps the calibration; going back to an older image loses it once something was saved. **[rb-esp]** add the commands to the command document.
- [x] 4.8 Confirm each command as `$RBDIA,0,SYS,<line>` in both models, and only those the model carries out (RBP-008-28).
      Host tests, 2026-12-29.
- [x] 4.9 The hello `$RBDSP` at the start and every 10 s (RBP-008-12, -26), with the image name as field 18
      ([protocol.md](protocol.md#input-to-the-node-rbcmd)). `rs_sentence_flushes()` tells `rs_usb_send()` that it never empties the queue
      in which the attitude waits. Host tests and all six C3 images, 2026-12-27.
- [ ] 4.9b **[hardware]** the hello of a sensor node and of an engine node, read from a board.
- [ ] 4.6 **[hardware]** swing on the bench, then installed.

**Check:** field 16 empty until calibrated; heading within 5° on the swing.

## Phase 5: air data

- [x] 5.1 Vertical speed filter independent of the sample rate; `$RBAIR` withheld until it settles.
- [x] 5.2 MS4525DO pitot, sent in field 5, with `IASZERO` and `IASFILT`. RB-01 does not read that field today.
      Host tests only: no real sensor yet.
- [ ] 5.3 **[hardware]** compare altitude with RB-01's own barometer.

**Check:** pressure altitude agrees with RB-01 within the two sensors' tolerance; no `$RBAIR` with the
barometer unplugged.

## Phase 6: more chips

- [x] 6.1 IMU: QMI8658, ICM-42688-P and BMI088, from roastbeef. Scripted bus only.
- [x] 6.2 Barometer: BMP388/BMP390 and MS5611, from roastbeef. Scripted bus only.
- [x] 6.4 GY-85: ITG3205 and ADXL345, from roastbeef. Host tests, and run on the board 2026-12-20. The sign of each
      axis is still to be checked by hand (3.6).
- [x] 6.5 A switch for each driver, all on by default, and `RS_AEROBATIC` (owner, 2026-12-20; [hardware.md](hardware.md#chips)).
      Host tests also build the aerobatic ranges and a GY-85-only node.
- [x] 6.6 `$RBCMD,ATTRATE,<hz>` (owner, 2026-12-20). Host tests, and seen on the board. **[rb-esp]** add it to the command
      document. Over 20 Hz needs a faster loop, and every ported filter constant assumes 20 Hz.
- [x] 6.3 Take `$GPRMC` from the master, ignoring its own `$RBATT`: the `GNSS-USB` build.

## Phase 7: quorum and remote heading (future, needs roastbeef)

A design to agree with the owner, not work to start from this repo.

- [ ] 7.1 Propose how RB-01 tells several nodes apart: one source per device, named by USB serial number.
- [ ] 7.2 Propose the vote. With three sources a median can outvote a wrong one; with two, a
      disagreement can only raise an alert.
- [ ] 7.3 Propose using the node's magnetic field or heading with RB-01's own attitude, and a way to
      accept a magnetometer-only node. `$RBATT` without roll and pitch: RB-HLR-ATT-470, in progress by the owner.
      The changes asked of the node (7.6, 7.7) and four questions: [rb01-remote-heading-fields.md](tech-debt/rb01-remote-heading-fields.md).
- [ ] 7.4 Propose reading `$RBAIR` field 5 (airspeed).
- [ ] 7.6 Magnetometer-only node: RB-01 now accepts fields 1-6 all empty with 13-15 filled (RB-HLR-ATT-480, uncommitted). The node
      needs an attitude today to send the vector. Asked by the RB-01 session, waits for the owner here.
- [ ] 7.7 Fields 13-15 do not carry the heading offset (`MAGOFS`, `MAGALIGN`), and RB-01 now makes its heading from them, not
      from field 16. Rotate the sent vector about Z by the offset, with a test that both agree wings level. It changes
      what is sent, so it waits for the owner.
- [ ] 7.5 **[rb-esp]** `RB09_Slave_ParseData()` must treat roll and pitch both empty as no attitude. At `2bb67c4` it
      stores 0 and refreshes `attitudeTick`: a level horizon. roastbeef's format document says an RB-09 drops the sentence
      and goes INOP, which is not what that code does.

## Phase 8: release

- [x] 8.1 [Installation and calibration guide](installation.md): a draft, to correct with the first real installation.
- [x] 8.4 A release is `N.N.N` with one digit in each part (RBP-010-54), and `BuildMachine.sh` makes its RB-Cloud package. Host test with a
      false `idf.py`, 2026-12-30. RBP-010 itself is still a draft.
- [ ] 8.5 **[hardware]** the update from package 1 to 2 of the simulator through RB-01 ([simulator.md](simulator.md#two-versions-to-test-an-update)).
- [ ] 8.3 Release notes and release images.
- [ ] 8.2 ESP32-S3 templates, if 3.5 or the two-bus design calls for them.

## Phase 9: EMS model

- [x] 9.1 `rs_tc`: MAX31855K and MAX31856 over SPI, recognised by themselves. Simulated chips only.
- [x] 9.2 `rs_ems`, `$RBCYL` and the OAT in `$RBEMS`, images `EMS-K9` and `EMS-BENCH`, `rb11_sim --ems`, `tools/rb11.py`.
- [x] 9.3 Pin proposal for nine probes ([hardware.md](hardware.md#ems-model-thermocouples)). To be confirmed by the owner.
- [x] 9.3b Scale and offset per probe, `TCCAL`, stored in the node. Owner, 2026-12-19: the factors in rb-ems-go (0.93) were
      measured against the certified instrument installed in the aircraft, and correct the fastons and the wiring of the
      probes. They belong to that installation, so the default is 1 and 0.
- [x] 9.4 **[roastbeef]** read `$RBCYL` and `$RBEMS` from a node, empty fields as "no reading", into the EMS data as `/setEMS`
      does. Done in roastbeef 2026-12-23 (`main/ems.go`, with `$RBDIA` in `main/rbdia.go`): uncommitted, its `make check`
      green, not tried with a real node ([protocol.md](protocol.md#rbcyl-and-rbems-ems-model)).
- [ ] 9.5 **[hardware]** one board of each chip: boot with the selects on GPIO 2, 8 and 9, a probe in ice and boiling water,
      and unplugging it while running.
- [ ] 9.6 More inputs (RPM, pressures, six cylinders): needs a 74HC138 or the S3 (Q13).

**Check:** within the chips' tolerance at 0 and 100 °C; an unplugged probe goes empty within 3 s.

## Phase 10: knob model (RBP-015 step 1a, #3)

- [x] 10.1 `rs_knob`, `rs_sentence_nav()`, `app_knob.c`, image `RB-11-C3-KNOB`, `tools/rb11.py`. Host tests and all eight C3 images,
      2026-12-29.
- [ ] 10.2 The pins of [hardware.md](hardware.md#knob-model-one-knob-and-four-buttons): a proposal, to be confirmed by the owner.
- [ ] 10.3 **[hardware]** every key on a PC, the direction of the knob, the cable pulled while turning, and the terminal opened after 20
      presses with it closed: at most the last two come.
- [x] 10.5 The flight simulator presses every key once a minute, through the same code. Host tests, 2026-12-30.
- [ ] 10.4 **[hardware]** with an RB-01 and an RB-02 that know `NAV`.

**Check:** one line for each click and press, none that is old.

## Decisions

| # | Decision | Reason |
|---|---|---|
| D1 | The vote belongs in the master, not the node | sensors on one node share power, bus, cable and firmware |
| D2 | Pure `rs_core` plus a thin platform layer | testable from the start; rb-esp has to extract this each time |
| D3 | Copy rb-esp modules and record the commit | they depend on rb-esp's global state, so they cannot be linked |
| D4 | No changes to the wire format | RB-01 and RB-09 already parse it |
| D5 | Templates are passed to CMake, no tracked `BuildMachine.h` | avoids overwriting the maintainer's file |
| D6 | Silence until the gyro bias is accepted | a drifting horizon looks valid |
| D7 | `nvs` after the app in `partitions.csv` | flashing a merged image keeps the calibration |
| D16 | `GROUND` and `START` normalise unequal compass axes instead of refusing a ratio over 1.6; 10 to 120 µT per axis, the 4% residual and the dead-axis check stay. Owner, 2026-12-20 | the calibration was refused for it with a 1.93% residual. A warning is sent instead. The owner keeps it so: [tech debt](tech-debt/compass-axis-ratio-limit.md) |
| D17 | The GPS corrects only above 10 km/h (`RS_GPS_MIN_SPEED_KMH`); it was 3, from the RB-02. Owner asked for the fix, 2026-12-20 | the u-blox 7 at rest indoors read up to 6 km/h: without a track it hid roll and pitch for 10 s each time, with one it gave the filter false turns of up to 1.19 g (90 s recording). **[rb-esp]** the RB-02 has the same 3 km/h limit |
| D8 | A good compass fit is applied and saved at once; `ACCEPT` is not needed | no screen to judge it on. Field 16 stays empty from the start until it succeeds, so filled means finished; a rejected one stays empty until `CANCEL`, which restores the old calibration |
| D9 | The node reads back each chip's configuration with every sample | an MPU-9250 that resets by itself returns live data at the wrong scale |
| D10 | Attitude is sent only after 3 s in agreement with gravity | at the RB-02's gain the filter needs seconds to find a bank |
| D11 | The GPS acceleration goes back to 0 after 3 s without a fix | the RB-02 keeps the last one for as long as the GPS is silent; a constant false acceleration tilts the horizon |
| D12 | The GPS baud rate is searched for, not only set | no screen to set it on |
| D13 | Roll and pitch come back only after 10 s of unbroken correction; `GPSCOMP,0` and a missing track hide them too | a fix regained in a turn shows a wrong bank for some seconds: 19° after 2 s, 0.2° after 6 s |
| D14 | The start-up check accepts 0 to 2 g (`RS_AHRS_SETTLE_LOAD`); it was 0.9 to 1.1 g. Owner, 2026-12-20 | some MPU-6500 read 1.10 g at rest and never started. The attitude must still agree with the direction of the accelerometer within 5° for 3 s, and the filter is unchanged |
| D15 | Slowest chip filters, 8 g and the gyro range next above 125 deg/s; wide ranges only with `RS_AEROBATIC`. Owner, 2026-12-20 | engine vibration and precision; aerobatics do not matter in this phase. A gyro at the end of its range stops `$RBATT` |

D1-D13 were made while planning and building, 2026-12-19; the owner can overturn any of them.

**By the owner, 2026-12-19:** product name **RB-11**; first hardware GY-91 (with BMP280); no
`JOINED_DISCORD` guard; the owner handles the udev rule; remote calibration reuses the RB-02
command protocol; when the calibration finishes, `$RBATT` carries the magnetometer data (this answered
Q7, so there is no status sentence); roll and pitch are omitted without a GNSS fix
(this answered Q10); one commit and push when a sample works; quorum and Android come
later, outside this repo.

## Open questions for the owner

| # | Question | Proposed default |
|---|---|---|
| Q11 | Without a GPS, a node that restarts in a smooth turn learns the turn as gyro offset and then shows level. Store the last good offset and refuse a new one that differs? | wait for the drift of a real GY-91 (3.6) before choosing the limit |
| Q13 | Is the EMS node for thermocouples only? RPM, pressures or six cylinders change the hardware | thermocouples only; the rest stays with `rb-ems-esp32` |
| Q14 | Two sensor boards read 1.10 to 1.11 g at rest, and a GY-85 1.17 g. The start-up limit is now 1.0 g instead of 0.10 g (D14), so they start. The error itself is still there: in the G field, perhaps in roll and pitch, and above 0.10 g the filter trusts the accelerometer less. Calibrate the accelerometer? | yes: six faces, stored in the node, as a new `$RBCMD` agreed with the RB-02 |
| Q15 | Fields 13-15 are now sent before a calibration with field 16 empty (owner, 2026-12-20). RB-01 (`serialHeadingLocked()`) makes a heading from 13-15 even so, and its format document says they are calibrated or empty. Change RB-01 | yes, before such a node is used with it: **[roastbeef]** use the vector for a heading only when field 16 is filled, and say so in the format document. The magnetometer-only sentence (7.6) also leaves 16 empty, so it needs another mark |
| Q9 | An RB-02 on `RESET SETTINGS` gets attitude compensation 1 instead of 230, which shakes the filter by 1-3° in our simulation. Fix it in rb-esp? | RB-11 uses 230/250, the RB-02 first-boot value |
| Q8 | Who sends `$RBCMD`, and when | **Answered** (owner, 2026-12-25, RBP-008): the PC tool today; RB-01 from its settings page, confirmed by the pilot, with no limit by speed or flight state. The checks inside the node stay |

## Risks

| Risk | Handling |
|---|---|
| RB-01 opens the node as a GPS | 2.5, 2.6. With the GNSS passthrough it would work as one, so the mistake is harder to notice |
| Wrong sign or axis gives a believable, wrong attitude | 3.2 tests, 3.6 by hand |
| Level horizon in turns without a GPS | roll and pitch are not sent (4.1d). Higher `ATTCOMP` values do not cure it: 248 still loses a 15° bank within 30 s, 250 drifts by more than 10° |
| GPS lost in a turn | roll and pitch go empty within 3 s, before the horizon levels |
| GY-91 sold with an MPU-6500: no compass | read the chip ID on the bench first (1.3) |
| One I2C bus: a stuck chip takes all sensors down | 1.5 recovery; S3 with two buses |
| One loop does everything: a long compass fit delays `$RBATT` | measure with 3.5; `$RBDIA,0,SYS` gives the longest loop every minute |
| RB-01 saw 1-3 s gaps from an RB-02 on 2026-12-12, cause unknown | the PC monitor timestamps gaps (2.4) |
| Magnetometer and IMU want different places | measure in 4.6 |
