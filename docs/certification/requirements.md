# Requirements of the RB-11

Status: draft, 2026-12-20. Written from the code as it is, to be reviewed. Scope, assumptions and open points: [README.md](README.md).

The format is the one of RB-01 (`docs/certification/standards/requirements.md` in roastbeef), with the prefix `RB11-`. Numbers are permanent: a withdrawn
requirement keeps its number. Where RB-01 tags the tests, here each requirement names its **Tests**, so that the ported tests stay as they came.
`tools/trace.py` checks all of it, as one of the host tests.

## System requirements

### RB11-SYS-ATT-010 — The node never sends an attitude it knows to be wrong

**The node shall send roll and pitch only while every check on the sensor, the gyro offset, the filter and the GNSS
correction passes.**

- **Source:** FHA-ATT-2, FHA-ATT-3 of RB-01

### RB11-SYS-HDG-010 — The node never sends a heading it knows to be wrong

**The node shall send a magnetic heading only from a stored calibration and a sample that passes the checks on the
magnetometer.**

- **Source:** FHA-HDG-2 of RB-01

### RB11-SYS-ALT-010 — The node never sends a pressure it knows to be wrong

**The node shall send a static pressure only from a barometer sample that is fresh and in range.**

- **Source:** FHA-ALT-2, FHA-ALT-3 of RB-01

### RB11-SYS-SYS-010 — Loss is silence

**The node shall report the loss of a value only by leaving its field empty or by stopping its sentence.**

- **Source:** CLAUDE.md rule 1; the sentences have no status field

### RB11-SYS-SYS-020 — One failure stays one failure

**The node shall keep sending the values that do not depend on a failed sensor.**

- **Source:** CLAUDE.md rule 3

### RB11-SYS-SYS-030 — The link carries only protocol data

**The node shall send nothing on USB that a master can mistake for valid sensor data.**

- **Source:** CLAUDE.md rules 2 and 7

### RB11-SYS-SYS-040 — Settings are protected

**The node shall use a stored or received setting only if it is complete and in range.**

- **Source:** CLAUDE.md, avionics rule

### RB11-SYS-EMS-010 — A lost probe is never a temperature

**The EMS node shall send a temperature only from a probe whose reading passes its checks.**

- **Source:** EMS model, PLAN phase 9

### RB11-SYS-CTL-010 — No key that the pilot did not press now

**The knob node shall send a key only for a contact that the pilot has just moved.**

- **Source:** RBP-015 of rb-platform

## High-level requirements

### RB11-HLR-ATT-010 — Nothing before the gyro offset is known

**The node shall not send `$RBATT` before a 5 s window has given a gyro offset with a standard deviation of at most 0.30
deg/s, a mean of at most 15 deg/s and halves that differ by at most 0.20 deg/s, on each axis.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_ahrs.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_silent_until_calibrated_then_follows_the_truth`, `test_gyrocal_rejects_a_rate_beyond_the_sensor_offset`, `test_gyrocal_rejects_a_turn_starting_in_the_window`, `test_gyrocal_rejects_heavy_vibration_or_manoeuvring`

Without GNSS a smooth turn of less than 15 deg/s at a restart can be learned as the offset: open point 1.

### RB11-HLR-ATT-020 — The attitude must agree with gravity first

**The node shall not send `$RBATT` until the attitude has stayed within 5 deg of the direction of the accelerometer, at
a load of 0 to 2 g, for 3 s.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_ahrs.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_not_settled_until_the_filter_agrees_with_gravity`, `test_not_settled_while_the_accelerometer_is_not_gravity`, `test_settles_with_an_accelerometer_that_reads_too_much`

### RB11-HLR-ATT-030 — Roll and pitch need the GNSS correction

**The node shall leave roll and pitch both empty until the GNSS data has corrected them for 10 s without a break.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_node.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_no_fix_no_roll_and_pitch`, `test_no_gnss_has_no_roll_and_pitch`, `test_gnss_from_usb`

Without the correction the horizon shows level in a steady turn (architecture.md). A receiver that goes silent is
noticed after 3 s: open point 2.

### RB11-HLR-ATT-040 — What counts as a GNSS correction

**The node shall count roll and pitch as corrected only with a fix at most 3 s old that has a track whenever its speed
is over 10 km/h.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_node.c` `components/rs_core/src/rs_gps.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_no_fix_no_roll_and_pitch`, `test_speed_noise_at_rest`, `test_what_is_not_a_fix`

### RB11-HLR-ATT-050 — Noise of a receiver at rest does not move the horizon

**The node shall apply no GNSS acceleration to the attitude at a GNSS speed of 10 km/h or less.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_gps.c`
- **Verification:** test
- **Derived:** yes
- **Tests:** `test_speed_noise_at_rest`, `test_no_acceleration_without_a_usable_step`

Derived (2026-12-20): a u-blox 7 at rest indoors read up to 6 km/h and gave false turns of up to 1.19 g.

### RB11-HLR-ATT-060 — A turn does not level the horizon

**The node shall show the bank of a steady coordinated turn of up to 25 deg, with GNSS data at 1 Hz, within 2 deg.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_ahrs.c` `components/rs_core/src/rs_gps.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_long_turn_needs_the_gps`, `test_standard_turn_against_as396b`, `test_operable_after_360_in_bank_and_pitch`

Simulated, without wind. A *steady* turn: while the bank changes the error is larger, see the
[comparison with AS396B](README.md#comparison-with-as396b).

### RB11-HLR-ATT-070 — A frozen or dead IMU stops the attitude

**The node shall stop `$RBATT` within 1.5 s of an IMU that does not answer or repeats the same reading.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_node.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_dead_imu_is_silence_and_it_comes_back`, `test_frozen_sensor_is_silence`

### RB11-HLR-ATT-080 — A gyro at the end of its range stops the attitude

**The node shall stop `$RBATT` when a gyro axis reads 98 % of its range or more, until RB11-HLR-ATT-020 is met again.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_node.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_gyro_over_its_range_is_silence`

### RB11-HLR-ATT-090 — An IMU that lost its set-up stops the attitude

**The node shall stop `$RBATT` when the configuration read back from the IMU is not the one written.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_imu_mpu9250.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_chip_that_lost_its_configuration_is_silence`

### RB11-HLR-ATT-100 — Values out of range are never sent

**The node shall send no `$RBATT` with a roll, pitch, yaw, turn rate, acceleration or angular rate that is not a finite
number within the range of its field.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_sentence.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_bad_attitude_is_silence`

### RB11-HLR-ATT-110 — Signs

**The node shall send roll positive with the right wing down, pitch positive with the nose up and the turn rate negative
turning right.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_ahrs.c` `components/rs_core/src/rs_sentence.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_signs_of_every_axis`, `test_attitude_sentence`

The three signs are still to be checked by hand on an installed board.

### RB11-HLR-ATT-120 — An impossible mounting gives no attitude

**The node shall send no `$RBATT` while the mapping of the IMU axes is not a right-handed set of three different axes.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_node.c` `components/rs_core/src/rs_settings.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_mounting_axes`, `test_calibration_is_read_and_written`

### RB11-HLR-ATT-130 — A new mounting starts the attitude again

**The node shall find the gyro offset again and meet RB11-HLR-ATT-020 before it sends `$RBATT` with a changed mapping of
the IMU axes.**

- **Parent:** RB11-SYS-ATT-010
- **Source:** `components/rs_core/src/rs_node.c`
- **Verification:** test
- **Derived:** yes
- **Tests:** `test_calibration_is_read_and_written`

Derived: the offset was measured on the old axes.

### RB11-HLR-HDG-010 — No heading without a calibration

**The node shall leave field 16 of `$RBATT` empty while no compass calibration is stored, while one is being made and
after one was refused.**

- **Parent:** RB11-SYS-HDG-010
- **Source:** `components/rs_core/src/rs_compass.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_field_before_a_calibration`, `test_compass_fields_appear_when_the_calibration_finishes`, `test_rejected_calibration_leaves_the_fields_empty`

Fields 13-15 are filled before a calibration by decision of the owner (PLAN D16, Q15): open point 3.

### RB11-HLR-HDG-020 — A bad calibration is refused

**The node shall refuse a compass calibration with less than 80 % of the sectors covered, a residual over 4 %, an axis
that did not move or a half axis outside 10 to 120 uT.**

- **Parent:** RB11-SYS-HDG-010
- **Source:** `components/rs_core/src/RB02_Compass.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_collector_refuses_ground_and_needs_both_turns`, `test_fit_rejects_a_noisy_collection`, `test_collector_names_a_dead_axis_bench_hmc5883l`, `test_unequal_axes_are_normalised`

Very unequal half axes are accepted with a warning: open point 4.

### RB11-HLR-HDG-030 — A frozen or stuck magnetometer gives no heading

**The node shall leave field 16 empty from 40 identical readings, or from 60 samples with one axis unchanged while the
others move.**

- **Parent:** RB11-SYS-HDG-010
- **Source:** `components/rs_core/src/RB02_Compass.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_gate_frozen_vector_goes_invalid_after_40_reads`, `test_gate_stuck_axis_goes_invalid_after_60_samples`

### RB11-HLR-HDG-040 — A disturbed sample does not move the heading

**The node shall hold the last heading for at most 20 samples in a row whose field is out of the accepted band, and then
leave field 16 empty.**

- **Parent:** RB11-SYS-HDG-010
- **Source:** `components/rs_core/src/RB02_Compass.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_gate_spike_holds_the_heading_then_times_out`, `test_gate_rejects_the_20261128_i2c_spikes`

### RB11-HLR-HDG-050 — Accuracy with a good calibration

**The node shall give the magnetic heading within 8 deg in the simulated flight with turns, after a calibration made by
its own procedure.**

- **Parent:** RB11-SYS-HDG-010
- **Source:** `components/rs_core/src/rs_compass.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_compass_fields_appear_when_the_calibration_finishes`

Simulated. The owner compared the heading of the first board with a certified compass on 2026-12-20 and found it very
good; the figures were not recorded: open point 5.

### RB11-HLR-ALT-010 — Only a fresh pressure in range

**The node shall send `$RBAIR` only with a barometer sample at most 1 s old and a pressure of 300 to 1100 hPa.**

- **Parent:** RB11-SYS-ALT-010
- **Source:** `components/rs_core/src/rs_node.c` `components/rs_core/src/rs_sentence.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_air_sentence`, `test_dead_baro_and_mag_leave_the_attitude_alone`, `test_no_sensor_at_all_is_silence`

### RB11-HLR-ALT-020 — Accuracy of the pressure calculation

**The node shall compute the pressure of each supported barometer as its datasheet prescribes.**

- **Parent:** RB11-SYS-ALT-010
- **Source:** `components/rs_core/src/rs_baro_bmp280.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_bmp280_datasheet_example`, `test_bmp388_compensation`, `test_ms5611`, `test_air_data`

### RB11-HLR-SPD-010 — Airspeed only from a working pitot sensor

**The node shall leave the airspeed field empty without a plausible reading of the pitot sensor in the last 1 s.**

- **Parent:** RB11-SYS-SYS-010
- **Source:** `components/rs_core/src/rs_node.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_airspeed`, `test_bus_garbage_and_faults_are_not_a_sensor`

### RB11-HLR-SYS-010 — Independent sensors

**The node shall keep sending the attitude when the barometer, the magnetometer or the pitot sensor fails.**

- **Parent:** RB11-SYS-SYS-020
- **Source:** `components/rs_core/src/rs_node.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_dead_baro_and_mag_leave_the_attitude_alone`

### RB11-HLR-SYS-020 — The bus cannot block the node

**The node shall end each I2C transfer within 20 ms.**

- **Parent:** RB11-SYS-SYS-020
- **Source:** `components/rs_platform/src/rs_i2c.c`
- **Verification:** review
- **Derived:** no

Review: the limit is an argument of the ESP-IDF driver, which the host tests do not contain.

### RB11-HLR-SYS-030 — The host cannot block the node

**The node shall drop a sentence that the USB buffer cannot take at once.**

- **Parent:** RB11-SYS-SYS-020
- **Source:** `components/rs_platform/src/rs_usb.c`
- **Verification:** review
- **Derived:** no

Review: hardware driver. Dropped sentences are counted and reported once a minute.

### RB11-HLR-SYS-040 — A hung program restarts

**The node shall restart by a watchdog when its main loop stops.**

- **Parent:** RB11-SYS-SYS-020
- **Source:** `main/app_main.c`
- **Verification:** review
- **Derived:** no

Review: configuration of ESP-IDF in `sdkconfig.defaults`. Never provoked on a board.

### RB11-HLR-SYS-050 — Checksum on every sentence

**The node shall end each sentence with the NMEA checksum of its characters.**

- **Parent:** RB11-SYS-SYS-030
- **Source:** `components/rs_core/src/rs_sentence.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_checksum_of_documented_sentences`, `test_attitude_sentence`, `test_message_sentence`

### RB11-HLR-SYS-060 — Messages for people cannot look like data

**The node shall send text only in `$RBDIA` sentences in which every character reserved by NMEA is replaced.**

- **Parent:** RB11-SYS-SYS-030
- **Source:** `components/rs_core/src/rs_sentence.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_message_sentence`

### RB11-HLR-SYS-070 — No simulated data in a flight image

**The build shall fail when an image for real sensors contains the simulated sensors.**

- **Parent:** RB11-SYS-SYS-030
- **Source:** `BuildMachine.sh`
- **Verification:** review
- **Derived:** no

Review: `check_sim()` runs on every image; an image with a simulator says so in `$RBDIA` at the start.

### RB11-HLR-SYS-080 — Nothing received is sent on but GNSS

**The node shall send on, of the sentences it receives, only GNSS sentences with a valid checksum from its own receiver.**

- **Parent:** RB11-SYS-SYS-030
- **Source:** `components/rs_core/src/rs_node.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_what_is_passed_through`, `test_gnss_passthrough`, `test_usb_gnss_is_ignored_with_a_receiver`

The confirmation of a command (RB11-HLR-SYS-130) repeats its text inside a `$RBDIA`: never as a sentence of its own.

### RB11-HLR-SYS-090 — Only exact commands

**The node shall ignore a received line that is not a known `$RBCMD` with a valid checksum, the exact number of values
and each value in range.**

- **Parent:** RB11-SYS-SYS-040
- **Source:** `components/rs_core/src/rs_cmd.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_anything_else_is_dropped`, `test_calibration_commands`, `test_random_input_does_nothing`

### RB11-HLR-SYS-100 — Damaged settings are not used

**The node shall use its defaults, without a compass calibration, when the stored settings are missing, of an unknown
version or out of range.**

- **Parent:** RB11-SYS-SYS-040
- **Source:** `components/rs_core/src/rs_settings.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_settings`, `test_settings_of_version_2`

### RB11-HLR-SYS-110 — The calibration can be read back

**The node shall answer `$RBCMD,CALIBRATION` with the compass calibration and the mapping of the axes, as text that
`$RBCMD` accepts and that gives the same answer again.**

- **Parent:** RB11-SYS-SYS-040
- **Source:** `components/rs_core/src/rs_node.c`
- **Verification:** test
- **Derived:** yes
- **Tests:** `test_calibration_is_read_and_written`, `test_every_mounting_has_its_axes`

Derived (owner, 2026-12-20): to record the configuration of an installed unit.

### RB11-HLR-SYS-120 — The node says what it is

**The node shall send `$RBDSP`, with its version, serial number, command groups, chip and image name, each complete or
empty, at its first step and every 10 s after it.**

- **Parent:** RB11-SYS-SYS-030
- **Source:** RBP-008-12 and RBP-008-26 of rb-platform; `components/rs_core/src/rs_sentence.c`, `components/rs_core/src/rs_node.c`, `components/rs_core/src/rs_ems.c`
- **Verification:** test
- **Derived:** yes
- **Tests:** `test_hello_sentence`, `test_hello`, `test_received_hello_does_nothing`, `test_only_sensor_data_flushes`

Derived (owner, RBP-008): RB-01 needs it to offer the right commands and firmware. Review: `rs_usb_send()` asks
`rs_sentence_flushes()` before it throws away what waits, so a hello never costs an attitude.

### RB11-HLR-SYS-130 — The node confirms what it carries out

**The node shall confirm, as `$RBDIA,0,SYS,<line>`, every command that its model carries out, and no other.**

- **Parent:** RB11-SYS-SYS-040
- **Source:** RBP-008-28 of rb-platform; `components/rs_core/src/rs_node.c`, `components/rs_core/src/rs_ems.c`
- **Verification:** test
- **Derived:** yes
- **Tests:** `test_confirms_what_it_carries_out`, `test_received_hello_does_nothing`

Derived (owner, RBP-008): RB-01 shows "no answer" for a command that is not confirmed. Confirmed means understood, not succeeded.

### RB11-HLR-EMS-010 — A lost probe empties its field

**The EMS node shall leave the field of a probe empty in the first sentence after an open, shorted, missing or
implausible reading.**

- **Parent:** RB11-SYS-EMS-010
- **Source:** `components/rs_core/src/rs_ems.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_one_lost_probe_empties_only_its_field`, `test_implausible_values`, `test_nothing_connected_is_silence`, `test_stuck_line`

No thermocouple chip has been tried on hardware.

### RB11-HLR-CTL-010 — One line for each key

**The knob node shall send one `$RBCMD,NAV` with an empty display name for each click of the knob, push and button press, within
50 ms.**

- **Parent:** RB11-SYS-CTL-010
- **Source:** RBP-015-10; `components/rs_core/src/rs_knob.c`, `components/rs_core/src/rs_sentence.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_nav_sentence`, `test_each_key_is_one_line`, `test_reversed_knob`, `test_fast_turning_loses_nothing`, `test_within_50_ms`

The 50 ms are up to the USB driver or the serial output. A line behind others on the serial output starts up to 0.15 s later.

### RB11-HLR-CTL-020 — A bounce is not a key

**The knob node shall send no line for a contact that bounces for up to 5 ms.**

- **Parent:** RB11-SYS-CTL-010
- **Source:** RBP-015-12; `components/rs_core/src/rs_knob.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_bounce_is_one_line`, `test_not_a_press`

### RB11-HLR-CTL-030 — Closed at power-on is not a key

**The knob node shall send no line for a contact that is closed at power-on until it has been open.**

- **Parent:** RB11-SYS-CTL-010
- **Source:** RBP-015-12; `components/rs_core/src/rs_knob.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_closed_at_power_on`

### RB11-HLR-CTL-040 — No old key

**The knob node shall throw away a key that the receiver has not read within 250 ms.**

- **Parent:** RB11-SYS-CTL-010
- **Source:** RBP-015-14; `components/rs_core/src/rs_knob.c`
- **Verification:** test
- **Derived:** no
- **Tests:** `test_unread_port_sends_nothing_old`, `test_late_key_is_not_sent`

Tested with a pretend port. **Not met by the chip's own USB buffer**: one packet of up to 64 bytes stays there until somebody reads, and
it cannot be emptied. RB-01 is to drop the first second after it opens a port (RBP-015-24). To be seen on the bench.
