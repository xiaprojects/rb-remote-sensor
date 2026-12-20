# `$RBATT` for the remote heading: lost fix, magnetometer only, heading offset

**Status:** written 2026-12-19 from roastbeef, against the uncommitted working trees of both repos. Point 1 is done
in this repo. Points 2 and 3 are open.

Wire format: `../roastbeef/docs/integration/slave-nmea-display-format.md`. Receiver: `../roastbeef/main/attitudesource.go`
(`parseRBATT()`, `applyRBATT()`, `serialHeadingLocked()`), requirements RB-HLR-ATT-470 and -480.

## Why RB-01 needs the vector

The remote magnetometer is the backup of RB-01's own (owner, 2026-12-19). RB-01 computes

    heading = TiltHeading(pitch, roll in use in RB-01, fields 13-15)

and uses field 16 only without a vector, or when it has no roll and pitch from any source. The reason is the turn: a
node without a GNSS fix believes it is level, and corrects its compass for the wrong tilt.

Worst heading error over all headings, steady turn, dip 60° (central Italy is about 59°), computed with the same
formula as `RB02_Compass_TiltHeading()`:

| True bank | Field 16, node believes 0° | RB-01, 3D-calibrated vector | RB-01, **level-calibrated** vector |
|---|---|---|---|
| 5° | 8.7° | 0° | 0.2° |
| 15° | 27.7° | 0° | 2.7° |
| 30° | 89° | 0° | **14.6°** |
| 45° | 180° | 0° | **52°** |

The last column is point 3b.

## 1. No roll and pitch without a GNSS fix: done

`tilt_valid()` and `gps_corrects()` in `rs_node.c`: fields 1-2 are empty without a fix, when moving without a track and
with `GPSCOMP,0`; they come back after `RS_TILT_SETTLE_MS` (10 s) without a break. The cases are in
[protocol.md](../protocol.md#rbatt-without-roll-and-pitch). Tests `test_no_fix_no_roll_and_pitch` (UART and USB) and
`test_no_gnss_has_no_roll_and_pitch` pass.

Remaining, all known:

- **Up to 3 s of wrong horizon.** A receiver that goes silent, rather than sending status `V`, is noticed after
  `RS_GPS_FRESH_MS` = 3 s. Until then the filter uses the last `along` and `right`: right if the turn goes on, wrong if
  it has just begun or ended. A shorter limit would drop out with a 1 Hz receiver that misses two fixes.
- **20 s to come back.** The 10 s here and RB-01's own 10 s return rule add up when another source took over.
- **Not on hardware:** unplug the antenna, then the receiver, in a steady bank on the bench.

## 2. A node that has only its magnetometer

### Today

Without a valid attitude the node sends no `$RBATT` at all, for two separate reasons:

1. `rs_node_step()` calls `send_attitude()` only `if (valid && ...)`.
2. `rs_compass_step()` calls `RB02_Compass_Invalidate()` when `!att->valid`, so `rs_compass_field()` has nothing to give
   even if the sentence were sent.

So a dead IMU takes a working compass with it, and a board with only a magnetometer is useless to RB-01.

### Sentence

Fields 1-6 **all** empty, 13-15 filled, 16 and 18 empty:

    $RBATT,,,,,,,,,,,,,21.50,-1.25,40.75,,,*hh

RB-01 rejects the sentence if only some of 3-6 are filled, or if 1-6 are empty and the vector is missing. Fields 7-9
(gyro) are ignored; leave them empty.

| Node state | Sentence |
|---|---|
| attitude valid, GNSS corrects | complete |
| attitude valid, GNSS does not correct | 1-2 empty |
| attitude not valid (no IMU, IMU dead, gyro calibration, 3 s settling), vector valid | **this form** |
| attitude not valid, vector not valid | nothing |

Field 16 must stay empty in this form: there is no tilt to compute it with.

### Changes

1. **`RB02_Compass` or `rs_compass`: a vector without a heading.** The path raw → calibration → mounting →
   `body[3]` needs no tilt with a 3D calibration. Keep a separate validity for it (say `body_valid`); do not pass
   pitch = roll = 0 into `RB02_Compass_Update()`, for two reasons:
   - it would set `heading` and `valid`, a flat compass that looks like a compensated one;
   - the 20° jump check (`RB02_COMPASS_JUMP_DEG`) works on the heading. Without tilt the heading swings with the bank,
     so a brisk roll would be held as a spike.

   The checks on the raw sample (frozen, stuck axis, norm, spike: `RB02_Compass_GateCheck()`) do not need tilt and must
   stay. If a jump check is wanted, compare the angle between successive vectors instead.
2. **`rs_sentence.c`:** a `hide_inertial` next to `hide_tilt`, or a formatter of its own. `rs_attitude_t` values that are
   not sent must not be range-checked: today a NAN roll drops the whole sentence.
3. **`rs_node_step()`:** send every `RS_ATTITUDE_EVERY` loops if the attitude **or** the vector is valid. RB-01 drops the
   heading 1 s after the last sentence, so stopping stays the way to say "unknown".
4. **A level calibration cannot use this form:** see 3b.

### Limits

- **GY-91: no gain if the MPU dies.** The AK8963 sits behind the MPU-9250's bypass. This form helps there only during
  the gyro calibration and settling. It needs a magnetometer on the I2C bus itself (QMC5883, HMC5883L, MMC5883MA).
- **Such a board cannot calibrate itself.** `START` and `GROUND` bin the samples by bank and by a heading that turns with
  the aircraft (`-att->yaw`), the swing and `LEVEL` check the tilt, and all of it comes from the IMU. A stored
  calibration keeps working after the IMU dies, so the first step covers "IMU lost". A board built without an IMU
  needs a decision (below).

### Effect on RB-01's alerts

A node whose IMU died keeps talking, so `attitude-serial-feed` is not raised any more. `attitude-serial-tilt` is raised
only while RB-01 has no attitude from any source. While another source works, the loss of the backup horizon shows only
on RB-01's Sensors page.

## 3. The vector must carry every correction

### 3a. Heading offset

`rs_compass_field()` sends `compass.body`, documented as "no headingOffset", and adds `heading_offset` (set by `MAGOFS` and
`MAGALIGN`) only to field 16. RB-01 does not use field 16 when it has a vector, so the correction is lost in full: a
node aligned with `MAGOFS,5` gives RB-01 a heading 5° wrong.

Rotate the vector that is sent about the body Z axis (down) by the offset `d`:

    x' =  x cos d + y sin d
    y' = -x sin d + y cos d
    z' =  z

Sign check: nose to magnetic north, x = 1, y = 0, gives y' = -sin d, and heading = atan2(-y', x') = +d.

This differs from adding `d` to the heading as soon as the aircraft banks:

| Bank | Largest difference, d = 5° | d = 10° |
|---|---|---|
| 0° | 0 | 0 |
| 15° | 2.4° | 4.8° |
| 30° | 5.0° | 10.0° |
| 45° | 7.6° | 15.3° |

The rotation is the right one if the offset stands for a node fitted turned about the vertical axis, which is what
`MAGALIGN`, done wings level, measures. In that case it is field 16, the RB-02 code, that has the error in the table while
banked. If the offset instead hides an iron disturbance, neither is right and the calibration should be redone.
`mount_skew_deg` is already in the mounting matrix and needs nothing.

Where: rotate in `rs_compass_field()` only. `compass.body` also feeds the ported tests and should stay as rb-esp has it.
The RB-02 has the same loss and the same level-calibration case: `RB02_CompassService_Field()` (rb-esp `2bb67c4`) also
sends `body` without the offset. It matters only where an RB-02 backs up RB-01's heading, and needs its own change there.

### 3b. Level calibration

Not in the first request; found while working out the numbers above.

After `MAGCAL,LEVEL` (`cal_level` = 1) the chip's vertical axis is not used. `RB02_Compass_BodyField()` computes
`body[2]` from the dip **and the node's own roll and pitch**. The vector is then no longer a measurement independent of
the attitude, which is the property RB-01 relies on:

- roll and pitch valid: the vector is right;
- roll and pitch hidden (no fix): `body[2]` is made with a level attitude while the aircraft banks. RB-01 combines it with
  its own correct bank and gets the last column of the first table: 15° wrong at 30° of bank, 52° at 45°;
- no IMU: `body[2]` cannot be computed at all.

Proposed: with `cal_level`, leave 13-15 **empty** whenever roll and pitch are not sent, and keep field 16. RB-01 then uses
field 16 only after 3 s with a turn rate under 1 deg/s, where the error is small. A node meant to back up RB-01's
heading should be calibrated with `START` or `GROUND`; say so in [installation.md](../installation.md).

## Tests to add

| # | Test | Expected |
|---|---|---|
| 2 | kill the IMU, standalone magnetometer, 3D calibration stored | this form at 10 Hz, vector within 0.1° of the truth while the model banks 45° |
| 2 | the same, magnetometer dead as well | silence within 1 s |
| 2 | not calibrated, or a calibration running | no sentence |
| 2 | roll at 60 deg/s | no sample held as a spike |
| 2 | boot | this form during the gyro calibration, then the normal one; never some of 3-6 filled |
| 3a | `MAGOFS` 5, -5, 180, level, every 30° | heading from fields 13-15 equals field 16 before smoothing |
| 3a | truth model with the chip turned 5° about Z, `MAGOFS` to match, bank 30° | heading from 13-15 and the true tilt within 0.1° |
| 3b | `cal_level`, fix lost | 13-15 empty, 16 filled |
| 3b | `cal_level`, fix present, bank 30° | vector present and right |

Across the two repos: feed the output of `rb11_sim` to RB-01's `handleAttitudeSerialLine()`.

An RB-09 must not be connected to a node that sends these forms: it reads empty fields as 0 (PLAN 7.5).

## Order

3a and 3b first. They are small, and without them the remote heading is wrong with no sign of it. Then 2, which adds a
case that today is only silent.

## For the owner

| # | Question | Proposed |
|---|---|---|
| 1 | Is the heading offset a turned sensor (rotate the vector) or a number added to the heading? | rotate |
| 2 | Level calibration without a fix: vector empty? | yes |
| 3 | A board with no IMU at all: how is it calibrated? | not supported at first. Later, with RB-01's own `$RBATT` as the reference, which it already sends on that line; today the node must ignore it |
| 4 | Should RB-01 alert when the backup horizon is lost while its own attitude works? | no, Sensors page only |
