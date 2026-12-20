# Protocol: what the node sends

**The reference is `../roastbeef/docs/integration/slave-nmea-display-format.md`.** This file covers
only how the node fills it and how RB-01 reads it. Checked against roastbeef `69f85ffa` and
rb-esp `2bb67c4` on 2026-12-19. If they disagree with this file, they win.

## Link

USB serial, ASCII, `$…*hh\r\n`, `hh` the XOR of the bytes between `$` and `*`. The checksum is
mandatory. Baud rate is irrelevant on native USB.

| Sentence | Rate | RB-01 drops the source after |
|---|---|---|
| `$RBATT` | 10 Hz, or as `ATTRATE` asks: 2 to 20 | 1 s |
| `$RBAIR` | 2 Hz | 2 s |
| `$RBDIA` | at the start, on a change, a report every 10 s | not used |
| GNSS, from the GPS port | as the receiver sends them | not used: see below |

After a dropout RB-01 waits for 10 s of healthy data before returning to a source higher in its
list.

## `$RBATT`

`$RBATT,roll,pitch,yaw,ax,ay,az,gx,gy,gz,,,,mx,my,mz,compass,,turnrate*hh`

| # | Field | Node sends | RB-01 uses it |
|---|---|---|---|
| 1, 2 | roll, pitch (deg) | filter output; both empty without a GNSS fix, see below | yes |
| 3 | yaw (deg), **grows turning left** | filter yaw: arbitrary origin, drifts | no |
| 4 | `ax` (g), normal axis | load factor, +1 at rest | yes: G |
| 5 | `ay` (g), lateral | + ball left | yes: slip = atan2(ay, ax) |
| 6 | `az` (g) | longitudinal | range check only |
| 7-9 | gyro (deg/s) | bias-corrected | no |
| 10-12 | GPS acceleration | empty | no |
| 13-15 | magnetic field (µT), body FRD | calibrated, or empty ([before a calibration](#the-field-before-a-calibration)) | yes: its heading, with the roll and pitch it has in use, even when field 16 is empty |
| 16 | compass (deg magnetic) | tilt-compensated, or empty | only without 13-15, or without a roll and pitch |
| 17 | filter beta | empty | no |
| 18 | turn rate (deg/s), **negative turning right** | rate of field 3 | yes |

Fields 3-6 must be numbers, and 1-2 both numbers or both empty, or RB-01 rejects the sentence. Empty is the only way to say
"unknown" for 13-16: a `0` in field 16 can read as north.

## `$RBAIR`

`$RBAIR,static,qnh,oat,vs,ias,wind,winddir*hh`

| # | Field | Node sends | RB-01 uses it |
|---|---|---|---|
| 1 | static pressure (inHg) | hPa / 33.8639 | yes: pressure altitude |
| 2 | QNH (inHg) | empty: a node has no altimeter setting | no (an RB-09 needs it) |
| 3 | OAT (°C) | empty unless a real outside probe is fitted | no |
| 4 | vertical speed (ft/min) | filtered | yes, **mandatory** |
| 5 | airspeed (km/h) | pitot, or empty | **no** |
| 6, 7 | wind | empty | no |

## `$RBDIA`: messages

`$RBDIA,level,component,text*hh` (owner, 2026-12-20). New here, not yet in roastbeef's format document; made so that other
devices can use it too.

| # | Field | Values |
|---|---|---|
| 1 | level | `0` info, `1` warning, `2` error |
| 2 | component | `SYS`, `I2C`, `ACC` (accelerometer and gyro), `MAG`, `BARO`, `PITOT`, `ATT`, `GNSS`; on an EMS node the probe, as `EGT1`. 1 to 5 capitals or digits |
| 3 | text | for a person, up to 62 characters. A comma is sent as `;`, so it is always one field |

```
$RBDIA,0,I2C,0x68 MPU-6500 (no compass)*hh
$RBDIA,1,I2C,0x68 not recognised; ID 00=00 75=68 D0=00*hh
$RBDIA,2,ACC,not found*hh
$RBDIA,1,ATT,none; settling; accelerometer 1.11 g*hh
```

- **For a person only.** No master may take from it whether data is valid: that is the presence of `$RBATT` and the others.
  The text can change at any version.
- A sensor node scans the I2C bus every 10 s, then sends one line for each chip that answers, for each sensor missing, and
  for the state of the attitude. An unknown chip where an IMU or a barometer can be is listed with its ID bytes.
- At power-on a magnetometer that can (HMC5883L, AK8963) tests itself against its own field, and `MAG` gives the count of each axis.
  A failure is only reported; it does not switch the compass off.
- An EMS node reports a probe when its state changes.
- It gives way to the other sentences when the host does not read. RB-01 (`handleAttitudeSerialLine`) and an RB-09
  (`RB09_Slave_ParseData`) skip names they do not know: read in their code, not tried.

## `$RBCYL` and `$RBEMS` (EMS model)

```
$RBCYL,cht1,cht2,cht3,cht4,egt1,egt2,egt3,egt4*hh     1 Hz, whole °C
$RBEMS,,,,,,oat,,,,*hh                                 1 Hz, whole °C
```

The two sentences RB-01 sends to an RB-04, in the same field order (`../roastbeef/main/ems.go`). A probe that is open,
shorted, missing or implausible leaves its field **empty** in the same second. With no probe left in a sentence, it stops.
Beside `$RBDIA` an EMS node sends nothing else, and takes only `TCCAL` and `RESET,ALL,<serial>`.

- **RB-01 does not read them today.** It takes engine data only over HTTP (`/setEMS`), and its serial input parses `$RBATT`
  and `$RBAIR` only (PLAN 9.4).
- **An RB-04 reads an empty field as 0** (rb-esp `2bb67c4`, `parse_int_token`): a lost probe shows 0 °C, and `$RBEMS` sets
  RPM and pressures to 0.
- Each value is `celsius * scale + offset`, the calibration of that installation:
  `$RBCMD,TCCAL,<probe>,<scale>,<offset>`, probe `EGT1`-`EGT4`, `CHT1`-`CHT4` or `OAT`, scale 0.5 to 1.5, offset -100 to
  100 °C. Absolute, stored, 1 and 0 until set ([installation.md](installation.md#6-ems-model-calibrate-the-probes)).
  `TCCAL` is new here, not yet in rb-esp's command document.

## GNSS passthrough

Every sentence of the GPS receiver with a good checksum is sent on **unchanged**: RMC, GGA, GSA, GSV, TXT and the
rest, with any satellite talker (`G?`, `BD`, `QZ`), also when there is no fix. This is how to see the state of the
receiver: they carry their own status, so here "no fix" is said and not just silent. No GNSS sentences at all means no
receiver, a wrong wire, or the baud rate still being searched for.

`tools/rb11.py PORT` sums them up, for example `gnss 3D fix, used 9 of 16 in view, hdop 0.92, best 46 dB`; `--gnss` prints
each one.

- Anything else on the GPS port is dropped, above all `$RB...`. What the master sends is never echoed.
- Sentences over 82 characters are dropped (a u-blox sends them only in its high-precision mode).
- They give way to `$RBATT` and `$RBAIR` when the host does not read.
- On the attitude input RB-01 ignores them. **But until the udev rule exists RB-01 may open the node as its GPS**, and
  now it would find a working one there.

## GNSS from the master (`GNSS-USB` build)

The node takes RMC from the line that also carries `$RBCMD`, with the same rules as from a receiver: good checksum,
status `A`, at most 3 s old. RB-01 sends `$GPRMC` once a second when the node is on a serial output port with
`InputProtocol` `1` (below). With RB-01's own GPS the two units share one receiver: if it fails, both lose it.

With the other builds GNSS sentences from the master are ignored, so that two receivers never mix.

## `$RBATT` without roll and pitch

Fields 1 and 2 are **both empty** whenever the GPS does not correct them (owner, 2026-12-19): without it a steady turn
shows as level ([architecture.md](architecture.md#validity)). The rest is sent as usual.

| | Roll and pitch |
|---|---|
| `NOGNSS` build | never |
| GNSS builds, no fix since power-on | empty, until a fix has lasted 10 s |
| fix lost, receiver says so (status `V`) | empty at once |
| receiver silent, or the master stops sending | empty 3 s after the last fix |
| faster than 10 km/h without a track, or `GPSCOMP,0` | empty |
| any of these over | back after 10 s |

The compass still uses the node's own roll and pitch to correct for tilt, so then **in a turn the heading is wrong
too**; it is good in straight flight.

What a master does with it:

- **RB-01 with RB-HLR-ATT-470** (not committed yet on 2026-12-19, on top of `ba56ecbe`): never takes it for an attitude and
  leaves `RB-SERIAL` at once. While no other source is healthy it shows G, slip, turn rate and compass, and raises
  `attitude-serial-tilt` after 3 s. Its own 10 s wait comes after the node's, so it returns to `RB-SERIAL` about
  20 s after the fix if another source took over.
- **An older RB-01** rejects the whole sentence and raises `attitude-serial-feed`. `$RBAIR` works.
- **RB-09 (rb-esp `2bb67c4`): never connect it.** It reads an empty field as 0 and shows a **level horizon**.
- **RB-02** (rb-esp `2bb67c4`) uses only the compass of `$RBATT`, so nothing changes.

## What works with RB-01

| Node carries | Result in RB-01 |
|---|---|
| IMU and GNSS fix | backup attitude, slip, G, turn rate |
| IMU + magnetometer | the same, with magnetic heading **while the node is the attitude source** |
| barometer | backup pressure altitude and vertical speed |
| barometer alone | works, but with `RB-SERIAL` listed RB-01 raises `attitude-serial-feed`: it expects `$RBATT` |
| magnetometer alone | **nothing**: a node without an IMU sends no `$RBATT` |
| pitot | **nothing**: field 5 is not read |
| two nodes | **do not**: both feed the one `RB-SERIAL` source, interleaved |

So the remote magnetometer (purpose 3) needs an IMU next to it, and helps only while the node
supplies the attitude. Using it to correct RB-01's own heading needs a roastbeef change (PLAN
Phase 7).

## Connecting to RB-01

The ESP32-C3's built-in USB always identifies as `303a:1001`. **RB-01 takes that ID for a GPS
tracker**: `debian/10-stratux.rules` links it to `/dev/serialin`, which `main/gps.go` may open as
the GPS. The C3 cannot change the ID. The fix is a udev rule on RB-01 that matches the node's USB
serial number (its MAC address) and gives it a stable name. It needs the owner's agreement, since it
lives in roastbeef (PLAN Phase 2).

Settings on RB-01:

1. Add `RB-SERIAL` to `AttitudeSourcePriority`.
2. Give it one input, not both: `AttitudeSerialInDevice` = the node's device, or a serial output
   port with `InputProtocol` `1`.

The second form also sends RB-01's NMEA to the node, including `$GPRMC` **and RB-01's own
`$RBATT`**. The node must never echo or forward what it receives.

## Input to the node: `$RBCMD`

`$RBCMD,<command>[,<value>...]*hh`, the RB-02's remote command protocol. The reference is
`../rb-esp/docs/tech-debt/rbcmd-display-settings.md`. **It is a proposal dated 2026-12-18, not
implemented in rb-esp `2bb67c4`**, and nothing in roastbeef sends it yet. Whichever firmware
implements it first fixes the details for both, so agree changes there.

Rules: mandatory checksum, 82 characters at most, exact values, out of range is dropped, settings
are absolute so a repeat is harmless. Unknown commands are dropped silently.

| Commands for RB-11 | Use |
|---|---|
| `CAGE` | gyro calibration |
| `PANEL`, `FILT` | mounting correction, filters |
| `MAGCAL`, `MAGSWING`, `MAGMOUNT`, `MAGOFS`, `MAGVAR`, `MAGDIP`, `MAGFILT`, `MAGALIGN` | compass |
| `BAROADJ`, `IASZERO`, `IASFILT` | air data: pressure offset in Pa (-500 to 500), pitot zero and filter |
| `GPSBAUD`, `GPSCOMP` | GPS port, GPS compensation (off: roll and pitch empty; not stored, on again at power-on) |
| `ATTRATE,<hz>` | rate of `$RBATT`, 2 to 100. The node gives the highest of 20, 10, 5, 4, 2 not over it, and says which in `$RBDIA`. Not stored: 10 Hz at every power-on. New here, not yet in rb-esp's document |
| `CALIBRATION`, `MAG`, `AXIS` | read and write the compass calibration and the axis mapping ([below](#reading-and-writing-the-calibration)). New here, not yet in rb-esp's document |
| `RESET,ALL,<serial>` | clear the settings |

The display commands (`SCR`, `LIGHT`, units, arcs) do not apply and are dropped.

### Calibrating without a screen

The result is seen in `$RBATT`: **field 16 is empty until a calibration has succeeded**, and empty
again from the moment a new one starts. A good fit is applied and saved at once, with no `ACCEPT`. After
a rejected one it stays empty: start again, or `MAGCAL,CANCEL` brings the old calibration back.
The reason for a rejection is in `$RBDIA`, component `MAG`, after the fitted half axes and centre of the chip's X, Y, Z (µT).
The half axes must be 10 to 120 µT, or it is `IMPLAUSIBLE`. Unequal ones are normalised, with a warning when the largest is
over 1.6 times the smallest (rb-esp refuses those; `MAGCAL,LEVEL` still does here too).

```sh
tools/rb11.py /dev/ttyACM0 --send MAGCAL,GROUND   # then one full turn banked each way, over 15 degrees
tools/rb11.py /dev/ttyACM0                        # the compass value appears when it is done
```

#### The field before a calibration

Before and during a calibration, and after a rejected one, fields 13-15 carry the normalised field and field 16 stays
empty, so **field 16 filled** means calibrated (owner, 2026-12-20). The node keeps the smallest and largest reading of
each axis since the start, or since the last `MAGCAL` that started or deleted a calibration. It subtracts their middle, divides by
half the range, and scales the vector to 50 µT like the calibrated one. It sends nothing until each half range is 10 to 120 µT.
**The direction is rough until the board has been turned all ways**, upside down too, and gets better as it is turned. Nothing is stored.

RB-01 makes a heading of these values although field 16 is empty (PLAN Q15): do not use an uncalibrated node
with it until that has changed. `#define RS_MAG_BEFORE_CAL 0` in the template keeps the fields empty.

`MAGCAL,LEVEL` is one flat turn, then tilting 10-45° all ways. `MAGSWING,START` needs a `GROUND`
calibration; send `MAGSWING,MARK` while still on north, east, south, west, or end early with
`MAGCAL,ACCEPT`.

In flight, `MAGCAL,START` is the one to prefer ([reuse-map.md](reuse-map.md#calibration-procedures)): it needs a
GPS fix, takes samples only above 55 km/h, and wants the same turns as `GROUND`. `MAGALIGN` makes the heading
agree with the GPS track: wings level, above 55 km/h, no wind from the side, `MAGVAR` set before.

`GPSBAUD` is the rate tried **first**; the others follow if nothing readable arrives. `0` turns the port off.

### Reading and writing the calibration

Owner, 2026-12-20. `$RBCMD,CALIBRATION` asks; the node answers with two lines:

```
$RBDIA,0,MAG,CALIBRATION=-3.70;24.40;-20.70;33.10;30.80;34.50;0*hh
$RBDIA,0,AXIS,CALIBRATION=1;2;3;2;1;-3;0.00;0.00*hh
```

To write one, send it back with `$RBCMD` in place of `$RBDIA,0` and a new checksum:

```
$RBCMD,MAG,CALIBRATION=-3.70;24.40;-20.70;33.10;30.80;34.50;0*hh
$RBCMD,AXIS,CALIBRATION=1;2;3;2;1;-3;0.00;0.00*hh
```

| `MAG` | Value | Limits |
|---|---|---|
| 1-3 | centre of the chip's X, Y, Z (µT) | ±4912 |
| 4-6 | half axes of the chip's X, Y, Z (µT) | 10 to 120; from 5 with a level calibration |
| 7 | `1`: made with `MAGCAL,LEVEL`, else `0`. A level one also needs its `MAGDIP` | |

`MAG,CALIBRATION=` with nothing after it: not calibrated. It cannot be written; `MAGCAL,RESET` deletes a calibration.

| `AXIS` | Value | Limits |
|---|---|---|
| 1-3 | IMU: the chip axis that points to the **right wing, the nose, up**. 1 X, 2 Y, 3 Z, negative if reversed | right-handed |
| 4-6 | the same for the magnetometer | three different axes |
| 7 | turn of the magnetometer left after that, degrees (a `MAGSWING` finds it) | ±50 |
| 8 | heading offset, degrees (`MAGOFS`, `MAGALIGN`) | ±180 |

- All the values at once, exactly as many as above. A malformed line or a value out of its limits is dropped in silence,
  like any command. A mapping that is not possible is refused with `$RBDIA,2,AXIS`.
- What is written is used at once and stored, and the node answers with the two lines as they are now. A
  calibration in progress is cancelled.
- **Changing the IMU's axes stops `$RBATT`** until the gyro is calibrated again, so do it on the ground, held still. The same
  axes again do not.
- The stored axes take the place of `RS_IMU_AXES` in every later image, until `RESET,ALL`.
- The numbers are rounded to 0.01. A calibration belongs to one sensor board in one aircraft: another board needs its own.

```sh
tools/rb11.py /dev/ttyACM0 --send CALIBRATION
tools/rb11.py /dev/ttyACM0 --send 'AXIS,CALIBRATION=1;2;3;2;1;-3;0.00;0.00'   # quotes, for the ;
```

Not implemented, so dropped: `PANELSET` (its button is disabled in rb-esp too) and `ATTCOMP`.
