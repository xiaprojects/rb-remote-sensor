# Architecture

Built, except where a phase is named: [PLAN.md](PLAN.md) has the state of each part, and what has not
run on hardware yet.

## Data flow

```
I2C chips -> sensor plugins -> AHRS / compass / air data -> sentences -> USB -> RB-01
                                        ^
                       settings (NVS), commands (USB in)
```

One loop at 20 Hz, the rate every ported filter constant assumes, on one thread: no locks.
`rs_node.c` is that loop and is pure, so the host tests run exactly what the firmware runs.

## Layers

| Component | Contents | ESP-IDF headers |
|---|---|---|
| `components/rs_core` | drivers over a bus interface, plugin registry, AHRS, compass, air data, calibration logic, sentence formatting, publish rules | **none** (host tested) |
| `components/rs_platform` | I2C bus, USB link, NVS, clock, LED, watchdog | yes, kept thin |
| `main` | `app_main`: boot, template selection, tasks | yes |

rb-esp keeps logic, globals and rendering together in one component, and its docs call extracting
a pure seam the first step in testing anything. Here the seam exists from the start. This is the one
structural difference from rb-esp; `../rb-ems-esp32` uses the same split.

```
main/                       app_main.c, app_ems.c, app_knob.c, app_sim.c, BuildMachine-Template-*.h
components/rs_core/         pure C
components/rs_platform/     ESP-IDF glue
components/rs_sim/          simulated GY-91, thermocouples and flight, BENCH and tests only
test/host/                  CMake + Unity, scripted I2C bus, fixtures, rb11_sim (a node on the PC)
tools/rb11.py               PC monitor and command sender
tools/test_commands.py      test of every $RBCMD on a flight simulator board
BuildMachine.sh             builds templates into merged images
```

## The EMS model

`rs_ems` is a second node next to `rs_node`: same loop, same USB link, none of the same sensors. `rs_tc` is its one
driver, over an SPI interface instead of the I2C one. A template with `RS_EMS_SELECT` builds it (`app_ems.c`). Each loop
reads one probe, so a probe is read once a second.

| A thermocouple value is sent only while | |
|---|---|
| the chip answers as itself | MAX31856: untouched registers as at power-on, read together with the value. MAX31855: reserved bits 0 |
| it reports no fault | open, shorted, out of range |
| it has settled | MAX31856: 3 s after being set up, for its open probe test |
| the value is plausible | -70 to 1372 °C; OAT -70 to 70 °C |

## The knob model

`rs_knob`, no sensors. A template with `RS_KNOB_PINS` builds it (`app_knob.c`). Its two halves run at two rates: a timer reads the
contacts every millisecond and turns them into keys, and a loop of 10 ms turns the keys into `$RBCMD,NAV` lines and throws away
what the master did not read in time.

## Sensor plugins

One chip, one file, one line in the registry (`rs_registry.c`). The interface is `rs_driver_t` in
[rs_sensor.h](../components/rs_core/include/rs_sensor.h): `probe`, `init`, `read`. Magnetometers keep
rb-esp's `rb_mag_driver_t` (`RB_Mag.h`), the same shape, so those files stay comparable with rb-esp.

To add a chip: write `rs_<kind>_<chip>.c`, add it to the list with its switch in `rs_config.h`, test it on a scripted bus. The rules:

- **Identify before writing.** `probe` only reads. Chips share addresses, e.g. a QMI8658 and some
  battery chargers at `0x6B`.
- `read` returns OK, no new data, or an error. An error never leaves a usable-looking sample.
- Samples are in SI-like units and the **chip** frame: g, deg/s, µT, Pa, °C. Mounting is applied
  once, above the drivers.
- After 5 failed reads in a row the chip is given up and probed again every 5 s.
- **Read the configuration back with each sample.** A chip that resets by itself answers with its
  default scale, or with old data.
- Plugins are compiled in; the first chip that answers is used. There is no runtime loading on a C3.

## Frames and signs

Drivers output the chip frame. `RS_IMU_AXES` in the template, or the mapping stored by `$RBCMD,AXIS`, says which IMU axis points to the right
wing, the nose and up; a mounting that is not right-handed is refused. The compass works in **body
FRD** (X nose, Y right wing, Z down) and has its own mounting number, 0 for a GY-91 fitted like the
default: the AK8963 axes are then exactly FRD. Change one and the other must follow (`MAGMOUNT`, or a
swing). Roll is positive right wing down, pitch positive nose up, heading 0-360 clockwise.

The ported filter uses another frame (x right wing, y nose, z up), and the sentence uses a third
(`ax` is the normal axis). Each conversion lives in one function with a host test for its signs.

## Validity

Each output has its own rule, evaluated at publish time. Any failure withholds it.

| Output | Sent only while |
|---|---|
| `$RBATT` | IMU sample under 100 ms old, gyro bias accepted, gyro within its range, 3 s within 5° of the direction of gravity (any load from 0 to 2 g), values finite and in range |
| fields 1-2 (roll, pitch) | the GPS has corrected them for 10 s without a break. Both or neither |
| fields 13-16 (compass) | compass calibrated and not being calibrated, sample gate passing, attitude valid. With `RS_MAG_BEFORE_CAL` (on) 13-15 also before that, normalised with the axis ranges |
| `$RBAIR` | barometer online and fresh, pressure plausible, vertical speed filter settled |
| `$RBAIR` field 5 (airspeed) | pitot read in the last second, zero offset taken |

**Gyro bias after an in-flight reset.** The node calibrates again and is silent until a 5 s window is
accepted. The window accepts up to 15 deg/s as the offset of the sensor, so a smooth steady turn could be
taken for one. With a GPS fix above 55 km/h the window starts again while the track turns by more than
1 deg/s. Without a GPS this is an open limit (PLAN Q11).

**The attitude needs the GPS in flight**, so without it roll and pitch are empty. In a coordinated turn the accelerometer points along the
aircraft's own vertical. At the RB-02's gain the filter follows it at about 9 deg/s, faster than most
turns begin, so without a correction the horizon shows **level from the start of the turn**, not after
minutes. The GPS acceleration along and across the track removes the error. Simulated, 180 km/h, steady
turn, shown bank:

| Real bank | No GPS | 1 Hz GPS |
|---|---|---|
| 10° | 0° | 10.0° |
| 20° | 0° | 20.0° |
| 30° | 0° | 30.0° |
| 45° | wanders, 12° to 72° | 45.0° |

Simulated means an ideal GPS without wind. Wind changes ground speed and track, so expect more error in
flight. The acceleration is dropped 3 s after the last fix.

"Corrected" means a fix at most 3 s old, `GPSCOMP` on, and a track if the aircraft moves faster than 10 km/h. Slower than that
the GPS corrects nothing: the speed and track of a receiver at rest are noise.
The 10 s (`RS_TILT_SETTLE_MS`) are for a fix that comes back in a turn. Simulated, 25° of bank, the first
roll shown would be wrong by 19° after 2 s, 2.2° after 4 s, 0.2° from 6 s on.

Only `RS_GNSS_BENCH` sends them without a fix; the build fails if a template with real sensors uses it.

## Redundancy and quorum

Future work, in RB-01. This repo starts by giving RB-01 one more probe.

A vote only helps between sources that fail independently. Two chips on one node share its
power, I2C bus, USB cable and firmware, so **the vote belongs in the master**. The node's part is
to be one honest voter: fresh data or silence.

RB-01 cannot vote today. It has one `RB-SERIAL` source and switches when a source *stops*; it does
not detect one that is *wrong* (`../roastbeef/docs/tech-debt/attitude-source-priority.md` §9). Two
nodes feeding it now would interleave as if they were one. See PLAN Phase 7.
