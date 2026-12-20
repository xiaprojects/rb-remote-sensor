# Tutorial: calibrate an RB-11 and connect it to an RB-01

From a flashed node to heading, roll and pitch on an RB-01. About 15 minutes. Written for the `GNSS-USB` image with a GY-91, the
combination that was tested on 2026-12-20. **Not for flight yet.**

You need a PC with this repository and Python 3, the node on a USB cable, and a compass you trust. `PORT` below is the node's
serial port, for example `/dev/ttyACM0`.

## 1. Look at the node

Stop RB-01 if it uses the node: two programs on one port each get half of the data. Then:

```sh
tools/rb11.py PORT
```

Leave the board still. After 10 to 15 seconds the values appear. If it is moved meanwhile, the node starts
again and needs 10 seconds more.

Check that the messages name your chips, for example `MAG: AK8963 at 0x0C` and `MAG: self test ok`.
`MAG: not found` on a GY-91 usually means a board with an MPU-6500, which has no compass.

**Roll and pitch show `-` here, and that is right.** With the `GNSS-USB` image they need the GNSS data that RB-01 sends. The compass
calibration works without it.

## 2. Hold it the right way

The board must be fitted, or held, with the **components up** and the **Y arrow of the MPU to the nose**. If yours has to be fitted
another way, set the mapping first ([step 6](#6-if-the-board-is-fitted-another-way)).

Stay away from the PC, steel tables, speakers, magnets and cables that carry current.

## 3. Calibrate the compass

```sh
tools/rb11.py PORT --send MAGCAL,GROUND && tools/rb11.py PORT
```

The second command shows the live values and the result. Then, without hurry:

1. Bank the board about **30° to the right**, and turn it through **one slow full circle**, about 30 seconds.
2. Bank it about **30° to the left**, and turn it through one more slow full circle.

Nothing else: no turning over, no tipping the nose up and down, no going back. The node has room for about two and a half circles of
movement, and what you waste is missing at the end. Below 15° of bank nothing is counted. Faster than 250°/s, the attitude stops.

**When the compass value shows a number, the calibration succeeded** and is already stored. The result is also a message, sent once:

```
info MAG: half axes 33.1 30.8 34.5; centre -3.7 24.4 -20.7 uT
info MAG: calibration OK 1.35
```

`1.35` is the error of the fit in percent; over 4 is refused. The three half axes should be close to each other.

| Message | What to do |
|---|---|
| `calibration OK` | go on |
| `LOW COVERAGE` | a circle was not complete, or there was too much other movement. Again, only the two circles |
| `RESIDUAL HIGH` or `IMPLAUSIBLE` | metal or a magnet nearby, or a weak axis. Again, somewhere else |
| `X`, `Y` or `Z AXIS NOT MOVING` | that axis of the chip is dead: change the board |
| `axes very unequal; normalised: check the heading` | accepted, but do step 4 with care, or calibrate again |

After a refusal there is no compass value until a calibration succeeds. `MAGCAL,CANCEL` brings the previous one back.

## 4. Check the heading

Lay the board level and point its nose to north, east, south and west with your reference compass. Read the compass value each time, not
too close to the reference: the two disturb each other.

The same error everywhere is a board that is turned a little: if the node reads 5° too little, `--send MAGOFS,5`. An error
that changes with the direction is a bad calibration: go back to step 3.

## 5. Keep a copy

```sh
tools/rb11.py PORT --send CALIBRATION
```

```
info MAG: CALIBRATION=-3.65;24.37;-20.67;33.08;30.76;34.47;0
info AXIS: CALIBRATION=1;2;3;2;1;-3;0.00;0.00
```

Save the two lines with the node's serial number. **Do it before every new calibration**: a new one replaces the old. To put them back, send each
one in quotes:

```sh
tools/rb11.py PORT --send 'MAG,CALIBRATION=-3.65;24.37;-20.67;33.08;30.76;34.47;0'
tools/rb11.py PORT --send 'AXIS,CALIBRATION=1;2;3;2;1;-3;0.00;0.00'
```

These are the numbers of one board in one place. **Do not copy them to another board**: they only show the form. The meaning of each is in
[protocol.md](protocol.md#reading-and-writing-the-calibration).

The calibration survives a power-off and a firmware update.

## 6. If the board is fitted another way

The first three numbers of `AXIS` say which IMU axis points to the **right wing**, the **nose** and **up**; the next three say it for
the magnetometer. 1 is X, 2 is Y, 3 is Z, with a minus if it points the opposite way. On a GY-91:

| Fitted | Command |
|---|---|
| components up, Y to the nose | `AXIS,CALIBRATION=1;2;3;2;1;-3;0;0` |
| components up, Y to the tail | `AXIS,CALIBRATION=-1;-2;3;-2;-1;-3;0;0` |
| components up, Y to the right wing | `AXIS,CALIBRATION=2;-1;3;1;-2;-3;0;0` |
| components up, Y to the left wing | `AXIS,CALIBRATION=-2;1;3;-1;2;-3;0;0` |
| components down, Y to the nose | `AXIS,CALIBRATION=-1;2;-3;-2;1;3;0;0` |

Only the first was used with a board really fitted that way; the others are checked against the firmware. After a change the node is silent for about 12 seconds, so keep it still. Then **check every sign by hand**: right wing
down gives a positive roll, nose up a positive pitch, and turning right makes the heading grow. A wrong sign is a wrong attitude.

## 7. Connect it to RB-01

### Give the node its port name

RB-01 reads the node on one of its serial outputs, `/dev/serialout_nmea0`. A C3 does not get that name by itself. Worse, RB-01's own rules call it
`/dev/serialin`, and without a better receiver RB-01 may open it as its GPS.

On a bench PC a link is enough. It is gone after a restart, and it follows the port number, not the node:

```sh
sudo ln -s /dev/ttyACM0 /dev/serialout_nmea0
```

On an RB-01, use a udev rule in a file read after `10-stratux.rules`, for example `/etc/udev/rules.d/20-rb11.rules`, with
the serial number of your node (`udevadm info -a -n PORT | grep serial`):

```
SUBSYSTEM=="tty", SUBSYSTEMS=="usb", ATTRS{idVendor}=="303a", ATTRS{serial}=="AA:BB:CC:DD:EE:FF", SYMLINK="serialout_nmea0"
```

The single `=` after `SYMLINK` also removes the name `serialin`. **This rule has not been tried yet**: after it, check that
`ls -l /dev/serialout_nmea0` shows the node and that `/dev/serialin` does not.

### Settings

In the RB-01 settings:

| Page | Setting | Value |
|---|---|---|
| Receiver, Serial Outputs, `/dev/serialout_nmea0` | speed | `115200 baud` |
| | output | `FLARM NMEA (default)`: it carries the GNSS data to the node |
| | input | `Input: $RBATT (RB-02 attitude)` |
| AHRS, Attitude Source | 1st Source | `Internal IMU` |
| | 2nd Source | `RB-02 serial` |
| | RB-02 Device | **empty**: the serial output is already the input |

The same in `stratux.conf`, from a working RB-01:

```json
{
  "SerialOutputs": {
    "/dev/serialout_nmea0": {
      "DeviceString": "/dev/serialout_nmea0",
      "Baud": 115200,
      "Capability": 8,
      "DumpFile": "",
      "InputProtocol": 1
    }
  },
  "AttitudeSourcePriority": ["INTERNAL", "RB-SERIAL"],
  "AttitudeSerialInDevice": "",
  "AttitudeSerialInBaud": 115200
}
```

These are only the keys that concern the node: change them in your file, do not replace it. With a path in `DumpFile` RB-01 writes every byte it
receives to that file. It helps to find a fault; leave it empty in normal use, because the file only grows.

With this order the RB-11 is the **backup**: RB-01 uses its own IMU, and goes to the node at once if that fails. To see the node at work on the bench, make
`RB-02 serial` the 1st Source, and put it back afterwards.

### Check

1. RB-01 has a GNSS fix of its own. The node uses it.
2. About 10 seconds after the fix, or after the node starts, RB-01's Sensors page shows `RB-SERIAL` as working.
3. Bank and pitch the node by hand: the signs must agree with step 6.

| On RB-01 | Cause |
|---|---|
| nothing from `RB-SERIAL`, alert `attitude-serial-feed` | port name, `InputProtocol` not `1`, or another program on the port |
| alert `attitude-serial-tilt`: heading and G, but no horizon | no GNSS fix, or the output is not `FLARM NMEA` |
| no heading | not calibrated, or the last calibration was refused: step 3 |
| RB-01 has a wrong or no GPS | it opened the node as its GPS: see the port name above |

Use RB-01's heading from the node only **after** step 3: RB-01 also makes one from a node that is not calibrated, and it is wrong.

Never connect the node to an RB-09: without a fix it would show a level horizon.

## 8. In the aircraft

What you did on the bench does not include the aircraft's own steel and currents. After the node is fitted, calibrate again and check the heading again.
In flight `MAGCAL,START` is the one to prefer; see [installation.md](installation.md#3-calibrate-the-compass). It needs the node's GNSS fix, so with the
`GNSS-USB` image RB-01 must be connected and sending, and `tools/rb11.py` cannot share the port with it. How to start it then is not solved yet; the
`GNSS-TTL` image does not have this limit.
