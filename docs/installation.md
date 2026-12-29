# Installing and calibrating an RB-11

For a first try on the bench, start with the [calibration tutorial](calibration.md).

**Draft.** Tried on the bench only, 2026-12-20. Not for flight yet.

An RB-11 sends attitude, heading and air data to an RB-01 over one USB cable. It has no screen: you check and
calibrate it from a PC with `tools/rb11.py`. Below, `PORT` is its serial port, for example `/dev/ttyACM0`.

## 1. Fit it

- Fix it rigidly, with the sensor board flat, components up. The **Y arrow of the MPU points to the nose**.
- Keep it away from steel, magnets, speakers and wires that carry current.
- Choose the image: `GNSS-TTL` with a GPS wired to the node (its TX to GPIO 7, and ground, 3.3 V signal only), `GNSS-USB`
  when RB-01 sends its own GPS data to the node, `NOGNSS` for neither. `NOGNSS` never gives roll and pitch.
- Put the barometer on the static line, or where no air blows on it.

**Roll and pitch need a GPS fix.** They appear 10 seconds after it and go away when it is lost; the other values stay.
Without GPS a steady turn would show wings level.

## 2. Check it on the ground

```sh
tools/rb11.py PORT
```

With `GNSS-TTL` the line also shows the GPS: wait for `3D fix`. `gnss -` means nothing arrives from the receiver: check its
wire. With the other images it is always `gnss -`.

Keep the aircraft still. Values appear after 5 to 10 seconds, when the gyro is calibrated. Roll and pitch stay `-` until the
fix, so do this **outdoors**, and with `GNSS-USB` connected to RB-01. Then check by hand:

| Do | Must show |
|---|---|
| nothing, aircraft level | roll and pitch near 0, `g` near 1.00 |
| right wing down | roll positive |
| nose up | pitch positive |
| turn right | `turn` negative |

If a sign is wrong, **stop**: the board is not mounted as the firmware expects. If only a few degrees are left with
the aircraft level, correct them with `--send PANEL,roll,pitch,yaw`, in whole degrees.

No values at all means the node has nothing it trusts. The reason is in the `$RBDIA` messages, which
`tools/rb11.py` prints; they repeat every 10 s.

## 3. Calibrate the compass

The compass value stays `-` until a calibration succeeds. A good one is stored by itself.

**In flight (preferred).** With a GPS fix, above 55 km/h, with a second person at the PC:

1. `tools/rb11.py PORT --send MAGCAL,START`
2. Fly one full turn to the right and one to the left, banked more than 15°.
3. The compass value appears: done.

**On the ground**, with the node in your hands: `MAGCAL,GROUND`, then the same two turns. What you calibrate
off the aircraft does not include the aircraft's own steel, so repeat it in flight.

If the value does not come back, the calibration was rejected: start again, or `MAGCAL,CANCEL` to go back to the old one.

Keep a copy of a good calibration: `--send CALIBRATION` prints two lines, and each can be sent back later in quotes, for
example `--send 'MAG,CALIBRATION=...'`.

To finish, set your local variation, east positive, then align in level flight with no crosswind:

```sh
tools/rb11.py PORT --send MAGVAR,3.5
tools/rb11.py PORT --send MAGALIGN
```

## 4. Pitot, if fitted

The zero is taken at power-on, so cover the pitot or keep it out of the wind. After a few minutes of warm-up,
`--send IASZERO` takes it again. It is refused in moving air. RB-01 does not show this airspeed yet.

## 5. Connect it to RB-01

RB-01 needs a rule that stops it from taking the node for a GPS, and `RB-SERIAL` in its attitude sources:
the settings are in the [tutorial](calibration.md#7-connect-it-to-rb-01). Connect **one** RB-11 only.

## 6. EMS model: calibrate the probes

Do it **after** the final wiring, with the same connectors and cables, next to an instrument you trust on the same point.
Repeat it for a probe whenever its connectors or wires change.

1. `tools/rb11.py PORT --send TCCAL,EGT1,1,0` starts from no correction.
2. Note both readings cold (node N1, instrument R1) and hot (N2, R2), each time when they are steady.
3. scale = (R2 - R1) / (N2 - N1), offset = R1 - scale × N1.
4. `tools/rb11.py PORT --send TCCAL,EGT1,0.93,0` with your values. It is stored at once.

The probes are `EGT1`-`EGT4`, `CHT1`-`CHT4` and `OAT`. The factors of an existing rb-ems-go installation (`r0`, `r0Offset`) can be
used as they are only if probes, connectors and wiring stay the same.

## 7. Knob model

`RB-11-C3-KNOB` has no sensor and needs no calibration. Wire it as in
[hardware.md](hardware.md#knob-model-one-knob-and-four-buttons). **Never tried on a board yet.** On the ground, with a PC:

1. `tools/rb11.py PORT` prints a line for each key. Turn left: `UP`. Turn right: `DOWN`. Push, then A, B, C, D.
2. One line for each click and each press, none while a button is held.
3. Fix it where a hand or a cable cannot press it by accident: on an RB-02 the knob can change the QNH.
