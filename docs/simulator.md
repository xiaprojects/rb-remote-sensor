# Flight simulator: `RB-11-C3-SIM-BENCH`

A bare ESP32-C3, with nothing wired to it, that behaves like an RB-11 in flight. For testing what reads an RB-11: RB-01, a display,
a program on a PC. **Never fit it in an aircraft.** It says `SIMULATED FLIGHT; NOT FOR FLIGHT` in `$RBDIA` every 10 s.

The firmware of the real sensor node and of the real engine node run in it, over simulated chips. So filters, delays, checks, answers
to commands and silences are those of a real node.

```sh
./BuildMachine.sh RB-11-C3-SIM-BENCH                        # with ESP-IDF v5.5.5 active
esptool.py --chip esp32c3 -p /dev/ttyACM0 write_flash 0x0 build/RB-11-<version>/RB-11-C3-SIM-BENCH-<version>.bin
tools/rb11.py /dev/ttyACM0                                  # attitude, air data, GNSS and engine
build/host-tests/rb11_sim --flight                          # the same on a PC, without a board: prints its port
```

## What it sends

| Sentence | Rate | Differs from a real node |
|---|---|---|
| `$RBATT` | 10 Hz, or `ATTRATE` | no |
| `$RBAIR` | 2 Hz | no. A pitot is simulated, so airspeed is sent |
| `$GNRMC` | 5 Hz | no fix in the first 5 s. Position starts at 45°30' N, 9° E; the date is always 19 December 2026 and the time is the time since power-on |
| `$GNGGA`, `$GNGSA`, `$GPGSV` | 1 Hz | as above |
| `$RBCYL`, `$RBEMS` | 1 Hz | **a real node sends either these or the ones above**: here both are on one line |
| `$RBDSP` | every 10 s | groups `3BF0`: both models |
| `$RBDIA` | as a real node | the warning above |

There is no wind, no magnetic variation and no turbulence: track and compass agree in straight flight.

## The flight

A left-hand circuit from a runway to the north, 12 min 18 s, then again without a jump. Times are from power-on; opening the port does not restart it.

| From | Phase | Speed, altitude |
|---|---|---|
| 0:00 | parked, facing north. Roll and pitch start after about 15 s | 0 |
| 0:20 | engine on; turns on the spot, 10 s still on east (0:28), south (0:46) and west (1:04), then north | 0 |
| 1:22 | run-up, then taxi | 20 km/h, 500 ft |
| 2:11 | take-off and climb | to 150 km/h |
| 3:49 | crosswind and downwind, two left turns | to 180 km/h, 2500 ft |
| 5:09 | a full turn right, 27° of bank | 180 km/h, 2500 ft |
| 6:19 | 15 s level, then a full turn left | |
| 7:44 | level, then descent | to 1500 ft |
| 8:59 | base and final, two left turns | to 115 km/h |
| 11:15 | touchdown, taxi, engine off at 12:03 | 500 ft |

## Commands

Every `$RBCMD` of [protocol.md](protocol.md#input-to-the-node-rbcmd), of both models, is obeyed and confirmed as there; `RESET,ALL` twice,
once by each of the two nodes inside. Where the flight matters:

| Command | When | Result |
|---|---|---|
| `MAGCAL,START` | in flight, before the full turn right | heading empty until the full turn left, then back |
| `MAGCAL,GROUND` | any time | the same |
| `MAGCAL,LEVEL` | before 0:20 | flat turn on the ground, then the first banks of the flight finish it |
| `MAGSWING,START`, then `MARK` | parked; `MARK` just after 0:12, 0:29, 0:47, 1:05 | done at the fourth |
| `MAGALIGN` | wings level, over 55 km/h | refused elsewhere |
| `CAGE`, `IASZERO` | parked | |
| `GPSBAUD` | any time | the receiver works at 9600 only: `0` turns GNSS, roll and pitch off; another rate costs the seconds of the search |

- **The compass is calibrated from the first power-on.** `MAGCAL,RESET` and `RESET,ALL` leave it without a heading, also after a power-off.
  To get it back, calibrate, or send `MAG,CALIBRATION=12.00;-8.00;20.00;48.00;46.00;51.00;0`.
- The settings are kept apart from those of a real node on the same board.

## Watch out

- RB-01 may take the board for its GPS ([protocol.md](protocol.md#connecting-to-rb-01)). It would then show a false position and time.
- Pitch is up to 7° wrong for some seconds when it starts to roll: under 10 km/h a node does not correct for acceleration (D17). Real nodes too.
- The receiver gives five fixes a second. With one, in the same simulation, roll was up to 12° late while a turn began or ended in 4 s.
- It does not simulate faults. To see a loss, unplug it, or send `GPSBAUD,0` or `GPSCOMP,0`.
