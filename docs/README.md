# RB-11 documentation

| I want to | Read |
|---|---|
| calibrate the compass and connect the node to an RB-01, step by step | [Calibration tutorial](calibration.md) |
| fit a node in an aircraft | [Installation](installation.md) |
| know what each sentence and command means | [Protocol](protocol.md) |
| test RB-01 or another device without sensors | [Flight simulator](simulator.md) |
| choose and wire the chips | [Hardware](hardware.md) |
| understand or change the firmware | [Architecture](architecture.md), [Code reuse map](reuse-map.md) |
| know the requirements, the hazards and what is missing for certification | [Certification](certification/README.md) |
| see what is done, tested and still open | [Development plan](PLAN.md) |
| read what was measured on a board | [Update and knob, 2026-12-30](bench-2026-12-30.md), [remote commands, 2026-12-31](bench-2026-12-31.md) |
| know what was accepted for now and should be improved | [tech-debt](tech-debt/) |

## The shortest version

```sh
tools/rb11.py /dev/ttyACM0                        # live values and the node's messages
tools/rb11.py /dev/ttyACM0 --send MAGCAL,GROUND   # calibrate: one slow circle banked right, one banked left
tools/rb11.py /dev/ttyACM0 --send CALIBRATION     # read the calibration, and keep a copy
```

Only one program at a time can read the port: stop RB-01 before you use `tools/rb11.py`.

**What the node does not know, it leaves empty.** A missing value is not a fault of the display: no roll and pitch means no
GNSS fix, no compass value means no calibration. The reason is in the `$RBDIA` messages.
