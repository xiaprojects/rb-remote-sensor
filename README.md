# RB-11 Remote Sensor

A small USB sensor node for [RB-Avionics](https://www.rbavionics.com), based on the ESP32-C3. It
puts attitude, compass and air-data sensors where they work best and sends their data to the
avionics over one USB cable.

> **Status: early development, not for flight.** An ESP32-C3 with a GY-91 works on the bench: roll, pitch, heading
> and pressure reach an RB-01 over USB, and the heading was checked against a certified compass. Other chips are tested only in
> simulation, except the GY-85. See the [development plan](docs/PLAN.md).

## Why a remote sensor

1. **Backup** for the instrument's own sensors
2. **Redundancy**: several independent sources, as the basis for a quorum
3. **Magnetometer placement**, far from the panel and the engine
4. **Android**, over plain USB
5. **Expansion**: more sensors without changing the main unit
6. **Plugin architecture**: one module per sensor
7. **Bench and PC testing** with real or simulated sensors

## Planned support

| | First | Also |
|---|---|---|
| CPU | ESP32-C3 | ESP32-S3, if needed |
| Master | RB-01 over USB, `$RBATT` and `$RBAIR` | Android app, PC tools |
| GPS | u-blox, TTL serial. Roll and pitch are sent only with a fix | |
| Attitude | MPU-9250 (GY-91) | QMI8658, ICM-42688-P, BMI088 |
| Compass | AK8963 (GY-91) | MMC5883MA, QMC5883P, QMC5883L, HMC5883L |
| Engine (EMS model) | 9 type K thermocouples: EGT, CHT, OAT | MAX31855K, MAX31856 |
| Air data | BMP280 (GY-91) | BMP388/390, MS5611, MS4525DO (pitot) |
| Pages of a display (knob model) | one rotary knob with push, four buttons. Not tried on a board | |

Attitude filter, calibration and several drivers come from the RB-02 firmware,
[rb-esp](https://github.com/xiaprojects/rb-esp).

## Build

With ESP-IDF v5.5.5 activated, `./BuildMachine.sh` writes images to `build/RB-11-<version>/`. Flash one at
offset `0x0`. The `BENCH` images need no sensor: they send simulated data. `RB-11-C3-SIM-BENCH`
is a whole [simulated flight](docs/simulator.md), to test what reads an RB-11.

## Try it on a PC, without hardware

```sh
cmake -S test/host -B build/host-tests && cmake --build build/host-tests
build/host-tests/rb11_sim                      # (--ems: the EMS model, --flight: a whole flight) prints the port of a simulated RB-11
tools/rb11.py /dev/pts/N                       # live values; silent for the first 5 s, the gyro calibration
tools/rb11.py /dev/pts/N --send MAGCAL,GROUND  # the compass value appears when it is calibrated
```

## Calibrate and connect

The [calibration tutorial](docs/calibration.md) goes from a flashed node to heading, roll and pitch on an RB-01.

## Documentation

- [Where to find what](docs/README.md)
- [Calibration tutorial, with the RB-01 settings](docs/calibration.md)
- [Development plan](docs/PLAN.md)
- [Architecture](docs/architecture.md)
- [Protocol](docs/protocol.md)
- [Certification: requirements and open points](docs/certification/README.md)
- [Hardware](docs/hardware.md)
- [Installation](docs/installation.md)
- [Code reuse map](docs/reuse-map.md)

## License

GNU Affero General Public License v3.0, see [agpl-3.0.txt](agpl-3.0.txt). A commercial licence is
available from XIAPROJECTS SRL through [www.rbavionics.com](https://www.rbavionics.com).

Copyright © 2026 XIAPROJECTS SRL.
