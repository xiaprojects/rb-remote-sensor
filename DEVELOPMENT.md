# rb-remote-sensor: RB-11 sensor node

Firmware for an ESP32-C3 that sends attitude, compass and air data to RB-01 over USB. An engine model reads thermocouples. Not for
flight yet. Guides: `CLAUDE.md`, `docs/PLAN.md`, `docs/protocol.md`, `docs/calibration.md`.

**Do not change decoding, axis mapping, signs or filter constants without the function owner's agreement in the issue.**

This repository owns this page: update it in the same pull request as the change that makes it wrong. The steps and rules
common to all projects are in the [RB-Avionics tutorial](https://github.com/xiaprojects/rb-platform/blob/main/docs/tutorial/README.md).

## Development box

**Needs:** a C compiler, CMake, Python 3. ESP-IDF 5.5.5 for the firmware.

```bash
cmake -S test/host -B build/host-tests && cmake --build build/host-tests -j4
ctest --test-dir build/host-tests --output-on-failure
cmake -S test/host -B build/host-asan -DRS_SANITIZE=ON && cmake --build build/host-asan -j4
ctest --test-dir build/host-asan --output-on-failure
python3 tools/trace.py
```

**A whole node on your computer:**

```bash
build/host-tests/rb11_sim              # prints a port; add --ems for the engine model, --flight for a whole flight
tools/rb11.py /dev/pts/<n>             # live values, after 5 seconds of calibration
```

**Firmware**, with ESP-IDF active:

```bash
LIST_ONLY=1 ./BuildMachine.sh          # the variants
./BuildMachine.sh "RB-11-C3-BENCH"     # image in build/RB-11-<version>/
```

**A release** has a version `N.N.N` with one digit in each part, because RB-01 compares `1.7.4` as 174: after `1.7.9` comes `1.8.0`. The
script refuses any other. It is a release on a git tag without changed files, or when you name the version:

```bash
RS_VERSION=0.0.2 ./BuildMachine.sh "RB-11-C3-SIM-BENCH"
# build/RB-11-0.0.2/RB-11-C3-SIM-BENCH-0.0.2.bin        the image
# build/RB-11-0.0.2/RB-11-C3-SIM-BENCH-2-<date>.tgz     the package for RB-Cloud, folder updates/RB-11/
```

`RS_VERSION` is for tests: the version then says nothing about the commit. A release for an aircraft is a tag.

## Bench

**Needs:** an ESP32-C3 board with a GY-91, or your chip; later an RB-01 with a GPS fix.

1. First the `BENCH` image, which sends simulated data and needs no sensor: it proves the board, the cable and RB-01's settings.
   Never leave it on a node that goes into an aircraft.
2. Flash the real image at `0x0`, for example with `esptool --chip esp32c3 -p /dev/ttyACM0 write_flash 0x0 <image>.bin`.
3. `tools/rb11.py /dev/ttyACM0 --seconds 60`: it ends with an error if anything was wrong.
4. Follow the tutorial in `docs/calibration.md`: chips found, compass calibrated, heading checked in four directions,
   connected to RB-01.
5. Signs: right wing down is roll positive, nose up is pitch positive, a right turn is `turn` negative.
6. Pull a sensor wire: its sentence stops. It must not send zeros. RB-01 shows it as missing.
7. Stop reading the port for a minute, then read again: the node goes on.
8. An hour beside RB-01's own sensors: compare both, and look for gaps.

## Flight

1. RB-01 keeps `Internal IMU` as first source and the node as second, as `docs/calibration.md` sets it.
2. Calibrate the compass again in the aircraft (`docs/installation.md`): what was done on the bench does not include its steel.
3. Straight and level, turns to both sides, climbs. RB-01 logs both sources: compare them afterwards, on the ground.
4. In level flight, unplug the node: RB-01 reports it, and the display does not change.

## Watch out

- Silence is the only way to say "invalid". Never send a zero or the last value again.
- USB carries sentences only: no log text.
- The wire format belongs to `roastbeef`. A new field starts there.
- Simulated data is allowed in `BENCH` variants only: the build script checks it.
