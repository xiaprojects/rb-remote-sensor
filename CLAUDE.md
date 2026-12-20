# RB-11 remote sensor (rb-remote-sensor)

Firmware for **RB-11**, a small ESP32-C3 sensor node (ESP32-S3 later, if needed), first with a GY-91. It reads I2C
attitude, magnetic and air-data chips, runs the AHRS, and sends `$RBATT` / `$RBAIR` over USB
to a master. The first master is **RB-01** (`../roastbeef`). A second model, **EMS**, reads type K
thermocouples over SPI and sends `$RBCYL` / `$RBEMS`.

**Resuming work? Open [docs/PLAN.md](docs/PLAN.md) first**: status, next step, open decisions.

| Read | For |
|---|---|
| [docs/PLAN.md](docs/PLAN.md) | phases, checkboxes, decisions, open questions |
| [docs/architecture.md](docs/architecture.md) | layers, plugin interface, data flow, target layout |
| [docs/protocol.md](docs/protocol.md) | what the node sends, and what RB-01 does with it |
| [docs/reuse-map.md](docs/reuse-map.md) | what to port from `../rb-esp`, from where, and its traps |
| [docs/hardware.md](docs/hardware.md) | ESP32-C3 limits, pins, wiring, chips |
| [docs/certification/](docs/certification/README.md) | requirements traced to the tests (`tools/trace.py`), hazards, open points |
| [docs/installation.md](docs/installation.md) | fitting and calibrating a node, for the installer |
| [docs/calibration.md](docs/calibration.md) | tutorial: calibrate on the bench, RB-01 settings that work |

## Rules

1. **Silence is the only "invalid".** The sentences have no status field. Never send a
   placeholder: no zeros for a missing sensor, no last value repeated. Zero roll and pitch
   reads as a healthy, level aircraft. Stop the sentence, or leave an optional field empty.
2. **USB carries protocol sentences only**, plus the GPS receiver's own, unchanged. Messages for a person go out as
   `$RBDIA` (docs/protocol.md), never as plain text. ESP-IDF logs are disabled:
   `sdkconfig.defaults` sets the log levels to none, so `ESP_LOGx` is compiled out. The C3 ROM copies any ESP-IDF
   console to USB, so it must also set `CONFIG_ESP_CONSOLE_NONE=y` and `CONFIG_ESP_CONSOLE_SECONDARY_NONE=y`;
   `BuildMachine.sh` checks both. Text that cannot be disabled (the ROM's, at a reset) is accepted on USB.
3. **Never block on the host or the bus.** USB writes drop and count when nobody reads. Every
   I2C transfer has a timeout. A dead chip never stops the others.
4. **The wire format belongs to roastbeef**
   (`../roastbeef/docs/integration/slave-nmea-display-format.md`). Do not change a field's
   meaning here. A new need is a change there first.
5. **Port, don't reinvent.** Drivers, filter and calibration come from `../rb-esp`; chips it
   lacks come from `../roastbeef/sensors`. Record the source commit in `docs/reuse-map.md`.
   Port the host tests with the code.
6. **Sibling repos are read-only from here.** A change they need is written down in
   `docs/PLAN.md` and proposed to the owner.
7. **Simulated data never ships in a flight image.** `rs_sim` is for `BENCH` templates and tests;
   `BuildMachine.sh` checks the ELF.

This is avionics: a wrong attitude is worse than none. Do not change decoding math, axis
mapping, signs or filter constants without the owner's explicit approval.

## Build, test, deploy

Same method as `../rb-esp`: ESP-IDF **v5.5.5**, pure C, `BuildMachine` templates, native host
tests with Unity, merged images flashed at `0x0`. There is no `JOINED_DISCORD` guard here.

```sh
cmake -S test/host -B build/host-tests && cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure      # add -DRS_SANITIZE=ON in build/host-asan
bash -c 'source ~/.espressif/tools/activate_idf_v5.5.5.sh >/dev/null; ./BuildMachine.sh'   # or a glob
```

A whole node on the PC, no hardware: `build/host-tests/rb11_sim`, then `tools/rb11.py <port it prints>`.
The template (`main/BuildMachine-Template-*.h`) is passed to CMake, so a build changes no tracked file.

- Toolchain: `source ~/.espressif/tools/activate_idf_v5.5.5.sh` (EIM install, not on PATH).
- Prefer a host test to reasoning. Code that decides anything goes in the pure `rs_core`
  component, which includes no ESP-IDF or FreeRTOS header.
- Flashing is the user's call: ask, naming the image and the port.
- Say what was not verified. Host tests passing is not the firmware compiling, and compiling is
  not a chip answering.

## Conventions

- LF line endings. Most `../rb-esp/main` files are CRLF: convert when porting.
- AGPL-3.0 header (© XIAPROJECTS SRL) on every source file. `ms4525do_rb.*` is MIT: keep its
  `LICENSE` next to it.
- Commits: `<Description> #<issue>`, only when asked. Stage files by name, never `git add -A`.
- When a step is done, tick it in `docs/PLAN.md` and update its **Status** block in the same
  change.
