# Hardware

First sensor board: **GY-91** (MPU-9250 + BMP280); a GY-85 also works in part, below. The pins are set in
the template.

## ESP32-C3 limits that shape the design

| Limit | Consequence |
|---|---|
| One RISC-V core at 160 MHz, **no FPU** | float math is software: measure the loop time in Phase 3 |
| **One** I2C controller | all sensors share one bus, so one stuck chip can take all of them down: bus recovery is required |
| USB is a fixed Serial/JTAG device, no OTG | USB ID is always `303a:1001`; no composite or custom device |
| GPIO 2, 8, 9 are strapping pins | a sensor holding one at reset can stop the boot: keep I2C off them, though many small C3 boards label 8/9 as I2C |
| GPIO 18/19 are USB, 12-17 the flash | not available |

Reasons to move to the ESP32-S3: two I2C controllers (two independent sensor buses), an FPU, a second
core, and USB OTG with its own USB ID.

## Proposed pin map (ESP32-C3)

| GPIO | Use |
|---|---|
| 4 | I2C SDA |
| 5 | I2C SCL |
| 18, 19 | USB D-, D+ |
| 20, 21 | UART0 RX, TX: not used; the ROM writes its start-up text on 21 |
| 10 | reserved for a status LED |
| 7 | UART1 RX, from the GPS TX |
| 0, 1, 3, 6 | free for expansion |

## u-blox TTL GPS

**Fit one on every node used in flight:** without a fix the node sends no roll and pitch
([architecture.md](architecture.md#validity)). The node only listens, so one wire and ground are enough.

Supported by the chip: the C3 has two UARTs, UART0 is not used and UART1 is free on any pins.
USB is separate and uses neither. Connect the GPS TX to GPIO 7 and share ground. The signal must be 3.3 V TTL:
true of u-blox chips, but check a module powered from 5 V, and never connect RS-232. The default
9600 baud at 1 Hz is enough to start: the compensation accepts fixes up to 3 s apart, and the rate is found by
itself (4800 to 115200).

## Builds

| Image | GNSS from | Roll and pitch |
|---|---|---|
| `RB-11-C3-GY91-GNSS-TTL` | a receiver on GPIO 7; its sentences are passed on to USB | with a fix |
| `RB-11-C3-GY91-GNSS-USB` | the master, on the USB line that carries `$RBCMD`; not sent back | with a fix |
| `RB-11-C3-GY91-NOGNSS` | none, ignored if it arrives | never |
| `RB-11-C3-BENCH` | none; simulated sensors, never fly it | always, simulated |
| `RB-11-C3-SIM-BENCH` | simulated: a whole flight with GNSS and engine, never fly it ([simulator.md](simulator.md)) | with the simulated fix |

The EMS model has its own images, `RB-11-C3-EMS-K9` and the simulated `RB-11-C3-EMS-BENCH`: next section. The knob model is
`RB-11-C3-KNOB`, [below](#knob-model-one-knob-and-four-buttons).

## EMS model: thermocouples

Type K probes, each on its own **MAX31855K or MAX31856** board, on one SPI bus. The node recognises the chip, so
they can be mixed. **Nine probes**: EGT 1-4, CHT 1-4 and OAT. Proposed pins, set in the template:

| GPIO | Use | Note |
|---|---|---|
| 6 | SCK | 1 MHz |
| 7 | MOSI (SDI) | MAX31856 only |
| 5 | MISO (SDO, DO) | |
| 0, 1, 3, 4 | select of EGT 1, 2, 3, 4 | |
| 10, 20 | select of CHT 1, 2 | 20 is the UART0 input, not used |
| 8, 9 | select of CHT 3, 4 | boot pins |
| 2 | select of OAT | boot pin |
| 21 | not used | the ROM writes its start-up text here |
| 18, 19 | USB | |

- **Every select needs 10 kΩ to 3.3 V.** It keeps the chips off the bus while the C3 starts, and holds boot pins 2, 8 and
  9 high, which is what a normal start needs. Without it the board may not boot.
- Do not press BOOT while the node runs: it shorts GPIO 9, an output here, to ground. On many small boards GPIO 8 is
  also the blue LED, which then blinks.
- Fitting fewer probes: leave out the ones on 2, 8 and 9 first, and put `-1` in `RS_EMS_SELECT`.
- MAX31855K wants an **ungrounded** probe. A grounded one, usual for EGT and CHT, needs a MAX31856, or it may read as shorted.
- The chip corrects with its own temperature: keep the boards away from heat and the type K wire unbroken up to them.
- MAX6675 is not supported: it reads nothing below 0 °C.

### How many probes

The C3 has 13 free pins beside USB and flash. Three are the bus, one (21) carries the ROM text at start-up.

| Option | Probes | Cost |
|---|---|---|
| no boot pins | 6 | |
| **all free pins (built)** | **9** | no pin left for anything else |
| one 74HC138 decoder (3 address pins, 1 enable) | 8 | uses 7 pins, no boot pin; 2 others free |
| two 74HC138 (4 address pins, 1 enable) | 16 | uses 8 pins, no boot pin; 1 other free |
| ESP32-S3 | 12 | exists: `../rb-ems-esp32`, with RPM, pressures and discretes |

Nine is also what the sentences carry: `$RBCYL` has four cylinders. Six cylinders need 13 probes, so a decoder **and** a
wider sentence. RPM or pressures on the C3 need the decoder too.

## Knob model: one knob and four buttons

`RB-11-C3-KNOB`, no sensors. **The pins are a proposal; no contact was ever tried on a board.** They are set in the template:

| GPIO | Use |
|---|---|
| 0, 1 | knob, contacts A and B |
| 3 | knob push |
| 4, 5, 6, 7 | button A, B, C, D |
| 10 | serial output, 9600 baud, 8N1, 3.3 V: the same key lines as USB, nothing else |
| 18, 19 | USB |
| 20 | free |

- **Each contact closes to ground**: the common pin of the knob, one side of its push and one side of each button go to GND. The
  chip's own pull-ups hold them high, so no resistor is needed on a short cable.
- **Not on 2, 8 and 9**: a finger on one of them at power-on stops the start.
- The knob must rest with **both contacts open** and make one whole cycle for each click, as an EC11 with as many pulses as
  clicks does. One with two clicks for each pulse sends only every second click.
- If a turn to the left sends `DOWN`, set `RS_KNOB_REVERSE` to `true` in the template, or swap contacts A and B.
- 3.3 V only, and share ground with the reader of the serial output.

## Wiring

- 3.3 V logic only: C3 pins are not 5 V tolerant. The RB-02's MS4525DO is a 5 V part: check its I2C
  levels before connecting it.
- Keep I2C short, tens of centimetres, and run the long cable as USB. On the test aircraft the I2C bus hung in
  flight twice (2026-11-28 and 2026-12-06).
- Magnetometer: away from the panel, engine, steel and current-carrying wires.
- GY-91: flat, components up, the **Y axis of the MPU to the nose**, X to the right wing. Another way
  needs `RS_IMU_AXES` in the template, or `$RBCMD,AXIS` ([protocol.md](protocol.md#reading-and-writing-the-calibration)). Power it as its regulator wants (3V3 or VIN pin), never both.
- IMU: rigid on the airframe. The node and its magnetometer must not move relative to each other.
- Barometer: on the static line or away from air vents, and out of direct light.

## Placement conflict

The best place for a magnetometer (wingtip, tail) is a poor one for an IMU (near the centre of
gravity, rigid), and `$RBATT` needs both. Away from the centre of gravity, rotation adds
acceleration to the accelerometer. Start with one board carrying both, and measure.

## Chips

First: GY-91 = MPU-9250 (gyro, accelerometer, AK8963 compass) + BMP280. Many are sold with an
MPU-6500, which has **no compass**: its WHO_AM_I is `0x70` instead of `0x71`.

**GY-85** = ITG3205 gyro + ADXL345 accelerometer + a magnetometer (HMC5883L, QMC5883L or QMC5883P by revision). It has no
barometer, so no `$RBAIR` until one is wired to the same bus. Its magnetometer is turned against the other chips: do a swing or
set `MAGMOUNT`.

Also supported, tested only on a scripted bus: QMI8658, ICM-42688-P, BMI088; MMC5883MA, QMC5883P, QMC5883L,
HMC5883L; BMP388, BMP390, MS5611; MS4525DO. The first chip of each kind that answers is used. Wiring another IMU
than the GY-91 means setting `RS_IMU_AXES` for it.

### Choosing what is compiled

Every driver has a switch, `RS_DRIVER_<chip>`, and all are on by default:
[rs_config.h](../components/rs_core/include/rs_config.h) lists them. To leave one out of a build, put
`#define RS_DRIVER_BMI088 0` in its template, `main/BuildMachine-Template-*.h`.

### Filters and ranges

Set for engine vibration and for flight without aerobatics (owner, 2026-12-20). `#define RS_AEROBATIC 1` in the template
selects the wide ranges.

| Chip | Filter, accelerometer / gyro | Default | `RS_AEROBATIC` |
|---|---|---|---|
| MPU-9250, MPU-6500 | 5 / 5 Hz | 8 g, 250 deg/s | 16 g, 1000 deg/s |
| ICM-42688-P | 10 / 10 Hz | 8 g, 125 deg/s | 16 g, 1000 deg/s |
| QMI8658 | 6 / 6 Hz | 8 g, 128 deg/s | 16 g, 1024 deg/s |
| BMI088 | 5 / 12 Hz | 6 g, 125 deg/s | 12 g, 1000 deg/s |
| GY-85 | 12.5 / 5 Hz | 8 g, 2000 deg/s | 16 g, 2000 deg/s |

- The filters are the slowest of each chip that still give the 20 Hz loop a new sample each time. They delay the attitude by some
  tens of milliseconds.
- The MPU has nothing under 250 deg/s, and the ITG3205 only 2000.
- **125-128 deg/s can be exceeded without aerobatics**: an RB-02 at 128 clipped aileron rolls, and rb-esp went to 512. A gyro at
  the end of its range loses the attitude, so `$RBATT` stops, with an error in `$RBDIA`, until it has agreed with gravity for 3 s.
- Barometers: the BMP280 keeps its slowest filter; the BMP388/390 now has one as slow. Magnetometers already average as much as
  they can.

RB-01's ratings (`../roastbeef/docs/hardware/supported-sensor-chips.md`) prefer BMI088 +
MMC5883MA + BMP390 for a piston aircraft, and give the MPU-9250 two stars (end of life, many clones; it
worked on their bench). The GY-91 proves the node; it is not the recommended flight hardware.
