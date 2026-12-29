# Reuse map

What to port and from where. Source state: rb-esp `2bb67c4` (`1.7.4-2-g2bb67c4`), where these
modules had no uncommitted changes on 2026-12-19. Record the commit actually used when porting.

Files are **copied**, not shared through a submodule: rb-esp is one component whose modules reach
into global state, so it cannot be linked as a library. A fix made here should be reported to
rb-esp, and the reverse.

## From `../rb-esp/main`

| Source | Use | Effort | Ported at |
|---|---|---|---|
| `RB/RB02_AttitudeMath.[ch]` | Euler angles, smoothing, accelerometer trust, gyro calibration window | as is: pure, host tested | `2bb67c4` |
| `RB/madgwick.[ch]` | attitude filter | small: move globals into a struct | `2bb67c4`, now a struct. Differs since #2: a zero gradient no longer drops the gyro sample; rb-esp #159 asks for the same there |
| `Magnetometer/mag_*.c`, `RB_Mag.h`, `RB_MagRegistry.c` | 5 magnetometers and the plugin pattern | as is: pure, host tested | `2bb67c4` |
| `RB/RB02_Compass.[ch]` | calibration fits, tilt compensation, sample gate | as is, except that unequal axes are not refused (PLAN D16) | `2bb67c4` |
| `RB/RB02_CompassService.c`, `RB02_CompassStore.c` | compass orchestration, NVS storage | rewrite around the same logic | `2bb67c4`, as `rs_compass`, `rs_settings` |
| `QMI8658/QMI8658.[ch]` | filter axis mapping; the chip driver comes from roastbeef | extract: mixed with LVGL, NVS and globals | filter chain: `2bb67c4`, as `rs_ahrs` |
| `BMP280/BMP280.c` | compensation math | math only, see below | compensation, variometer filter: `2bb67c4` |
| `RB/RB02_GUIHelpers.c` | `nmeaChecksum`, `RB02_PressureAltitude` | those functions only | `2bb67c4` |
| `RB/RB09_Slave.c` | `RB09_Slave_FormatAttitude`, `RB09_Slave_FormatAir` | formatters only | `2bb67c4`, as `rs_sentence` |
| `MS4525DO/ms4525do_rb.[ch]` | pitot | move to the bus interface; MIT licence | `2bb67c4`, its I2C part is `rs_pitot_ms4525do` |
| `RB/RB02.c`, `nmea_RMC_UpdatedValueFor` | GPS accelerations | formulas only, the parser is new | `2bb67c4`, as `rs_gps` |
| `../test/host/` | Unity (done), stubs, `test_attitude`, `test_compass`, `test_madgwick`, `test_ms4525do`, flight fixtures | port with the code | `2bb67c4`; of `test_gps` the acceleration cases and the session |

### Traps

- **`AttitudeBalanceAlpha = 1/250` in `RB02_DriverFactory.c` is not what an RB-02 runs.** `RB02.c`
  overwrites it at boot with the NVS default, 230/250. With 1/250 the filter shakes by 1-3° at rest.
- **`BMI270.c` and `BME680.c` are empty**: 28 lines of licence header. rb-esp supports one IMU, the
  QMI8658, and one barometer, the BMP280.
- **`madgwick.c` takes its gain from an `extern` global** and ignores the `betaInit` argument; its
  quaternion and sample period are globals too. One filter per firmware until that changes.
- **`Madgwick_GetEuler` is not the function to use.** Use `RB02_Att_EulerAviation`: the old one
  turns inverted flight into pitch beyond 90°.
- **The BMP280 driver starts normal mode before writing the filter register**, a write the datasheet
  says may be ignored. RB-11 uses RB-01's settings and order.
- **The BMP280 driver checks nothing**: no chip ID, no I2C result, so a failed read is compensated
  as if it were data. Its altitude and vertical speed assume a 1 Hz call rate. Take the
  compensation math and write the rest.
- **rb-esp shows attitude before the boot calibration is accepted.** The node must stay silent
  instead.
- **Do not copy `main/RB/removed/`, `main/2832/`, `main/Wireless*`**: dead code with known bugs.
- Line endings are CRLF except `QMI8658.*` and `ms4525do_rb.*`.

- **The GPS acceleration has no timeout**: if the receiver goes silent in a turn, an RB-02 keeps subtracting the
  last value. On RB-11 it is dropped after 3 s.
- **The first fix with a track** is compared with a track of 0, a turn that did not happen. RB-11 skips it.

## GY-91

**rb-esp reads only the compass of a GY-91.** The accelerometer and gyro driver, `rs_imu_mpu9250.c`,
takes its register sequence from `../goflying/mpu9250` (`0803329`, MIT licence: keep the notice), which RB-01 uses; a GY-91 worked on
its bench on 2026-12-14.

- **`mag_ak8963.c` turns the MPU's gyro and accelerometer off** (`PWR_MGMT_2 = 0x3F`) in its probe, and
  the registry probes again after a failure. Ported as is, a compass fault would kill the attitude.
  On RB-11 the MPU driver owns those registers, and the probe only reads.
- The AK8963 axes are not the MPU's: X and Y are swapped and Z is reversed (datasheet). The tilt
  compensation is wrong without that rotation.
- goflying uses ±250 deg/s. rb-esp moved its own gyro to 512 because 128 clipped aileron rolls.
  RB-11 uses the smallest range all the same (owner, 2026-12-20, PLAN D15), and stops `$RBATT` if the gyro reaches it.
- goflying can subtract the factory offset registers in software. RB-01 calls it with that off, and it was
  not copied.

## From `../roastbeef/sensors` (Go, to translate)

Source: `ba56ecbe`. Ported: ICM-42688-P, BMI088, QMI8658, BMP388/390, MS5611. Detection order and chip IDs are in
`../roastbeef/docs/hardware/supported-sensor-chips.md`; the scripted-bus tests (`*_test.go`) give
the expected values.

| Chip | Go driver | RB-01's own rating and evidence |
|---|---|---|
| ICM-42688-P | `icm42688.go` | 5 stars; scripted bus only |
| BMI088 | `bmi08x.go` | 5 stars, best under vibration; scripted bus only |
| ITG3205 + ADXL345 (GY-85) | `gy85.go`, at `17ea4f14` | ported as `rs_imu_gy85.c` |
| BMI270 | `bmi270.go` | 4 stars; works on the bench |
| BMP388 / BMP390 | `bmp388.go`, `bmp388/` | 4 / 5 stars; no flight record |
| MS5611 | `ms5611.go` | 4 stars; works on the bench |

## From `../rb-ems-esp32`

`ee67c75`: `ems_decode.c` and `ems_max3185x.c` (MAX31855, MAX31856) as `rs_tc`, with the datasheet cases of
`test_max3185x.c`. The decoding is the same. Different on purpose:

- **Open thermocouple detection is on** in the MAX31856 (CR0 `0x90` instead of `0x80`) and its status register is read. In
  rb-ems-go and rb-ems-esp32 it is off, so an open probe reads as some temperature. This may explain the OAT values
  of 187, 192, 384 and 768 °C on the test aircraft; not proven.
- The chip is recognised by reading it, not configured.
- Scale and offset per probe are kept (`r0`, `r0Offset`), but set by command and stored in the node, not in a file.

Its JSON line protocol and the `ems-link` bridge are not used: the bridge does not exist yet.

## Calibration procedures

`../rb-esp/docs/gyro-calibration.md` and `../rb-esp/docs/compass-calibration.md` describe them in
full. Those files are git-ignored in rb-esp, so they exist only on the maintainer's machine. They
assume a screen and buttons, which a node does not have (PLAN Phase 4).

Lesson from RB-01: on the test aircraft a ground compass calibration was 24 ± 11° off in flight, while the
in-flight ellipsoid fit held ±3-5°. Plan for the in-flight one.
