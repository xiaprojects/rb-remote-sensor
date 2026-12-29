# Certification

**Status: preparation, draft of 2026-12-20. The RB-11 is not certified, and nothing here is an approval.** It is written by the developers, to be
reviewed with the authority's representative before it is used.

| File | Holds |
|---|---|
| this one | scope, assumptions, hazards, process, what is missing |
| [requirements.md](requirements.md) | the requirements, each with its source and its tests |

RB-01's own file set is `docs/certification/` in [roastbeef](https://github.com/xiaprojects/roastbeef). The RB-11 follows its methods.

## Scope

The sensor node: an ESP32-C3 with IMU, magnetometer and barometer, images `GNSS-USB` and `GNSS-TTL`, as a **backup source** of one RB-01. `NOGNSS` never gives
roll and pitch. The EMS model has one requirement so far and no hardware test. The knob model (`KNOB`) sends no flight data: its hazard is a page that
changes when nobody wants it, or on an RB-02 a changed QNH; it has no hardware test. The `BENCH` images are tools, not products.

The display, the choice between sources and the alerts to the pilot belong to RB-01.

## Assumptions

They become limitations in the installation manual. A1 and A2 are those of RB-01's hazard assessment.

| # | Assumption |
|---|---|
| A1 | Supplemental, non-required equipment. The required instruments stay installed and are the primary reference |
| A2 | VFR. Not an approved reference for flight in IMC |
| A3 | One node on one RB-01, never on an RB-09: that shows empty roll and pitch as a level horizon |
| A4 | RB-01 is the only master, and treats an empty field or 1 s without a sentence as a loss |
| A5 | No output drives an autopilot |
| A6 | Non-aerobatic flight: the gyro range is 250 deg/s or the chip's next one. Beyond it the attitude stops |
| A7 | The node is calibrated after it is fitted, and the heading checked against a reference |

## Hazards of the node

Severity as RB-01's assessment gives it for the same display. "Loss" is silence, which RB-01 can show; "wrong" is a value that looks valid.

| ID | Failure condition | Severity | Requirements that reduce it |
|---|---|---|---|
| RB11-FHA-1 | Attitude lost | Minor | SYS-SYS-010, SYS-SYS-020 |
| RB11-FHA-2 | Attitude wrong, no indication | **Major** | ATT-010 to ATT-130 |
| RB11-FHA-3 | Attitude frozen | **Major** | ATT-070, SYS-020 to SYS-040 |
| RB11-FHA-4 | Heading wrong, no indication | **Major** | HDG-010 to HDG-050 |
| RB11-FHA-5 | Pressure wrong, no indication | **Major** | ALT-010, ALT-020 |
| RB11-FHA-6 | Heading, pressure or airspeed lost | Minor | SYS-SYS-010 |

Derived requirements, which have to come back to this table:

| Requirement | Why it makes no new hazard |
|---|---|
| RB11-HLR-ATT-050 | in FHA-2: it takes away a false correction. The price is no correction at 10 km/h or less, where an aircraft is on the ground |
| RB11-HLR-ATT-130 | in FHA-1: about 12 s without an attitude after a command that only an installer sends |
| RB11-HLR-SYS-110 | reading changes nothing. Writing is in FHA-2 and FHA-4: the values are checked for range, not for being those of this board |
| RB11-HLR-SYS-120 | it carries no sensor value, is sent after the sensor data of its step, and is dropped when it does not fit. A wrong image name could lead to a wrong firmware: it is sent whole or empty |
| RB11-HLR-SYS-130 | it carries no sensor value and changes nothing in the node. It says that a command was understood, not that it succeeded |

**A single node cannot find every wrong value.** One IMU with a slow error can pass every check here. Only a comparison with an independent source can find it. RB-01 changes source when one
*stops*; it does not compare them.

## Open points

Each of them is a known way to a wrong value, or a claim without evidence.

| # | Point | Requirement | Where |
|---|---|---|---|
| 1 | A restart in a smooth turn under 15 deg/s without GNSS learns the turn as gyro offset | ATT-010 | [PLAN](../PLAN.md) Q11 |
| 2 | A receiver that goes silent in a turn is noticed after 3 s | ATT-030 | [tech debt](../tech-debt/rb01-remote-heading-fields.md) |
| 3 | RB-01 makes a heading from fields 13-15 of a node that is not calibrated. Until it changes, A7 is the only protection | HDG-010 | PLAN Q15 |
| 4 | A calibration with very unequal axes is accepted with a warning | HDG-020 | [tech debt](../tech-debt/compass-axis-ratio-limit.md) |
| 5 | Accuracy of heading, roll, pitch and pressure is not measured with recorded figures against a reference | HDG-050, ATT-060 | PLAN 4.6, 5.3 |
| 6 | The accelerometer of some boards reads up to 1.17 g at rest, and is accepted | ATT-020 | PLAN Q14 |
| 7 | The heading offset and a level calibration are not carried by fields 13-15, which RB-01 uses | HDG-050 | PLAN 7.7 |
| 8 | RB-01 may open the node as its GPS until a udev rule exists | SYS-030 | [tutorial](../calibration.md#7-connect-it-to-rb-01) |

## Evidence today

| | State |
|---|---|
| Host tests | every requirement with verification `test` names at least one test; they run plain and with address and undefined-behaviour sanitizers, also in CI |
| Hardware | one ESP32-C3 with several sensor boards on the bench, 2026-12-19 and 20: the hardware runs in the [plan](../PLAN.md) |
| Flight | none |

A test that names a requirement supports it; it does not always show every number in it. That review has not been done.

## What is missing for an approval

- review of the hazards and of the assurance level with the authority's representative. RB-01 proposes level D for its Major conditions;
- review of each requirement by someone who did not write it;
- structural coverage of the tests, and tests of the platform code (`rs_platform`) on the target;
- an assessment of the hardware, the ESP-IDF, its drivers and the compiler, which are used as they are;
- environmental and EMC tests (temperature, vibration, interference with radio and compass);
- power interruption, watchdog and brown-out provoked on a board;
- recorded ground and flight comparison against reference instruments;
- released versions: a tag, the hash of each image and the settings of each installed unit (`$RBCMD,CALIBRATION` gives part of them);
- fixed links between a change, its issue, requirement and test.

## Working rule

A change of behaviour changes its requirement and its test in the same commit. If the code does not do what a requirement says, the code is wrong, not the
requirement. `python3 tools/trace.py` must pass; it fails for

- a requirement without exactly one "shall", a parent, a source file that exists, or a verification;
- a requirement verified by test without a test, or with one that does not exist or is never run;
- a system requirement that nothing implements, a number used twice, or a derived requirement missing from the table above.
