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
roll and pitch. The EMS model has one requirement so far and no hardware test. The knob model (`KNOB`) sends no flight data: its hazards are FHA-7
to FHA-9; it has no hardware test. The `BENCH` images are tools, not products.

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

### Newer functions: draft rows

Draft of 2026-12-30, **to be reviewed by the owner**: the severities are proposals. They cover the knob model, the remote commands, the GNSS backup and
the firmware update. None of the four has been tried with an RB-01 and a real node in an aircraft.

| ID | Failure condition | Proposed severity | What reduces it today | What is missing |
|---|---|---|---|---|
| RB11-FHA-7 | **Knob:** a page changes, or covers the attitude, when the pilot did not ask | Minor | a contact must be steady for over 5 ms; one that is closed at power-on sends nothing; what is not read in 0.2 s is thrown away | up to three old lines can come when a port is opened: RB-01 is to drop the first second, and does not read the knob yet. Not on hardware |
| RB11-FHA-8 | **Knob:** the QNH of an RB-02 changes and the pilot does not see it: wrong altitude | **Major**, as FHA-5 | the same; the new QNH is on the display | the node does not know which page is shown, so it cannot refuse. The protection has to be in the RB-02 |
| RB11-FHA-9 | **Knob:** a key does nothing | Minor | the display keeps its own controls | nothing tells the pilot that the knob is dead |
| RB11-FHA-10 | **Remote command:** a stored correction (`AXIS`, `MAG`, `PANEL`, `MAGOFS`, `BAROADJ`, `FILT`) is wrong, so attitude, heading or altitude is wrong, **also after a power cycle** | **Major** | checksum, exact values, limits; `BAROADJ` at most 5 hPa, about 140 ft; the node sends each accepted command back; a confirmation in RB-01 is required by RBP-008, and RB-01 does not send commands yet | the limits do not tell a wrong value from a right one. Nobody checks speed or flight: RBP-009 is planned. No sender is authenticated |
| RB11-FHA-11 | **Remote command** in flight takes the attitude or the heading away: `AXIS`, `CAGE`, `GPSCOMP,0`, `GPSBAUD`, `MAGCAL`, `RESET,ALL` | Minor, as FHA-1 | it is a loss, seen as empty fields or silence; `RESET,ALL` needs the serial number | the same. After `RESET,ALL` the compass stays empty until a new calibration, and **stored axes go back to those of the image**: if they differ, see FHA-10 |
| RB11-FHA-12 | **GNSS backup:** the position passed on to RB-01 is wrong or old, and RB-01 uses it for map, terrain and autopilot | **Major** | sentences go on unchanged, only with a good checksum and only from satellite systems; RB-01 asks for a 3D fix not older than 3 s; off by default | the node does not judge the position. RB-01 does not compare it with its own last one, and **tells the pilot nothing** when it changes over |
| RB11-FHA-13 | **GNSS backup, common cause:** RB-01's own attitude and the node's are corrected by the same receiver. If it is wrong, both are wrong **and agree** | **Major** | the attitude is empty 3 s after the last fix | no comparison can find it: a quorum of the two is not independent while the backup is in use. The same is true all the time of `GNSS-USB`, which uses RB-01's receiver |
| RB11-FHA-14 | **Update over USB:** the node is off during it, or does not start again after a cut or a wrong file | Minor, as FHA-1 | RB-01 starts it only after a confirmation, and its page has no install button above 10 km/h of GPS ground speed; the settings are in a part that is not written | without a GPS fix the page does not know the speed, and the daemon itself does not check it |
| RB11-FHA-15 | **Update over USB:** an image that runs but is not the right one: other axes or sensors, or **a simulator, which sends a false flight** | **Major** | RB-01 offers only packages whose image name is that of the hello (RBP-010), releases have a number that can be compared, and no simulated data can be built into a flight image | with MANUAL any file goes in. A `BENCH` image says "SIMULATED FLIGHT" only in `$RBDIA`. Signed images and a check after the update by the pilot: none |

Assumption to add to the manual: **commands and updates are for the ground**, and after either the pilot checks attitude, heading and altitude against
the required instruments before flight.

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
| 9 | Roll or pitch is up to 8.5° wrong for some seconds while rolling into or out of a standard turn at 156 kt, simulated with GNSS at 1 Hz | ATT-060 | [comparison](#comparison-with-as396b) |
| 10 | The rows FHA-7 to FHA-15 are drafts: severities not reviewed, and most of their protections have no requirement here yet | FHA-7 to 15 | [hazards](#newer-functions-draft-rows) |
| 11 | While RB-01 uses the node's GNSS as its backup, or the node uses RB-01's, the two attitudes are not independent | FHA-13 | roastbeef `gnss-backup-rb-serial.md` |
| 12 | A command can change a stored correction in flight | FHA-10 | [RBP-009](https://github.com/xiaprojects/rb-platform/blob/main/requirements/RBP-009-remote-command-speed-check.md) |

## Comparison with AS396B

Two limits for a gyroscopic horizon, from SAE AS396B (1958) as printed in the FAA's TSO-C4c, used as a yardstick for the attitude that the node sends.
**This is not a claim of compliance**: it is a simulation on a PC of two paragraphs out of many, without wind, vibration or temperature. Measured
2026-12-30 with GNSS at 1 Hz, the filter unchanged.

| Paragraph | Limit | Result |
|---|---|---|
| 4.5, a coordinated turn of 180° in one minute at 156 kt (23° of bank), both sides | bank or pitch error "resulting from" the turn: 3° | in the steady turn **0.2°**, after it **0.2°**. While rolling in or out, 5 s each, **up to 8.5°**, and over 3° for up to 5.5 s at a time |
| 4.1, 360° in bank and 360° in pitch | "operable following" them | operable: roll and pitch are sent, and within 3° again 0.3 to 3.4 s after the end |

- **4.5 can be read in two ways.** After the turn, as for the drift of a gyro, the limit is met. At every moment, it is not: the 1 Hz position arrives
  late when the bank changes, and the output filters add about 0.45 s (6.3° without that delay). Which reading applies is for the authority's
  representative. A faster GNSS shortens it: [tech debt](../tech-debt/gps-10hz.md).
- **During the figures of 4.1 the horizon that is sent is wrong and nothing says so:** by 12° in a roll of 30 deg/s, 53° at 90 deg/s, 119° at
  180 deg/s, 15° and 30° in loops of 20 and 40 deg/s. The standard asks only for what follows. A6 excludes such flight.
- Tests: `test_standard_turn_against_as396b` and `test_operable_after_360_in_bank_and_pitch`. `RS_TEST_VERBOSE=1 build/host-tests/test_node` prints
  the figures. They fail if the turn correction is taken away or made 30% weaker.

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
