# Plan: 10 positions per second from a directly connected GPS

Issue: #8. **Status:** plan, 2026-12-30. Built: only the recognition of new positions (2026-12-31). **Safety impact: yes**, the GPS corrects roll and pitch.
Only for a receiver wired to the node (`GNSS-TTL`). With `GNSS-USB` the master decides the rate.

## In short

- RB-01 already does it for u-blox receivers. We port its commands and add what an aircraft node needs: ask first, check, go back.
- **It needs one more wire**, from the node to the RX of the GPS. Without it nothing changes.
- The gain is at the start of a turn. In a simulation the worst roll error while rolling into a turn falls from 16 to 5 degrees.
- **If the configuration fails, at any point and for any reason, the node keeps the current settings** and works as today (owner, 2026-12-30).
- The cost is noise in a steady turn, and an order to respect: first the gyro calibration, then the faster rate.
- It ships as a **separate image** until flown. The present `GNSS-TTL` image stays as it is.

## What the simulation says

The filter and the GPS code of today, unchanged, on the PC: 180 km/h, a turn of 25 degrees entered in 3 s, positions 0.1 s late, 20 runs.
Track noise is random at each step, the worst kind. The NEO-M8 data sheet gives a heading accuracy of 0.3 degrees (50%, at 30 m/s).

| Track noise | Per second | Worst roll error, entry | Worst, steady turn | RMS, steady turn |
|---|---|---|---|---|
| none | 1 | 16.1° | 0.1° | 0.1° |
| none | 5 | 6.3° | 0.1° | 0.1° |
| none | 10 | 4.8° | 0.2° | 0.2° |
| 0.1° | 1 | 17.5° | 2.1° | 0.6° |
| 0.1° | 5 | 9.7° | 3.2° | 0.9° |
| 0.1° | 10 | 8.6° | 3.9° | 1.1° |
| 0.3° | 1 | 18.3° | 4.9° | 1.5° |
| 0.3° | 5 | 14.0° | 5.9° | 1.7° |
| 0.3° | 10 | 10.7° | 7.4° | 2.0° |

- The turn rate is ten times noisier, **the attitude is not**: the filter averages it. With noise that changes slowly (2 s), nearer to a real
  receiver, 10 per second at 0.3° gave 8.7° at the entry and 4.7° in the turn; 1 per second gave 18.3° and 4.1°.
- **5 per second already gives most of the gain.**
- A model, without wind, vibration or gyro error. Step 1 makes it a host test; a recording of a real receiver must confirm it.

## The gyro calibration comes first

After a restart in flight, the gyro calibration starts again whenever the track turns by more than 1 deg/s (`RS_GYROCAL_GPS_TURN_DPS`, over
55 km/h). It needs 5 s without that. In straight flight at 10 per second with 0.1° of random noise, 45% of the positions are over the limit and
the longest quiet time was 1.8 s: **the calibration might never end, and the attitude never come back.**

The check stays as it is: a turn rate over 1 s was proposed, and the answer is "not for now" (owner, 2026-12-30). So the rate must wait:

- The node asks for 10 per second **only when the gyro offset is accepted**.
- After a restart of the node alone, the receiver may still send 10. The node then asks for 1 per second first, calibrates, and asks for 10 again.
- **What is left:** if the receiver does not obey that first request, the calibration may not end and roll and pitch stay empty. It is a loss, not a wrong
  value, but it is new. Step 3 tests it. **No flight with the new image until the owner has seen that result.**

## What RB-01 does, and what we take

From `roastbeef/main/gps.go` (`initGPSSerial()`, `writeUbloxGenericCommands()`):

| RB-01 | RB-11 |
|---|---|
| finds the speed, sends everything without waiting for an answer, opens again at 115200 | one command at a time, each answered (`UBX-ACK-ACK`), or stop |
| 10 per second (`UBX-CFG-RATE`), 115200 baud (`UBX-CFG-PRT`) | the same |
| GLL and VTG off, GSA and GSV every 5th | the same, but GSA and GSV only **after** the faster rate has been seen |
| `UBX-CFG-GNSS`: chooses the satellite systems | **not sent**: the choice of systems stays as the receiver has it |
| airborne model, under 2 g (`UBX-CFG-NAV5`) | question 3 |
| time pulse off, interference monitor | not sent |

The commands, in this order. None is saved in the receiver, so removing its power undoes them all.
**GSA comes late on purpose:** RB-01 uses this receiver as its GNSS backup only with a GSA not older than 3 s (`gnss-backup-rb-serial.md` in roastbeef). One in five
is fast enough at 5 or 10 positions per second, and too slow at one per second.

| # | What | Message | Bytes |
|---|---|---|---|
| 1 | GLL off | `UBX-CFG-MSG` | `B5 62 06 01 08 00 F0 01 00 00 00 00 00 00 00 2A` |
| 2 | VTG off | `UBX-CFG-MSG` | `B5 62 06 01 08 00 F0 05 00 00 00 00 00 00 04 46` |
| 3 | UART1 at 115200 baud | `UBX-CFG-PRT` | `B5 62 06 00 14 00 01 00 00 00 C0 08 00 00 00 C2 01 00 03 00 03 00 00 00 00 00 AC 5E` |
| 4 | a fix every 100 ms | `UBX-CFG-RATE` | `B5 62 06 08 06 00 64 00 01 00 01 00 7A 12` |
| 5 | GSA every 5th fix | `UBX-CFG-MSG` | `B5 62 06 01 08 00 F0 02 00 05 00 05 00 00 0B 59` |
| 6 | GSV every 5th fix | `UBX-CFG-MSG` | `B5 62 06 01 08 00 F0 03 00 05 00 05 00 00 0C 60` |

**Which receivers.** From the u-blox documents:

- **NEO-M8N: at most 5 per second with GPS and GLONASS together**, its default, and 10 with one system. NEO-M8Q: 10 and 18.
- **M10**: its interface description (protocol 34.10) lists only `UBX-CFG-VALSET` to change settings, so the commands above may be refused. Keys:
  `CFG-RATE-MEAS` 0x30210001, `CFG-UART1-BAUDRATE` 0x40520001. It starts at 38400 baud. RB-01 sends it the old commands too: to check there.
- u-blox 7, the one we have: its data sheet was not read. To measure.
- Not u-blox: no answer, so nothing changes.

## How it behaves

**Rule: a failure leaves the settings of before.** No answer, a refusal, a wrong answer, silence after a change, or a rate that does not come: the
node puts back what it changed, says so once in `$RBDIA`, and does not try again until the next power-on.

1. Find the speed as today, wait for good sentences and for the gyro offset.
2. **Read the current settings** (rate, port, sentences) and keep them. No answer in 1.5 s, twice: no wire or no u-blox. Nothing has been changed, so
   go on as today. (u-blox promises an answer within 1 s.)
3. Commands 1 and 2, then 3. Change our own speed and wait for good sentences.
4. Command 4. Count the `RMC` for 10 s and say the real rate in `$RBDIA`. 5 per second is accepted. Then commands 5 and 6.
5. **A failure in 3 or 4:** write back the settings of step 2, in the opposite order, and listen at the old speed. If that is not answered either, the search
   for the speed of today finds the receiver wherever it is. `RMC` and `GGA` are never touched, and GLL and VTG are used by nobody here.
6. **The receiver restarts** and falls back to its own settings: after 2.5 s of silence look first at the speed found in step 1, then
   configure again, once. Today that takes 10 s or more.

**The position is never made worse to get the rate.** Roll and pitch go empty 3 s after the last fix, as today: nothing here hides a loss.

## New positions only

**Built 2026-12-31** (owner): some receivers send ten sentences per second, but the position changes once per second. Such a sentence is
recognised, and the correction uses only new positions, with the time between them (`RB02_GpsRate.h`, the same file as in rb-esp).
A repeated one keeps the last correction, for 1.5 s at most. The owner flies it with the attitude filter using every new position.
For step 4 of the list above: "the real rate" is `realRate`, the new positions per second, not the count of the `RMC`.

## Steps

- [ ] **1. Host tests first.** The simulation above as a test, at 1, 5 and 10 per second. A restart in flight with a receiver at 10 per second.
      Everything else that depends on the rate: in-flight compass calibration, `MAGALIGN`, the 10 s before roll and pitch come back.
- [ ] **2. Commands**, in `rs_core`: a pure `rs_ubx` that builds a frame and recognises an answer among the NMEA. Each frame byte for byte, a
      refusal, a wrong checksum, an answer cut in two. Binary bytes never reach USB.
- [ ] **3. Behaviour**, in `rs_gps`: the list above, against a simulated receiver: no wire, not u-blox, already at 115200, restarts in flight, gives only 5.
      **A failure at each command in turn** (no answer, refusal, silence): the settings and the sentences of before must be back.
- [ ] **4. Port**, in `rs_platform`: the transmit pin, and a receive buffer of 2048 bytes. A compass fit held the loop for 397 ms once.
- [ ] **5. Image** `RB-11-C3-GY91-GNSS-TTL-10HZ`, the only one with the pin. Wiring in `docs/hardware.md`, sentences in `docs/protocol.md`, a requirement
      and a hazard in `docs/certification/`.
- [ ] **6. [hardware] Bench**, each receiver: an hour at the new rate, no bad line, power removed and given back, wire removed. Record its track at rest and in a car, and
      put the recording through step 1.
- [ ] **7. [hardware] RB-01** reads the passed-on sentences at 10 per second: position, satellites, load, and that it still counts as the GNSS backup. Read-only for us; a problem goes to roastbeef.
- [ ] **8. [hardware] Flight**: attitude at the entry and exit of turns against a reference, with both images. Then decide the default.

Steps 1 to 5 need no hardware. One pull request for step 1, one for 2 to 5.

## Questions for the owner

| # | Question | Answer |
|---|---|---|
| 1 | Which pin goes to the RX of the GPS? | **GPIO 6** (owner, 2026-12-30), next to the receive pin 7 |
| 2 | Which receivers must work? | **the u-blox 7 we have, and M8** (owner, 2026-12-30). M10 later |
| 3 | Send the airborne model, as RB-01 does? It changes how the receiver smooths speed and track | open. Proposed: yes, as a separate change, after step 6 has measured it |
| 4 | On a NEO-M8N: 5 per second with two satellite systems, or 10 with GPS alone? | open. Proposed: 5 with two, most of the gain and more satellites |
| 5 | May the calibration check use the turn rate over 1 s? | **not for now** (owner, 2026-12-30). The order above replaces it |

**Decided on 2026-12-31:**

- A builder may start, to a pull request. **No flight before the owner has seen the test of the gyro calibration.**
- The pilot switches it: `$RBCMD,GPSRATE` with 1 (off), 5 or 10, on USB, with confirmation. Off after an update.
- The attitude uses every new position, at the real rate.
- Questions 3 and 4 stay open: the first version sends only the six commands of the table.

## Sources

- RB-01: `roastbeef/main/gps.go`, read 2026-12-30.
- u-blox: NEO-M8 data sheet UBX-15031086, table 1; M10 SPG 5.10 interface description UBX-21035062, 3.9, 3.10 and chapter 4.
- The need and the limits: `gps-10hz.md`, in the pull request #9.
