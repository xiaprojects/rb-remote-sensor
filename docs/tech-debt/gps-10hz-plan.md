# Plan: 10 positions per second from a directly connected GPS

Issue: #8. **Status:** plan, 2026-12-30, not started. **Safety impact: yes**, the GPS corrects roll and pitch.
Only for a receiver wired to the node (`GNSS-TTL`). With `GNSS-USB` the master decides the rate.

## In short

- RB-01 already does it for u-blox receivers. We port its commands and add what an aircraft node needs: ask first, check, go back.
- **It needs one more wire**, from the node to the RX of the GPS. Without it nothing changes.
- The gain is at the start of a turn. In a simulation the worst roll error while rolling into a turn falls from 16 to 5 degrees.
- The cost is noise in a steady turn, and one check in our code that must change first (step 1).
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

## One thing to change first

After a restart in flight, the gyro calibration starts again whenever the track turns by more than 1 deg/s (`RS_GYROCAL_GPS_TURN_DPS`, over
55 km/h). It needs 5 s without that. In straight flight at 10 per second with 0.1° of random noise, 45% of the positions are over the limit and
the longest quiet time was 1.8 s: **the calibration might never end, and the attitude never come back.** For this check only, the turn rate
must be measured over at least 1 s. The filter keeps its own value and its constants. This needs the owner's approval.

## What RB-01 does, and what we take

From `roastbeef/main/gps.go` (`initGPSSerial()`, `writeUbloxGenericCommands()`):

| RB-01 | RB-11 |
|---|---|
| finds the speed, sends everything without waiting for an answer, opens again at 115200 | one command at a time, each answered (`UBX-ACK-ACK`), or stop |
| 10 per second (`UBX-CFG-RATE`), 115200 baud (`UBX-CFG-PRT`) | the same |
| GLL and VTG off, GSA and GSV every 5th | GLL and VTG off, GSA and GSV once a second: RB-01 shows the satellites, and the line stays light |
| `UBX-CFG-GNSS`: chooses the satellite systems | **not sent**: the choice of systems stays as the receiver has it |
| airborne model, under 2 g (`UBX-CFG-NAV5`) | question 3 |
| time pulse off, interference monitor | not sent |

The commands, in this order. None is saved in the receiver, so removing its power undoes them all.

| # | What | Message | Bytes |
|---|---|---|---|
| 1 | GLL off | `UBX-CFG-MSG` | `B5 62 06 01 08 00 F0 01 00 00 00 00 00 00 00 2A` |
| 2 | VTG off | `UBX-CFG-MSG` | `B5 62 06 01 08 00 F0 05 00 00 00 00 00 00 04 46` |
| 3 | GSA every 10th fix | `UBX-CFG-MSG` | `B5 62 06 01 08 00 F0 02 00 0A 00 0A 00 00 15 81` |
| 4 | GSV every 10th fix | `UBX-CFG-MSG` | `B5 62 06 01 08 00 F0 03 00 0A 00 0A 00 00 16 88` |
| 5 | UART1 at 115200 baud | `UBX-CFG-PRT` | `B5 62 06 00 14 00 01 00 00 00 C0 08 00 00 00 C2 01 00 03 00 03 00 00 00 00 00 AC 5E` |
| 6 | a fix every 100 ms | `UBX-CFG-RATE` | `B5 62 06 08 06 00 64 00 01 00 01 00 7A 12` |

**Which receivers.** From the u-blox documents:

- **NEO-M8N: at most 5 per second with GPS and GLONASS together**, its default, and 10 with one system. NEO-M8Q: 10 and 18.
- **M10**: its interface description (protocol 34.10) lists only `UBX-CFG-VALSET` to change settings, so the commands above may be refused. Keys:
  `CFG-RATE-MEAS` 0x30210001, `CFG-UART1-BAUDRATE` 0x40520001. It starts at 38400 baud. RB-01 sends it the old commands too: to check there.
- u-blox 7, the one we have: its data sheet was not read. To measure.
- Not u-blox: no answer, so nothing changes.

## How it behaves

1. Find the speed as today, and wait for good sentences.
2. Send command 1. **No answer in 1.5 s, twice: no wire or no u-blox.** Say so once in `$RBDIA` and go on as today. (u-blox promises an answer within 1 s.)
3. Commands 2 to 4, then 5. Change our own speed and wait for good sentences.
4. Nothing good in 2.5 s: go back to the old speed, and do not try again until the next power-on.
5. Command 6. Count the `RMC` for 10 s and say the real rate in `$RBDIA`. 5 per second is accepted.
6. **The receiver restarts** and falls back to its own speed: after 2.5 s of silence look first at the speed found in step 1, then
   configure again. Today that takes 10 s or more.

**The position is never made worse to get the rate.** Roll and pitch go empty 3 s after the last fix, as today: nothing here hides a loss.

## Steps

- [ ] **1. Host tests first.** The simulation above as a test, at 1, 5 and 10 per second. The calibration check over 1 s, with a test that fails today.
      Everything else that depends on the rate: in-flight compass calibration, `MAGALIGN`, the 10 s before roll and pitch come back.
- [ ] **2. Commands**, in `rs_core`: a pure `rs_ubx` that builds a frame and recognises an answer among the NMEA. Each frame byte for byte, a
      refusal, a wrong checksum, an answer cut in two. Binary bytes never reach USB.
- [ ] **3. Behaviour**, in `rs_gps`: the list above, against a simulated receiver: no wire, not u-blox, refuses the rate, already at 115200, does not
      come back after the change, restarts in flight, gives only 5.
- [ ] **4. Port**, in `rs_platform`: the transmit pin, and a receive buffer of 2048 bytes. A compass fit held the loop for 397 ms once.
- [ ] **5. Image** `RB-11-C3-GY91-GNSS-TTL-10HZ`, the only one with the pin. Wiring in `docs/hardware.md`, sentences in `docs/protocol.md`, a requirement
      and a hazard in `docs/certification/`.
- [ ] **6. [hardware] Bench**, each receiver: an hour at the new rate, no bad line, power removed and given back, wire removed. Record its track at rest and in a car, and
      put the recording through step 1.
- [ ] **7. [hardware] RB-01** reads the passed-on sentences at 10 per second: position, satellites, load. Read-only for us; a problem goes to roastbeef.
- [ ] **8. [hardware] Flight**: attitude at the entry and exit of turns against a reference, with both images. Then decide the default.

Steps 1 to 5 need no hardware. One pull request for step 1, one for 2 to 5.

## Questions for the owner

| # | Question | Proposed |
|---|---|---|
| 1 | Which pin goes to the RX of the GPS? 0, 1, 3 and 6 are free | GPIO 6, next to the receive pin 7 |
| 2 | Which receivers must work? | the u-blox 7 we have, and M8. M10 later |
| 3 | Send the airborne model, as RB-01 does? It changes how the receiver smooths speed and track | yes, as a separate change, after step 6 has measured it |
| 4 | On a NEO-M8N: 5 per second with two satellite systems, or 10 with GPS alone? | 5 with two: most of the gain, and more satellites |
| 5 | May the calibration check use the turn rate over 1 s? | yes: without it 10 per second is not safe after a restart in flight |

## Sources

- RB-01: `roastbeef/main/gps.go`, read 2026-12-30.
- u-blox: NEO-M8 data sheet UBX-15031086, table 1; M10 SPG 5.10 interface description UBX-21035062, 3.9, 3.10 and chapter 4.
- The need and the limits: `gps-10hz.md`, in the pull request #9.
