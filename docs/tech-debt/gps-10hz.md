# GPS at 10 positions per second (RB-11)

Issue: #8. The same item for the RB-02 family: xiaprojects/rb-esp#176.

**Status:** technical debt, asked for by the maintainer on 2026-12-30. Not started. **Safety impact: yes**, the GPS corrects the attitude in turns.

## What is wanted

The device tells the GPS receiver to send 10 positions per second, and changes the speed of the serial line, which is too slow for that.

## Why

The attitude filter uses the GPS speed and track to correct for the turn. More positions per second give it a fresher correction.

- The filter is shared with the RB-02 family. In an aerobatic flight of October 2026 with an RB-02, reported by the maintainer, the
  attitude stayed right, was lost only in vertical figures, and was back within 7 seconds. RB-11 itself has not flown.
- So this is an improvement, not the repair of a fault seen in flight.

## How it is today

- `rs_gps_port_init()` (`rs_uart.c`) gives UART1 only a receive pin, GPIO 7 on the C3. Nothing is ever sent to the receiver.
- The speed is searched for: `GPSBAUD` first (9600), then the others, 4800 to 115200.
- `docs/hardware.md` lists GPIO 0, 1, 3 and 6 as free on the C3 model with a TTL receiver.
- The images that get their position over USB (`GNSS-USB`) are not concerned: their rate is the master's.

## Why the line speed must change

One `RMC` and one `GGA` are about 145 characters, 10 bits each on the line. An estimate, to be measured with the real receiver:

| | Needed | At 9600 | At 38400 | At 115200 |
|---|---|---|---|---|
| 1 per second | 1,450 bit/s | fits | fits | fits |
| 10 per second, `RMC` and `GGA` only | 14,500 bit/s | **does not fit** | fits | fits |
| 10 per second, with satellites in view and the rest | several times more | **does not fit** | may not fit | fits |

So the sentences that are not used should be switched off too.

## What it needs

- **A wire from a free pin of the node to the RX of the GPS**, 3.3 V. Which pin is the owner's choice, and the EMS model may have none.
- **The right commands.** They differ by maker and generation: u-blox has `UBX-CFG-RATE` and, on newer ones, `UBX-CFG-VALSET`; others have
  `PMTK` or `PCAS` sentences. `roastbeef/main/gps.go` already sends u-blox its rate and line speed: start there.
- **Without the wire:** a receiver that keeps its settings can be set once from a PC. That needs no code, only a page in the manual.

## Order of the steps

1. Find the speed at which the receiver is heard now.
2. Switch off the sentences that are not used.
3. Tell the receiver the new line speed, change our own, and wait for good sentences.
4. Ask for 10 per second, and measure what arrives.
5. If nothing good arrives within a few seconds, go back to the old speed. **The position must never be lost because of this function.**
6. Do it again when the receiver restarts: many forget their settings without power.

## Points to settle

- **The bank requirement of the filter is written for one position per second.** The turn rate comes from the difference between two tracks: at a tenth of a second
  the noise of the track counts ten times more. Check with replays before it reaches an aircraft, and change the filter only as a separate item.
- The time limits for a lost GPS, and everything that counts positions instead of seconds.
- Load of the processor and of the receive buffer.
- On or off by default. Proposal: off until flown.

## Accepted when

- Host tests: each command byte for byte, no answer, a wrong answer, a receiver already at the new speed, one that restarts.
- Replays: the attitude is not worse than with one position per second, in turns, straight flight and aerobatic figures.
- Bench, with each receiver to be supported: 10 per second measured for an hour, no lost sentence, power removed from the receiver and given back.
- Flight: attitude compared with a reference instrument, before and after.
