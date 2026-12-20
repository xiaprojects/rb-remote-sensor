# The compass calibration no longer refuses unequal axes

**Status:** open, accepted by the owner on 2026-12-20 (PLAN D16): the limit is not to be put back for now.

## What it is

rb-esp refuses a fit whose largest half axis is over 1.6 times the smallest (`RB02_COMPASS_CAL_SCALE_RATIO_MAX`), as
`IMPLAUSIBLE`. Here `RB02_CompassCollector_Fit()` accepts it, normalises the axes and saves the calibration;
`rs_compass.c` sends `$RBDIA,1,MAG,axes very unequal; normalised: check the heading`. `MAGCAL,LEVEL` still refuses.

## Why it matters

A good chip measures about the same field on every axis. A large difference usually means a weak axis, steel close to the
board, or turns that did not show one axis well. The calibration can then be wrong with a small residual, and it replaces
the good one that was stored.

Seen on the board on 2026-12-20: one `MAGCAL,GROUND` ended `IMPLAUSIBLE` with a residual of only 1.93%. The same board later
gave half axes of 33.1, 30.8 and 34.5 uT, a ratio of 1.12, and a heading the owner checked against a certified compass. So
the refused one was probably a bad calibration, which would be accepted today if its axes were within 10 to 120 uT. Its
values were not printed then, so this is not proven.

## What still protects

Coverage of 80% of the sectors, the dead-axis check, 10 to 120 uT per axis, the 4% residual, and the warning.

## Ways to close it

1. Put the 1.6 limit back: remove the last block of `RB02_CompassCollector_Fit()` and `test_unequal_axes_are_normalised`.
2. Keep the old calibration when the new one is very unequal, and ask for `MAGCAL,ACCEPT`.
3. A wider limit, for example 2.5, once there are numbers from aircraft.

Until then: after the warning, compare the heading with a reference, or `MAGCAL,GROUND` again. Read the calibration
with `$RBCMD,CALIBRATION` before starting a new one, so that the old one can be written back.
