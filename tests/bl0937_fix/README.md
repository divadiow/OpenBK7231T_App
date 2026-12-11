# BL0937 acquisition-window regression tests

Run from the application checkout with Python 3 and a host C compiler:

```sh
python3 tests/bl0937_fix/run_tests.py
```

Set `CC` to select GCC or Clang. The runner compiles the actual working-tree
`drv_bl0937.c` and `drv_pwrCal.c`, including the actual calibration command
handlers. Only platform/hardware, configuration storage, token input and
publication/trace-storage boundaries are substituted. Builds and executables
use a temporary directory; the runner makes no checkout or network changes.

Each of the 13 cases runs with tracing enabled, disabled, and excluded for legacy
Beken. Exact published float-bit and acquisition-state fingerprints are compared
between those builds. Literal expected readings independently check normal,
unequal and catch-up windows; delayed post-unmask clocks; zero-duration calls;
fractional calibration samples; tick wrap; inverted selector startup; pin
reinitialization; finite power-cache handling; and the existing integer API.
Trace assertions check initialization metadata, raw-count fields, the accepted
snapshot clock, and power before/after the existing PowerMax filter.

The reduced CSV fixtures preserve the acquisition inputs from three BK7231N
`bltrace1_ALT` hardware captures supplied on 6 December 2026. Their first line
contains each capture's own calibration, which the replay applies without
rewriting it:

| Fixture | Captured condition | Samples |
| --- | --- | ---: |
| `capture_low.csv` | Small load mostly off; logging changes from 3 to 1 | 104 |
| `capture_load.csv` | Approximately 60 W bulb, logging 3 | 128 |
| `capture_quiet.csv` | Same bulb, logging 0 | 128 |

Replay seeds the retained opposite phase from the first row's recorded count and
duration, then feeds every recorded CF1/CF count and snapshot/calculation time
through the real driver. Expected rates use the logged acquisition duration for
each channel. All 360 recorded samples are covered; these captures contain no
giant spike event. The tests establish the corrected bookkeeping, not a claim
that every historical spike mechanism has been explained.

The first pre-fix run passed the legacy API case and failed the ten initial
correction cases for the expected behavioral reasons. The fix then passed those
cases. The instrumentation variants and third capture extend the regression
coverage; they do not change the fix policy.
