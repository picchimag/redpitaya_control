"""Digitally triggered 3-input logger with clock-counting markers.

    IN1       energy, boxcar-averaged over n_avg samples
    IN2       the 1 s-period square wave that defines the piezo direction,
              derived from the reference standard -- so every edge is both a
              direction change and an instant of known absolute time
    DIO pin   pulse trigger (exp_p[0] by default)

Same logger as trig_logger_example.py, with mark_en set: every direction
change on IN2 also writes a record carrying direction code 2 and the flip
index in place of the energy. One signal does both jobs -- the direction
column of the event records is unchanged, and the markers come free from the
same transitions. They are a reciprocal frequency measurement of the board's
own clock, gated by the reference, so the event timestamps can be put on the
reference timebase in analysis -- without feeding the standard into the ADC
clock, which risks the MMCM losing lock.

The old trig_logger design has none of this; it is a separate bitstream and a
separate driver. See redpitaya_fpga/docs/trig_logger_clock_count.md.
"""
from redpitaya_control.redpitaya_dev import redpitaya_dev
from redpitaya_control.trig_logger_clock_count import (
    TrigLoggerClockCount, unpack, load_run, unwrap_ts, fit_clock,
    counter_to_unix, split_markers, unpack_markers, clock_from_markers,
    counter_to_ref, duty_from_markers, check_ref_rate)
import os
import numpy as np

# SETTINGS

# Everything you would normally touch is here. Nothing below needs editing.
RP_HOST  = os.environ.get("RP_HOST", "171.64.56.120")
OUT_DIR  = "run1"
DURATION = 60          # seconds of acquisition; None = run until Ctrl+C

N_AVG        = 4       # boxcar length in SAMPLES, power of two, <= 2048.
                       # 256 samples = 2.05 us at 125 MHz. The divide is a
                       # right shift, which is why it must be a power of two.
N_DELAY      = 8       # trigger edge -> energy latch, in CLOCK CYCLES of
                       # 8 ns each (no prescaler), so 625 = 5.0 us. The boxcar
                       # costs ~3 cycles of pipeline, so the stored average
                       # ends ~24 ns before this deadline.
MARK_EN      = True    # write a marker on every IN2 direction change
DIR_THR      = 0.0     # KEEP AT 0 while marking: a dead zone turns one
                       # reference edge into two code changes, hence two
                       # markers, and the interval identity breaks. It is
                       # also the right setting for a square-wave direction
                       # drive -- the dead zone is for a slow analog signal
                       # that lingers near zero.
DIR_THR_POS  = None    # set both of these to override DIR_THR with an
DIR_THR_NEG  = None    # asymmetric pair, e.g. +0.15 / -0.05
REF_HZ       = 1.0     # wave on IN2: 1 Hz = the 1 s period that drives the
                       # piezo direction
FLIP_PERIOD_S = 0.5 / REF_HZ   # seconds per flip-index step = half the
                       # period, since each period has a rising and a falling
                       # edge. Leave this as half the period even when using
                       # PARITY below; the index does the rest.
PARITY       = None    # None = use every edge. Only valid if IN2 is a
                       # SYMMETRIC square wave -- clock_from_markers()
                       # measures the duty cycle and refuses if it is not,
                       # rather than return a quietly biased rate.
                       # 0 or 1 = use only one polarity of edge. Those are a
                       # full period apart whatever the duty cycle, so a
                       # 1 PPS pulse train works unchanged. Costs half the
                       # markers (~sqrt(2) on sigma_fit); for a PPS prefer
                       # the parity on the RISING edge, the instant the
                       # standard specifies.
TRIG_SEL     = 0       # which DIO pin: 0-7 = exp_p[0..7], 8-15 = exp_n[0..7]
TRIG_INVERT  = 0       # 1 = trigger on the falling edge
TRIG_DEAD    = 0       # extra holdoff after each record (debounce), also in
                       # CLOCK CYCLES -- 125 cycles = 1 us. Total dead time is
                       # N_DELAY + TRIG_DEAD; triggers inside it are rejected
                       # and counted in `skipped`.
FLUSH_MS     = 100     # publish a partially filled buffer this often, so a
                       # low trigger rate still produces data (0 = never)
FRAME_LEN    = 4096    # records per buffer before the ping-pong swap, 1..4096.
                       # Lower = lower latency, more drain round-trips.
TIE_PERIOD_S = 1.0     # how often to write a clock tie-point

# Two different clock files come out of a run, and they are not the same thing:
#   tiepoints.csv   host UNIX time <-> FPGA counter, one line per TIE_PERIOD_S.
#                   Limited by the SSH round trip, so milliseconds at best. It
#                   is what puts the run on a wall clock.
#   clock_cal.json  the rate measured against the reference on IN2, from the
#                   markers. Parts in 1e13 over an hour. It is what makes the
#                   SPACING between events accurate.
# The markers themselves stay in events_*.bin either way; clock_cal.json is a
# derived summary, and write_clock_cal() can rebuild or redo it at any time.

# CONNECT AND SETUP. The JSON file contains the FPGA bitfile name and the register map.

dev = redpitaya_dev(RP_HOST, "config/trig_logger_clock_count.json")
dev.base.load_bitfile()

log = TrigLoggerClockCount(dev)

log.configure(
    n_avg=N_AVG,
    n_delay=N_DELAY,
    dir_thr=DIR_THR,
    dir_thr_pos=DIR_THR_POS,
    dir_thr_neg=DIR_THR_NEG,
    trig_sel=TRIG_SEL,
    trig_invert=TRIG_INVERT,
    trig_dead=TRIG_DEAD,
    flush_ms=FLUSH_MS,
    frame_len=FRAME_LEN,
    mark_en=MARK_EN,
)

# Bring-up check before arming: is the trigger pin the one you think it is, has
# the boxcar primed, does the direction read sensibly, and -- with the
# reference connected -- is `marks` already climbing?
print("status before arming:")
for k, v in log.status().items():
    print(f"  {k:>11} = {v}")

# ACQUIRE. Ctrl+C stops cleanly; files are fsync'd as they go, so an
# interrupted run keeps everything already written.
print(f"\nlogging to {OUT_DIR}/ ...")
n = log.run(duration=DURATION, output_dir=OUT_DIR,
            tie_period_s=TIE_PERIOD_S,
            clock_cal=dict(flip_period_s=FLIP_PERIOD_S, parity=PARITY))


# OFFLINE readout and analysis. split_markers() FIRST: the file holds both
# streams, and a marker decoded as an event would be a direction-0 record with
# a nonsense energy, silently polluting the energy spectrum. unpack() refuses
# a stream that still contains markers rather than let that happen.

raw = load_run(f"{OUT_DIR}/events_*.bin")
events, markers = split_markers(raw)
print(f"\n{len(raw)} records = {len(events)} events + {len(markers)} markers")

ts, energy, direction = unpack(events)

if len(ts):
    # Clock cycles -> seconds within the run, and -> absolute UNIX time via the
    # tie-points. unwrap_ts() matters only past the 6.5-day counter wrap.
    t_rel = log.seconds(unwrap_ts(ts) - ts[0])
    a, b, ppm = fit_clock(f"{OUT_DIR}/tiepoints.csv")
    t_abs = counter_to_unix(unwrap_ts(ts), a, b)
    print(f"span      : {t_rel[-1]:.3f} s")
    print(f"rate      : {len(ts) / max(t_rel[-1], 1e-9):.1f} triggers/s")
    print(f"crystal   : {b:.6f} ns/cycle ({ppm:+.2f} ppm vs the host clock)")

    for d, name in ((1, "+1"), (0, " 0"), (-1, "-1")):
        sel = direction == d
        if sel.any():
            print(f"dir {name}    : {sel.sum():>7} records, "
                  f"mean energy {energy[sel].mean():>8.1f}")
        else:
            print(f"dir {name}    : {0:>7} records")

    print(f"dropped   : {log.dropped()}  (host too slow: both buffers full)")
    print(f"skipped   : {log.skipped()}  (triggers inside the dead time)")

# THE CLOCK, measured against the reference. ppm_fit is the number to quote:
# a single interval is dominated by the +-1-count quantisation (sigma_inst),
# not by the oscillator, so do not read one f_inst as physical.
if len(markers) >= 2:
    m_ts, m_idx = unpack_markers(markers)

    # What IN2 actually looks like, measured in FPGA cycles, so it needs no
    # reference: ~0.5 is a symmetric square wave and every edge is usable.
    duty, n_even, n_odd = duty_from_markers(m_ts, m_idx)
    print("")
    print(f"IN2 duty cycle from the markers: {duty:.4f} "
          f"({n_even} even-index flips, {n_odd} odd)")
    if PARITY is None and abs(duty - 0.5) > 0.02:
        print("  -> not symmetric: set PARITY = 0 or 1 above, or "
              "clock_from_markers() will refuse")

    # The other thing FLIP_PERIOD_S assumes: that the reference kept ONE rate
    # for the whole run. A change part way through leaves the duty cycle at
    # 0.5, so only this sees it.
    rate = check_ref_rate(m_ts, m_idx)
    print(f"IN2 rate: {rate['cycles_per_flip']:.0f} cycles per flip "
          f"(spread {rate['spread']:.1e}, {rate['n_outliers']} outliers)")
    if rate['changes']:
        print(f"  -> the reference CHANGED RATE at flip index "
              f"{rate['changes']}: split the markers there and analyse each "
              f"stretch with its own FLIP_PERIOD_S")

    clk = clock_from_markers(m_ts, m_idx, flip_period_s=FLIP_PERIOD_S,
                             parity=PARITY)
    print(f"\nclock vs the reference on IN2 ({len(markers)} markers, "
          f"{clk['n_lost']} lost)")
    print(f"  fit      : {clk['f_fit'] / 1e6:.9f} MHz "
          f"({clk['ppm_fit']:+.4f} ppm), sigma {clk['sigma_fit']:.2e}")
    print(f"  per gate : scatter {clk['ppm_inst'].std():.4f} ppm, "
          f"counting noise alone {clk['sigma_inst'].mean() * 1e6:.4f} ppm")
    if log.status()['mark_lost']:
        print("  WARNING: mark_lost is set -- a marker was overwritten before "
              "it reached the BRAM port (chatter on IN2?)")

    # Event times on the reference timebase, seconds since the first marker.
    # This is the point of the whole exercise: piecewise-linear between
    # markers, so the oscillator's drift between one edge and the next is
    # taken out rather than fitted away.
    if len(ts):
        t_ref = counter_to_ref(unwrap_ts(ts), m_ts, m_idx,
                               flip_period_s=FLIP_PERIOD_S, parity=PARITY)
        drift_ms = (t_ref - t_rel) * 1e3
        print(f"  events placed on the reference: "
              f"{t_ref[0]:.6f} .. {t_ref[-1]:.6f} s "
              f"(correction {drift_ms.min():+.3f} .. {drift_ms.max():+.3f} ms "
              f"vs the nominal 8 ns tick)")
elif MARK_EN:
    print("\nno markers: is the reference square wave actually on IN2, and is "
          "dir_thr 0?")
