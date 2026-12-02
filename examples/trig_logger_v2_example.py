"""Digitally triggered 3-input logger, v2 driver: high rate, runs for weeks.

Same FPGA and same records as trig_logger_example.py -- only the host side
differs. See docs/trig_logger_v2.md for why, and for what the knobs at the
bottom actually protect you from.

    IN1       energy, boxcar-averaged over n_avg samples
    IN2       piezo direction, thresholded to -1 / 0 / +1
    DIO pin   pulse trigger (exp_p[0] by default)
"""
import os
import time

from redpitaya_control.redpitaya_dev import redpitaya_dev
from redpitaya_control.run_files import SegmentedRun
from redpitaya_control.trig_logger import (clock_from_markers, counter_to_ref,
                                           counter_to_unix, fit_clock,
                                           load_run, split_markers, unpack,
                                           unpack_markers, unwrap_ts)
from redpitaya_control.trig_logger_v2 import TrigLoggerV2

# SETTINGS -- everything you would normally touch is here.
RP_HOST  = os.environ.get("RP_HOST", "171.64.56.120")
RUN_DIR  = "runs/run1"
BASE     = "fe57"      # name stem for the subrun and segment files
DURATION = None        # seconds; None = run until Ctrl+C

# Front end. These set the MAXIMUM EVENT RATE: the module's dead time is
# N_DELAY + TRIG_DEAD cycles, so the ceiling is 125e6 / (N_DELAY + TRIG_DEAD + 1)
# events/s. log.bench() prints it alongside the measured host ceiling.
N_AVG        = 256     # boxcar length in SAMPLES, power of two, <= 2048.
                       # 256 samples = 2.05 us at 125 MHz.
N_DELAY      = 625     # trigger edge -> energy latch, in CLOCK CYCLES of
                       # 8 ns each (no prescaler), so 625 = 5.0 us. Put this
                       # on the flat top of the trapezoid. The boxcar costs
                       # ~3 cycles of pipeline, so the stored average ends
                       # ~24 ns before this deadline.
TRIG_DEAD    = 0       # extra holdoff after each record (debounce), in CYCLES
DIR_THR      = 0.0     # symmetric IN2 threshold in volts. Keep 0 with
                       # MARK_EN: a dead zone makes one physical edge cross
                       # two thresholds and emit two markers.
MARK_EN      = True    # write a marker record on every direction change, so
                       # the reference square wave on IN2 measures the FPGA
                       # clock (see docs/trig_logger_v2.md). Markers carry
                       # direction code 2 -- split_markers() before unpack().
FLIP_PERIOD_S = 0.5    # seconds between consecutive reference EDGES. A 1 Hz
                       # square wave has a rising and a falling edge per
                       # period, so 0.5 -- not 1.0.
DIR_THR_POS  = None    # set both to override DIR_THR with an asymmetric pair
DIR_THR_NEG  = None
TRIG_SEL     = 0       # which DIO pin: 0-7 = exp_p[0..7], 8-15 = exp_n[0..7]
TRIG_INVERT  = 0       # 1 = trigger on the falling edge
FLUSH_MS     = 100     # publish a partial buffer this often (0 = never)

# File layout. 8 bytes per record: at 50 ke/s that is 0.4 MB/s, ~240 GB/week.
SEGMENT_S    = 600     # seconds per .bin file
SUBRUN_S     = 3600    # seconds per subrun folder; a multiple of SEGMENT_S

# Long-run robustness. Defaults are fine; raise GIVE_UP_S if your network has
# outages longer than half an hour that you want ridden out rather than raised.
TIE_PERIOD_S   = 1.0   # how often to write a clock tie-point
KEEPALIVE_S    = 30    # ssh keepalive: what stops an idle link being dropped
READ_TIMEOUT_S = 20    # channel read timeout, so a half-open TCP raises
STALL_S        = 120   # reconnect if nothing has succeeded for this long
GIVE_UP_S      = 1800  # unbroken failure tolerated before run() raises
FSYNC_S        = 5.0   # fsync cadence for the open segment (0 = every buffer)
HEALTH_S       = 2.0   # how often to check the FPGA still has arm set. A PL
                       # reset (lost MMCM lock on the ADC clock, or an
                       # FCLK_RESET0_N pulse from the PS) zeroes the register
                       # bank with no error anywhere, and the logger just
                       # stops. On detection the settings are rewritten, the
                       # logger re-armed and a note recorded. 0 = no check.
PROGRESS_S     = 60    # one-line progress print (0 = silent)

# CONNECT AND SETUP. The JSON holds the bitfile name and the register map.
dev = redpitaya_dev(RP_HOST, "config/trig_logger.json")
dev.base.load_bitfile()

log = TrigLoggerV2(dev, read_timeout_s=READ_TIMEOUT_S, keepalive_s=KEEPALIVE_S)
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
    mark_en=MARK_EN,
)

# BRING-UP. trig_level confirms you are on the right DIO pin, avg_ready that
# the boxcar primed, energy_now / dir_now that the front end sees the signal --
# all without arming.
print("status:", log.status())

# Measure the link and both rate ceilings before committing to a long run.
for k, v in log.bench().items():
    print(f"  {k}: {v}")

# ACQUIRE.
sink = SegmentedRun(RUN_DIR, BASE, time.time(), segment_s=SEGMENT_S,
                    subrun_s=SUBRUN_S, clk_hz=log.clk_hz)
n = log.run(duration=DURATION, sink=sink, tie_period_s=TIE_PERIOD_S,
            give_up_s=GIVE_UP_S, stall_timeout_s=STALL_S,
            fsync_period_s=FSYNC_S, progress_period_s=PROGRESS_S,
            health_period_s=HEALTH_S)

print(f"{n} records, totals={log.totals}, retries={log.n_retries}, "
      f"duplicates dropped={log.n_duplicates}, "
      f"fpga_resets={log.n_fpga_resets}")
if log.n_fpga_resets:
    print(f"  !! the FPGA logic was reset {log.n_fpga_resets} time(s): the "
          f"timestamp restarted at 0 each time, so split the records at the "
          f"boundaries in the subrun _info.json notes before unwrap_ts(), and "
          f"fit the clock per interval. Chase the cause -- see "
          f"docs/trig_logger_v2.md.")

# READ BACK the first subrun. For a run of weeks do this per segment instead,
# using unwrap_near() with that segment's own tie-points -- the 46-bit counter
# wraps every 6.5 days.
seg = sorted(f for f in os.listdir(RUN_DIR) if f.startswith(BASE))
if seg:
    sub = os.path.join(RUN_DIR, seg[0])
    raw = load_run(os.path.join(sub, "*.bin"))

    # Markers come out FIRST, always: the mixed stream is not monotonic, and
    # unpack() refuses a stream that still contains them.
    ev, mk = split_markers(raw)
    ts, energy, direction = unpack(ev)
    print(f"{len(ev)} events and {len(mk)} markers in {seg[0]}")

    if len(mk) > 2:
        # The reference square wave measures this clock.
        c = clock_from_markers(*unpack_markers(mk), flip_period_s=FLIP_PERIOD_S)
        print(f"clock vs reference: {c['ppm_fit']:+.5f} ppm "
              f"+- {c['sigma_fit']:.2e} fractional, {c['n_lost']} marker(s) lost")
        print(f"  one {FLIP_PERIOD_S} s interval is only good to "
              f"{c['sigma_inst'][0]:.2e} -- f_inst scatter at that level is "
              f"quantisation, not the clock")
        # event times on the reference timebase, drift taken out
        mts, midx = unpack_markers(mk)
        t_ref = counter_to_ref(unwrap_ts(ts), mts, midx,
                               flip_period_s=FLIP_PERIOD_S)
        print(f"  {len(t_ref)} events placed over {t_ref[-1] - t_ref[0]:.3f} s "
              f"of reference time")
    elif len(ts):
        # No markers: fall back to the host-clock tie-points, ~0.1 ppm.
        a, b, ppm = fit_clock(os.path.join(sub, seg[0] + "_tiepoints.csv"))
        t_abs = counter_to_unix(unwrap_ts(ts), a, b)
        print(f"clock vs host: {b:.4f} ns/cycle ({ppm:+.1f} ppm), "
              f"span {(t_abs[-1] - t_abs[0]):.1f} s")
