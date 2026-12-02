"""Self-checking tests for the direction-change clock markers, no board.

Two halves:

  * the record layout and the split, against bytes packed exactly as
    rtl/trig_logger.v packs them;
  * the measurement itself, against a simulated oscillator with a known
    fractional error and a known drift, so the test fails if the recovered
    rate is wrong rather than merely self-consistent.

    python3 tests/test_markers.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from redpitaya_control.trig_logger import (MARK_CODE, TS_SPAN, TICK_NS,
                                           clock_from_markers, counter_to_ref,
                                           dir_code, split_markers, unpack,
                                           unpack_markers, unwrap_idx,
                                           unwrap_ts)

checks = []


def check(name, ok, detail=""):
    checks.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"   {detail}" if detail else ""))


def event(ts, energy, direction):
    code = {0: 0, 1: 1, -1: 3}[direction]
    return np.uint64((np.uint64(energy & 0xFFFF) << np.uint64(48))
                     | (np.uint64(code) << np.uint64(46)) | np.uint64(ts))


def marker(ts, idx):
    return np.uint64((np.uint64(idx & 0xFFFF) << np.uint64(48))
                     | (np.uint64(MARK_CODE) << np.uint64(46)) | np.uint64(ts))


# ------------------------------------------------------------------ layout
def test_layout():
    stream = np.array([event(100, 4000, -1), marker(150, 0),
                       event(200, 4100, 1), event(300, 4200, 1),
                       marker(350, 1)], dtype='<u8')

    check("marker records carry code 2",
          list(dir_code(stream)) == [3, MARK_CODE, 1, 1, MARK_CODE],
          str(list(dir_code(stream))))

    ev, mk = split_markers(stream)
    check("split separates them", ev.size == 3 and mk.size == 2,
          f"{ev.size} events, {mk.size} markers")

    ts, energy, direction = unpack(ev)
    check("events decode unchanged",
          list(ts) == [100, 200, 300] and list(energy) == [4000, 4100, 4200]
          and list(direction) == [-1, 1, 1], f"{ts} {energy} {direction}")

    mts, midx = unpack_markers(mk)
    check("markers decode to timestamp and flip index",
          list(mts) == [150, 350] and list(midx) == [0, 1],
          f"{mts} {midx}")


def test_unpack_refuses_markers():
    """A marker decoded as an event is a direction-0 record with a nonsense
    energy -- silent pollution of the spectrum. unpack() must refuse."""
    stream = np.array([event(100, 4000, 1), marker(150, 0)], dtype='<u8')
    raised = None
    try:
        unpack(stream)
    except Exception as exc:
        raised = exc
    check("unpack() refuses a stream with markers still in it",
          isinstance(raised, ValueError) and "split_markers" in str(raised),
          repr(raised))
    ts, e, d = unpack(stream, strict=False)
    check("strict=False decodes anyway, for a deliberate look", ts.size == 2)


def test_unwrap_ts_tolerates_interleaving():
    """An event is stored n_delay cycles after the instant it carries, so a
    marker can land before an event with an earlier timestamp. A small
    decrease must NOT be read as a 46-bit wrap, which would add 2**46."""
    ts = np.array([1000, 1200, 1150, 1400], dtype=np.int64)   # one step back
    out = unwrap_ts(ts)
    check("a small decrease is not treated as a wrap",
          list(out) == [1000, 1200, 1150, 1400], str(list(out)))

    wrapped = np.array([TS_SPAN - 100, TS_SPAN - 50, 10, 60], dtype=np.int64)
    out = unwrap_ts(wrapped)
    check("a real wrap is still caught",
          bool(np.all(np.diff(out) > 0)) and out[-1] > TS_SPAN,
          str(list(out)))


def test_unwrap_idx():
    idx = np.array([65530, 65534, 2, 6], dtype=np.uint16)
    out = unwrap_idx(idx)
    check("the 16-bit flip index unwraps",
          list(np.diff(out)) == [4, 4, 4], str(list(out)))


# ------------------------------------------------------- the measurement
def simulate(f_true_hz, n_marks, flip_period_s=0.5, drift_ppm_per_s=0.0,
             seed=0):
    """Markers from an oscillator at f_true_hz, optionally drifting.

    The reference edges are exact; the FPGA counter is whatever this clock
    counted, truncated to an integer -- which is the +-1 count quantisation
    the real thing has.
    """
    rng = np.random.default_rng(seed)
    t = np.arange(n_marks) * flip_period_s
    # phase = integral of f(t) dt with a linear drift
    f = f_true_hz * (1.0 + drift_ppm_per_s * 1e-6 * t)
    phase = f_true_hz * (t + drift_ppm_per_s * 1e-6 * t**2 / 2.0)
    ts = np.floor(phase + rng.uniform(0, 1)).astype(np.int64)
    idx = np.arange(n_marks, dtype=np.uint16)
    return ts, idx, f


def test_recovers_a_known_rate():
    f_nom = 1e9 / TICK_NS
    f_true = f_nom * (1 + 17.0e-6)          # 17 ppm fast, a plausible XO
    ts, idx, _ = simulate(f_true, n_marks=2 * 600)      # 10 min at 2 Hz

    r = clock_from_markers(ts, idx, flip_period_s=0.5)
    err_ppm = r['ppm_fit'] - 17.0
    check("the fit recovers a 17 ppm offset",
          abs(err_ppm) < 0.001, f"got {r['ppm_fit']:.6f} ppm, err {err_ppm:.2e}")
    check("the quoted fit precision is believable",
          abs(err_ppm) * 1e-6 < 10 * r['sigma_fit'],
          f"err {abs(err_ppm)*1e-6:.2e} vs sigma {r['sigma_fit']:.2e}")
    check("no markers reported lost", r['n_lost'] == 0)

    # the per-interval numbers must be dominated by quantisation, and the
    # function must say so rather than letting them be over-interpreted
    scatter = r['f_inst'].std() / f_nom
    expected = r['sigma_inst'][0]
    check("per-interval scatter matches the +-1-count prediction",
          0.5 * expected < scatter < 2.0 * expected,
          f"scatter {scatter:.2e} vs predicted {expected:.2e}")
    check("a single 0.5 s interval is ~6.6e-9, not 1e-11",
          5e-9 < expected < 8e-9, f"{expected:.2e}")


def test_fit_beats_a_single_interval():
    f_true = (1e9 / TICK_NS) * (1 + 17e-6)
    ts, idx, _ = simulate(f_true, n_marks=2 * 3600)     # 1 h at 2 Hz
    r = clock_from_markers(ts, idx, flip_period_s=0.5)
    check("an hour of markers reaches the 1e-13 range",
          r['sigma_fit'] < 1e-12, f"sigma_fit {r['sigma_fit']:.2e}")
    check("which is >1000x better than one interval",
          r['sigma_fit'] < r['sigma_inst'][0] / 1000.0,
          f"{r['sigma_inst'][0]:.2e} -> {r['sigma_fit']:.2e}")


def test_lost_marker_does_not_bias():
    """A lost marker leaves a gap in the index. The reference time comes from
    the index, so the interval is still right -- it must not be mistaken for a
    clock that ran twice as fast."""
    f_true = (1e9 / TICK_NS) * (1 + 17e-6)
    ts, idx, _ = simulate(f_true, n_marks=2 * 600)
    keep = np.ones(ts.size, dtype=bool)
    keep[[100, 101, 400]] = False           # three markers never made it
    r = clock_from_markers(ts[keep], idx[keep], flip_period_s=0.5)
    check("the gap is reported", r['n_lost'] == 3, f"{r['n_lost']}")
    check("the rate is unaffected by the gap",
          abs(r['ppm_fit'] - 17.0) < 0.001, f"{r['ppm_fit']:.6f} ppm")
    check("no interval looks like a doubled rate",
          r['f_inst'].max() / r['f_inst'].min() < 1.001,
          f"spread {r['f_inst'].max()/r['f_inst'].min():.6f}")


def test_counter_to_ref_removes_drift():
    """The real deliverable: event timestamps on the reference timebase, with
    the oscillator's drift taken out."""
    f_nom = 1e9 / TICK_NS
    f_true = f_nom * (1 + 17e-6)
    ts, idx, _ = simulate(f_true, n_marks=2 * 600, drift_ppm_per_s=0.05)

    # "events" exactly on the reference edges: their recovered reference time
    # must be the edge time, whatever the clock did in between
    t_ref_true = np.arange(ts.size) * 0.5
    got = counter_to_ref(ts, ts, idx, flip_period_s=0.5)
    check("markers map back to their own reference times",
          np.allclose(got, t_ref_true, atol=1e-12),
          f"max err {np.abs(got - t_ref_true).max():.2e} s")

    # Independent events at known reference times, NOT built from the marker
    # counters -- otherwise np.interp would reproduce them by construction and
    # the test would prove nothing. Their counter value is what the drifting
    # clock would actually have counted by then, truncated.
    t_ev = np.arange(0.17, t_ref_true[-1] - 0.5, 0.31)
    phase_ev = f_true * (t_ev + 0.05e-6 * t_ev**2 / 2.0)
    ctr_ev = np.floor(phase_ev).astype(np.int64)
    got = counter_to_ref(ctr_ev, ts, idx, flip_period_s=0.5)
    err = np.abs(got - t_ev).max()
    # budget: +-1 count on the event and on each bracketing marker (8 ns
    # each), plus the curvature of the drift over one 0.5 s interval
    check("independent events land within ~50 ns of their true reference time",
          err < 50e-9, f"max err {err*1e9:.1f} ns")

    # the naive nominal conversion carries the full 17 ppm + drift error
    naive = (ctr_ev - ts[0]) * TICK_NS * 1e-9
    naive_err = np.abs(naive - t_ev).max()
    check("and beats the nominal 8 ns/cycle conversion by orders of magnitude",
          naive_err > 1000 * err, f"nominal err {naive_err*1e3:.2f} ms vs "
                                  f"{err*1e9:.1f} ns")


def main():
    for fn in (test_layout, test_unpack_refuses_markers,
               test_unwrap_ts_tolerates_interleaving, test_unwrap_idx,
               test_recovers_a_known_rate, test_fit_beats_a_single_interval,
               test_lost_marker_does_not_bias,
               test_counter_to_ref_removes_drift):
        print(f"{fn.__name__}:")
        fn()
    n_fail = sum(1 for _, ok, _ in checks if not ok)
    print(f"\n{len(checks) - n_fail}/{len(checks)} checks passed")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
