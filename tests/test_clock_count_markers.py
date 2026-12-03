"""Self-checking tests for the direction-change clock markers, no board.

Two halves:

  * the record layout and the split, against bytes packed exactly as
    rtl/trig_logger_clock_count.v packs them;
  * the measurement itself, against a simulated oscillator with a known
    fractional error and a known drift, so the test fails if the recovered
    rate is wrong rather than merely self-consistent.

    python3 tests/test_clock_count_markers.py
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from redpitaya_control.trig_logger_clock_count import (MARK_CODE, TS_SPAN, TICK_NS,
                                           MarkerCal, check_ref_rate,
                                           clock_from_markers, counter_to_ref,
                                           dir_code, duty_from_markers,
                                           split_markers, unpack,
                                           unpack_markers, unwrap_idx,
                                           unwrap_ts, write_clock_cal)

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


def simulate_pps(f_true_hz, n_periods, period_s=1.0, pulse_s=0.1, seed=0):
    """Markers from a 1 PPS pulse train: a rising and a falling edge per
    period, pulse_s apart, so consecutive edges are NOT uniformly spaced.

    Edge 2n is the rising edge at n*period_s (the instant the standard
    specifies); edge 2n+1 is the falling edge pulse_s later.
    """
    rng = np.random.default_rng(seed)
    n = np.arange(n_periods)
    t = np.empty(2 * n_periods)
    t[0::2] = n * period_s
    t[1::2] = n * period_s + pulse_s
    ts = np.floor(f_true_hz * t + rng.uniform(0, 1)).astype(np.int64)
    idx = np.arange(2 * n_periods, dtype=np.uint16)
    return ts, idx


def test_pps_needs_a_parity():
    f_nom = 1e9 / TICK_NS
    f_true = f_nom * (1 + 17.0e-6)
    ts, idx = simulate_pps(f_true, n_periods=600, pulse_s=0.1)   # 10 min

    duty, n_even, n_odd = duty_from_markers(ts, idx)
    check("the duty cycle is measured from the markers alone",
          abs(duty - 0.1) < 1e-3, f"{duty:.5f} (pulse 0.1 s of 1.0 s)")
    check("both edge parities are present", n_even > 0 and n_odd > 0,
          f"{n_even} even, {n_odd} odd")

    # The default must refuse rather than return a confidently wrong rate.
    try:
        clock_from_markers(ts, idx, flip_period_s=0.5)
        refused = False
    except ValueError as e:
        refused = "not a symmetric square wave" in str(e)
    check("a non-symmetric wave is refused, not silently misfitted", refused)

    # What it WOULD have said, had it not refused. The fit is not wild -- the
    # MEAN spacing is still 0.5 s per index, two edges per period -- but it is
    # biased by ~1.7 ppm, four orders of magnitude worse than this method's
    # own precision, and that is exactly the kind of error that survives
    # unnoticed. The per-interval numbers, meanwhile, are visibly broken: a
    # 0.1 s gap read as 0.5 s reports the clock running at 5x.
    bad = clock_from_markers(ts, idx, flip_period_s=0.5, check_uniform=False)
    check("the unguarded fit is biased by ~1 ppm, not merely noisy",
          abs(bad['ppm_fit'] - 17.0) > 1.0,
          f"{bad['ppm_fit']:+.4f} ppm vs 17 true")
    check("while f_inst spans the duty ratio, 5x here",
          bad['f_inst'].max() / bad['f_inst'].min() > 4.0,
          f"{bad['f_inst'].min() / 1e6:.0f}..{bad['f_inst'].max() / 1e6:.0f} MHz")

    # One parity: same-polarity edges are a full period apart, whatever the
    # duty cycle, with flip_period_s unchanged.
    for par in (0, 1):
        got = clock_from_markers(ts, idx, flip_period_s=0.5, parity=par)
        check(f"parity={par} recovers the 17 ppm offset",
              abs(got['ppm_fit'] - 17.0) < 1e-3,
              f"{got['ppm_fit']:.6f} ppm, sigma {got['sigma_fit']:.2e}")

    # And the event timebase follows, to the same accuracy.
    t_true = (np.arange(0, 1200, 7) * 0.5)
    ctr = np.floor(f_true * t_true).astype(np.int64)
    t_ref = counter_to_ref(ctr, ts, idx, flip_period_s=0.5, parity=0)
    err = np.abs(t_ref - (t_true - 0.0))
    inside = (t_true >= 0) & (t_true <= 599.0)
    check("events land on the reference timebase within ~50 ns",
          err[inside].max() < 50e-9, f"max err {err[inside].max() * 1e9:.1f} ns")


def simulate_rate_change(f_true_hz, n_before, n_after, flip_s=0.5,
                         flip_s_after=0.25, seed=0):
    """Markers from a reference that changes rate part way through: the flip
    index keeps counting, but each step is worth less reference time after
    the change. flip_period_s cannot describe both halves."""
    rng = np.random.default_rng(seed)
    d = np.concatenate((np.full(n_before, flip_s),
                        np.full(n_after, flip_s_after)))
    t = np.concatenate(([0.0], np.cumsum(d)[:-1]))
    ts = np.floor(f_true_hz * t + rng.uniform(0, 1)).astype(np.int64)
    return ts, np.arange(t.size, dtype=np.uint16)


def test_reference_rate_change_is_caught():
    f_nom = 1e9 / TICK_NS
    f_true = f_nom * (1 + 17.0e-6)

    # A clean run: one rate, nothing to report.
    ts, idx, _ = simulate(f_true, n_marks=400)
    clean = check_ref_rate(ts, idx)
    check("a steady reference reports no rate change",
          clean['ok'] and clean['changes'] == [],
          f"{clean['cycles_per_flip']:.0f} cycles/flip, spread "
          f"{clean['spread']:.2e}, {clean['n_outliers']} outliers")

    # Lost markers must not look like one: dts/dk divides the gap out.
    keep = np.ones(ts.size, dtype=bool)
    keep[[37, 38, 120, 300]] = False
    gappy = check_ref_rate(ts[keep], idx[keep])
    check("lost markers are not mistaken for a rate change",
          gappy['changes'] == [], f"{gappy['n_outliers']} outliers")

    # 1 Hz for 400 flips, then 2 Hz: the duty cycle stays 0.5 either side, so
    # this is exactly the failure the duty check cannot see.
    ts, idx = simulate_rate_change(f_true, n_before=400, n_after=200)
    duty, _, _ = duty_from_markers(ts, idx)
    check("the duty check is blind to it (duty still ~0.5)",
          abs(duty - 0.5) < 0.02, f"duty {duty:.4f}")

    rate = check_ref_rate(ts, idx)
    check("the rate check finds it, at the right flip index",
          rate['changes'] == [400],
          f"changes at {rate['changes']}, {rate['cycles_per_flip']:.0f} "
          f"cycles/flip before")

    try:
        clock_from_markers(ts, idx, flip_period_s=0.5)
        refused = False
    except ValueError as e:
        refused = "changed rate" in str(e)
    check("and clock_from_markers refuses rather than fit both halves",
          refused)

    # What it would have said: the second half is read as twice as long as it
    # was, so the clock looks slow by a wide margin -- a wrong answer, but at
    # least not a plausible one.
    bad = clock_from_markers(ts, idx, flip_period_s=0.5, check_uniform=False)
    check("the unguarded fit is far off the true rate",
          abs(bad['ppm_fit'] - 17.0) > 1e4,
          f"{bad['ppm_fit']:+.0f} ppm vs 17 true")

    # Each stretch on its own, with its own flip_period_s, is still exact.
    for lo, hi, per, name in ((0, 400, 0.5, "before"), (400, 600, 0.25, "after")):
        got = clock_from_markers(ts[lo:hi], idx[lo:hi], flip_period_s=per)
        check(f"the {name} stretch fits on its own",
              abs(got['ppm_fit'] - 17.0) < 1e-2,
              f"{got['ppm_fit']:.5f} ppm with flip_period_s={per}")


# -------------------------------------------------------------- the cal file
def test_marker_cal_summary():
    import json
    f_nom = 1e9 / TICK_NS
    f_true = f_nom * (1 + 17.0e-6)
    ts, idx, _ = simulate(f_true, n_marks=2 * 600)             # 10 min at 2 Hz

    # A realistic stream: events between the markers, in counter order, fed
    # to the accumulator in buffer-sized chunks the way run() would.
    recs = [marker(int(t), int(k)) for t, k in zip(ts, idx)]
    n_ev = 0
    for i in range(0, len(recs), 3):                   # one event per 3 marks
        recs.insert(i, event(int(ts[min(i, ts.size - 1)]) + 5, 1234, 1))
        n_ev += 1
    stream = np.array(recs, dtype='<u8')

    cal = MarkerCal(flip_period_s=0.5)
    for i in range(0, stream.size, 97):
        cal.update(stream[i:i + 97].tobytes())         # bytes, as the sink gets
    s = cal.summary()

    check("the accumulator counts both streams",
          s['n_events'] == n_ev and s['n_markers'] == ts.size,
          f"{s['n_events']} events (expected {n_ev}), "
          f"{s['n_markers']} markers (expected {ts.size})")
    check("the saved calibration carries the true rate",
          s['ok'] and abs(s['ppm_fit'] - 17.0) < 1e-3,
          f"ppm_fit {s['ppm_fit']:.6f} +- {s['ppm_fit_err']:.2e}")
    check("and the span it covers, so it cannot be read out of context",
          abs(s['reference_span_s'] - 599.5) < 1e-6
          and s['flip_index_first'] == 0 and s['flip_index_last'] == ts.size - 1,
          f"{s['reference_span_s']} s, flips "
          f"{s['flip_index_first']}..{s['flip_index_last']}")
    check("it is strict JSON: no NaN or numpy types",
          isinstance(json.loads(json.dumps(s, allow_nan=False)), dict))

    # The refusals end up in the file instead of a wrong number.
    ts_p, idx_p = simulate_pps(f_true, n_periods=600, pulse_s=0.1)
    cal = MarkerCal(flip_period_s=0.5)
    cal.update(np.array([marker(int(t), int(k))
                         for t, k in zip(ts_p, idx_p)], dtype='<u8'))
    s = cal.summary()
    check("a refused fit is recorded as an error, not a rate",
          not s['ok'] and 'ppm_fit' not in s
          and 'symmetric square wave' in s['error'],
          f"error: {s['error'][:48]}...")
    check("with the measured duty cycle to say why",
          abs(s['duty'] - 0.1) < 1e-3, f"duty {s['duty']:.5f}")

    # ... and the same data with a parity set does produce one.
    cal = MarkerCal(flip_period_s=0.5, parity=0)
    cal.update(np.array([marker(int(t), int(k))
                         for t, k in zip(ts_p, idx_p)], dtype='<u8'))
    s = cal.summary()
    check("parity in the cal file recovers the rate from a PPS",
          s['ok'] and abs(s['ppm_fit'] - 17.0) < 1e-3 and s['parity'] == 0,
          f"ppm_fit {s['ppm_fit']:.6f}, parity {s['parity']}")


def test_sink_writes_clock_cal():
    import json, shutil, tempfile
    from redpitaya_control.run_files import HourlyFiles

    f_nom = 1e9 / TICK_NS
    f_true = f_nom * (1 + 17.0e-6)
    ts, idx, _ = simulate(f_true, n_marks=2 * 300)
    stream = np.array([marker(int(t), int(k)) for t, k in zip(ts, idx)],
                      dtype='<u8')

    d = tempfile.mkdtemp(prefix="clkcal_")
    try:
        sink = HourlyFiles(d, cal=lambda: MarkerCal(flip_period_s=0.5))
        sink.start(time.time_ns())
        for i in range(0, stream.size, 64):
            sink.write(stream[i:i + 64].tobytes())
        sink.close()

        p = os.path.join(d, "clock_cal.json")
        check("the sink writes clock_cal.json beside the records",
              os.path.exists(p))
        with open(p) as f:
            s = json.load(f)
        check("with the rate the markers measured",
              s['ok'] and abs(s['ppm_fit'] - 17.0) < 1e-3,
              f"ppm_fit {s['ppm_fit']:.6f}")

        # And it can be rebuilt from the records alone, which is the point of
        # keeping the raw markers: same answer, no reliance on the live run.
        os.remove(p)
        again = write_clock_cal(os.path.join(d, "events_*.bin"),
                                flip_period_s=0.5)
        check("write_clock_cal rebuilds it from the records offline",
              os.path.exists(p) and again['ok']
              and abs(again['ppm_fit'] - s['ppm_fit']) < 1e-9,
              f"{again['ppm_fit']:.6f} ppm from {again['n_markers']} markers")
    finally:
        shutil.rmtree(d, ignore_errors=True)


def main():
    for fn in (test_layout, test_unpack_refuses_markers,
               test_unwrap_ts_tolerates_interleaving, test_unwrap_idx,
               test_recovers_a_known_rate, test_fit_beats_a_single_interval,
               test_lost_marker_does_not_bias,
               test_counter_to_ref_removes_drift, test_pps_needs_a_parity,
               test_reference_rate_change_is_caught, test_marker_cal_summary,
               test_sink_writes_clock_cal):
        print(f"{fn.__name__}:")
        fn()
    n_fail = sum(1 for _, ok, _ in checks if not ok)
    print(f"\n{len(checks) - n_fail}/{len(checks)} checks passed")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
