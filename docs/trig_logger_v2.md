# `trig_logger_v2` — high rate and multi-week runs

Host-side only. Same bitstream, same register map, same 64-bit record layout,
same analysis functions as v1. If v1 keeps up with your event rate and your
runs are short, there is no reason to switch.

## What set the rate in v1

Per 32 kB buffer, v1 spent **three ssh channels** — the drain script, then
`ack=1`, then `ack=0` — each a fresh `sh -lc` *login* shell on the board, plus
about a dozen fork/execs of `/opt/redpitaya/bin/monitor`, plus a
`for i in $(seq 1 100000)` whose argument expansion alone cost more than the
DMA transfer it was polling for. That is 50–100 ms of overhead per buffer:

    4096 records / 0.07 s  ≈  60 ke/s

against the ~200 ke/s the FPGA front end will do at `n_delay = 625`.

**The link was never the limit.** At 60 ke/s the records are 0.5 MB/s, a few
percent of what ssh on this board can carry (order 10 MB/s). The limit was
round trips, so that is what v2 attacks.

## What v2 does instead

One ssh channel for the whole run, with one long-lived Python process behind it
on the board (`rp_trig_drain.py`) speaking a framed binary protocol. A buffer
costs one round trip and no process spawns.

| | per buffer |
|---|---|
| v1 | 3 ssh channels + ~12 forks + base64 |
| v2 | 1 round trip on an open channel |

The ack of the previous buffer rides along with the next drain command instead
of taking two round trips of its own — and because the host only sends that
command once the previous buffer is on disk, **a buffer is still never acked
before it is safe.**

Measured protocol overhead on the host side of the pipe is ~30 µs, so the ssh
round trip (1–3 ms on a LAN) is all that is left. That puts the host ceiling
in the high hundreds of ke/s, limited by ssh bandwidth rather than latency, and
leaves the FPGA's own dead time as the thing that sets the event rate:

    max event rate = clk_hz / (n_delay + trig_dead + 1)

`log.bench()` measures the link and reports both ceilings and which one binds.
Run it before trusting any of the numbers above on your own network.

## The three v1 failure modes

**1. A corrupt reply killed the run.** v1 ran `base64.b64decode()` on the drain
reply. `binascii.Error` is a `ValueError`, which was *not* in `run()`'s
retriable set, so a single bad reply raised straight out of `run()` — and at a
high rate you run the drain script tens of times a second instead of
occasionally, so you meet rare corruption far more often. v2 drops base64
entirely (binary frames with an explicit byte count), parses strictly, rejects
a byte count that is not a whole number of records, and treats a malformed
reply as retriable. The buffer is un-acked at that point, so the retry re-reads
it.

**2. Channel exhaustion.** v1 opened three channels per buffer and closed only
`stdout`'s. At a few tens of buffers a second this can reach sshd's
`MaxSessions` (10 by default) and start raising `SSHException`, which burned
the retry budget until `run()` gave up — "fine at low rate, dies at high rate".
v2 opens one channel per run.

**3. fsync per buffer.** `run_files._fsync_write` fsync'd every 32 kB write. On
Windows `FlushFileBuffers` is slow enough to throttle the loop on its own. v2
calls `run_files.set_fsync_period()`: data is always `flush()`ed to the OS, and
a segment is still fsync'd before it is renamed to `.bin`, so a **closed
segment is exactly as durable as it was in v1**. The exposure is a bounded
amount of the *open* segment, and only to a power cut — a Python-side crash
loses nothing either way. `fsync_period_s=0` restores v1 behaviour.

## Running for weeks

Everything v1 gained for long runs is kept: armed once with the counter running
through the whole run, a buffer acked only after it is on disk, device errors
reconnecting instead of raising, the tie-point cadence resuming rather than
firing a catch-up burst after a stall, and `SegmentedRun`'s atomic
`.part` → `.bin` renames.

Added on top:

- **ssh keepalive** (`transport.set_keepalive`, default 30 s) plus TCP
  `SO_KEEPALIVE`. This is the piece v1 never had. "Dies after a few hours" is
  what an idle NAT or firewall state table does to a quiet connection; v1
  survived it by reconnecting after the fact, v2 keeps the connection from
  going quiet in the first place.
- **a read timeout on the channel** (`read_timeout_s`, default 20 s), so a
  half-open TCP connection raises instead of blocking forever. This is the one
  that matters most — a dead peer that never sends a RST gives you no
  exception to retry on, and the loop just stops.
- **a stall watchdog** (`stall_timeout_s`, default 120 s): reconnect if nothing
  has succeeded for that long even though nothing raised.
- **a retry budget in time, not in attempts.** v1's `max_retries=20` at
  `retry_wait_s=5` gave up after 100 s of trouble; over three weeks that is a
  near certainty. v2 retries with capped backoff until `give_up_s` (default
  30 min) of *unbroken* failure. One success resets the budget, so it covers a
  single bad patch, not the run. The *first* connect is not retried — if the
  board cannot be reached at all, failing immediately is clearer.
- **32-bit counter unwrap.** `dropped` and `skipped` are 32-bit registers; at a
  high skip rate the raw value wraps in under a day, so a weeks-long v1 run
  read them wrong. `log.totals` carries the extended values.
- **a duplicate guard.** A buffer is acked only after it is on disk, so a
  reconnect in that window makes the board hand the same buffer over again.
  v1 took duplicates over data loss — the right trade — but left them in the
  file. v2 drops the re-read prefix by timestamp (guarded against the 46-bit
  counter wrap, which also looks like a decrease) and counts it in
  `log.n_duplicates`.

## Recovering from an FPGA logic reset

The AXI register bank in `trig_logger_axi_wrap.v` has exactly one reset:

```verilog
if (!s_axi_aresetn) for (k=0;k<N_REGS;k=k+1) regs[k] <= 32'd0;
```

and the block design drives `s_axi_aresetn` from `rst_0/peripheral_aresetn`,
which `proc_sys_reset` asserts on either of two things: `dcm_locked` dropping
(i.e. `pll_0` losing lock on `adc_clk_p_i/n_i`), or `FCLK_RESET0_N` being
pulsed from the PS. Either one **zeroes every setting, clears `arm`, restarts
the timestamp at 0 and loses whatever was still in the BRAM buffers** — while
the bitstream stays loaded, Linux is untouched and ssh keeps working. There is
no error anywhere.

Note that the core's own reset is separate, `frst = ~s_axi_aresetn |
ctrl_reset`, so a stray write of the `reset` control bit **cannot** produce
this: it would leave `frame_len`, `n_delay`, the thresholds and `arm` intact,
because those live in the bank. If you see those at zero, it was
`s_axi_aresetn`.

Without a check for it the run looks perfectly healthy and silently writes
nothing until it ends. So `run()` reads the control word every
`health_period_s` (default 2 s) and, if `arm` has gone, writes every setting
again, re-arms, and records a note. `log.n_fpga_resets` counts them. This is
not treated as a link error, so it does not touch the retry budget.

**This changes how you analyse the run.** Each reset starts a new timestamp
origin at 0, so:

- `unwrap_ts()` across a reset silently produces nonsense. Split the record
  stream at the reset boundaries first.
- `fit_clock()` must be run **per interval between resets**, not over the whole
  stretch.
- Up to `2 * frame_len` records around each reset are gone, and there is no way
  to know how many — the note records the upper bound.

The notes carry the boundaries: `notes.csv` for `HourlyFiles`, or the
`notes` list in each subrun's `_info.json` (and the `on_event` callback) for
`SegmentedRun`. Each one gives the new `rearm_unix_ns`.

Recovery needs the settings, so `configure()` must have been called before
`run()`; otherwise `run()` refuses to start rather than discovering it is
helpless at 3 a.m. Pass `health_period_s=0` to opt out.

Worth saying plainly: this is a workaround, not a fix. A PL reset means the
clock or the PS did something it should not have, and the data around it is
suspect regardless. Use `n_fpga_resets` as a diagnostic — if it is not zero,
chase the cause.

## Usage

```python
from redpitaya_control import redpitaya_dev
from redpitaya_control.trig_logger_v2 import TrigLoggerV2
from redpitaya_control.run_files import SegmentedRun
import time

dev = redpitaya_dev("171.64.56.120", "config/trig_logger.json")
dev.base.load_bitfile()

log = TrigLoggerV2(dev)
log.configure(n_avg=256, n_delay=625, dir_thr=0.1, trig_sel=0, flush_ms=100)
print(log.status())     # trig_level / avg_ready before arming
print(log.bench())      # measured round trip + both ceilings

sink = SegmentedRun("runs/week1", "fe57", time.time(),
                    segment_s=600, subrun_s=3600, clk_hz=log.clk_hz)
log.run(duration=None, sink=sink, progress_period_s=60)
```

Analysis is unchanged — `unpack`, `unwrap_ts`, `unwrap_near`, `fit_clock`,
`counter_to_unix`, `load_run` all still come from `trig_logger`.

## Clock calibration from the reference square wave

Set `mark_en=True` in `configure()` and the FPGA writes a marker record on
every direction change, carrying direction code 2 and the flip index in place
of the energy. With a rubidium- or GPS-derived square wave on IN2 each edge is
an instant of known absolute time, so the cycles between markers measure what
the FPGA clock actually ran at — a reciprocal frequency counter gated by the
reference. See `redpitaya_fpga/docs/trig_logger.md` for the RTL side.

This is the reason not to feed the standard into the ADC clock: `pll_0` losing
lock pulses `s_axi_aresetn` and wipes the register bank (the failure the
previous section is about). Markers recover the accuracy in analysis instead.

```python
log.configure(n_avg=256, n_delay=625, dir_thr=0.0,   # 0 -> one crossing/edge
              trig_sel=0, flush_ms=100, mark_en=True)
...
from redpitaya_control.trig_logger import (split_markers, unpack,
                                           unpack_markers, unwrap_ts,
                                           clock_from_markers, counter_to_ref)

raw     = load_run("runs/week1/sub_000/*.bin")
ev, mk  = split_markers(raw)            # ALWAYS first
ts, energy, direction = unpack(ev)
mts, midx = unpack_markers(mk)

c = clock_from_markers(mts, midx, flip_period_s=0.5)   # 1 Hz square -> 2 edges/s
print(f"{c['ppm_fit']:+.4f} ppm +- {c['sigma_fit']:.1e}, {c['n_lost']} lost")

t = counter_to_ref(unwrap_ts(ts), mts, midx, flip_period_s=0.5)  # seconds
```

`flip_period_s` is the time between consecutive **edges**, so a 1 Hz square
wave gives 0.5, not 1.0.

Three things to know:

- **`dir_thr=0`.** With a dead zone one physical transition crosses two
  thresholds and gives two markers. Zero is the register default and gives
  exactly one crossing per edge.
- **The per-interval numbers are mostly counting noise.** A single 0.5 s gate
  is quantisation-limited to ~6.6×10⁻⁹, far above the oscillator's own 1 s
  instability. `sigma_inst` tells you where that floor is; smooth before
  reading anything physical into `f_inst`. The fit (`sigma_fit`) is what gets
  you to the 10⁻¹³ range — an hour of 2 Hz markers measured 2×10⁻¹⁴ in the
  tests.
- **`split_markers()` always comes first.** The mixed stream is not monotonic
  (an event is stored `n_delay` cycles after the instant it carries, so a
  marker can precede an event with an earlier timestamp — the RTL testbench
  shows an 11-cycle backwards step). `unpack()` refuses a stream that still
  has markers in it, since one decoded as an event is a direction-0 record
  with a nonsense energy.

For scale: on a simulated oscillator 17 ppm fast and drifting 0.05 ppm/s,
`counter_to_ref` put independent events within 13.8 ns of their true
reference time, against 19 ms for the nominal 8 ns/cycle conversion.

## Requirements and limits

- **`python3` must exist on the board.** Red Pitaya images ship it. If it is
  missing, `run()` fails at the first connect with the interpreter's own error
  on stderr, not mid-run.
- **Disk.** 8 bytes per record: 50 ke/s is 0.4 MB/s, 35 GB/day, ~240 GB/week.
  Size the drive before starting a three-week run.
- **The 46-bit timestamp wraps every 6.5 days.** Use `unwrap_ts()` on one
  continuous file stream, or `unwrap_near()` on a single segment placed by its
  own tie-points. Do not assert `clear_ts` mid-run.
- `skipped` is a **rate** problem (triggers inside `n_delay + trig_dead`),
  `dropped` is a **host** problem (both BRAM buffers full). They are still two
  counters for two different failures; check them separately.

## Tests

No board needed. The real `rp_trig_drain.py` protocol loop runs as a subprocess
against a simulated ping-pong buffer, and the real `FastLink` drives it over a
pipe that stands in for the ssh channel — so the framing, the command dispatch,
the ack bookkeeping, the reconnect path, the duplicate guard, the counter
unwrap and the fsync throttle are all exercised as shipped. Only the ssh
transport and `/dev/mem` are stubbed.

```bash
python3 tests/test_trig_logger_v2.py     # driver: link, reconnect, reset recovery
python3 tests/test_markers.py            # markers: layout + the measurement
```

`test_markers.py` checks the measurement against a simulated oscillator with a
known offset and drift, so a wrong recovered rate fails rather than merely
being self-consistent.
