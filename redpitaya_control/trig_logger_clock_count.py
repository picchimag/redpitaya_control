"""Host-side driver for the FPGA trig_logger_clock_count core.

The clock-counting sibling of trig_logger.py: same records, same drain loop,
plus the direction-change markers that measure the board's clock against a
reference square wave on IN2 (split_markers, unpack_markers,
clock_from_markers, counter_to_ref). trig_logger.py is deliberately left
alone -- a marker decoded as an event is a silent pollution of the energy
spectrum -- so this is a separate module with its own config
(config/trig_logger_clock_count.json) and bitfile. The two are expected to
diverge; port fixes across on purpose.

Three inputs, one record per digital trigger:

    IN1 (fast ADC ch A)  energy, boxcar-averaged over n_avg samples
    IN2 (fast ADC ch B)  piezo direction, thresholded to -1 / 0 / +1
    DIO pin              pulse trigger (rising edge by default)

Usage:
    dev = redpitaya_dev("171.64.56.120", "config/trig_logger_clock_count.json")
    dev.base.load_bitfile()

    log = TrigLoggerClockCount(dev)
    log.configure(n_avg=4, n_delay=16, dir_thr=0.1,
                  trig_sel=0, flush_ms=100)   # n_delay is CYCLES: 16 = 128 ns
    log.run(duration=60, output_dir="run1",   # None = run until Ctrl+C
            clock_cal=dict(flip_period_s=0.5))    # -> run1/clock_cal.json

A run writes two clock files, and they measure different things:
tiepoints.csv ties the counter to the HOST clock (milliseconds, limited by the
SSH round trip) and places the run on the UNIX axis; clock_cal.json is the
rate measured against the reference on IN2 (parts in 1e13 over an hour) and is
what makes the spacing between events accurate. The markers it is derived from
stay in events_*.bin, so write_clock_cal() can rebuild or redo it.

For long runs pass a run_files.SegmentedRun as `sink` instead of output_dir:
subruns and segments, each segment renamed from .bin.part to .bin once it is
closed (see run_files.py).

Record layout (64-bit little-endian):
    bits [45:0]   timestamp   clock cycles since clear_ts (8 ns at 125 MHz)
    bits [47:46]  direction   signed 2-bit: 00 = 0, 01 = +1, 11 = -1
    bits [63:48]  energy      signed 16-bit boxcar average

Unlike event_logger's records the energy here is a plain signed int16 -- the
full averaged value, not the low bits of a positive peak height -- so there is
no 15-vs-16-bit ambiguity to get wrong.

The timestamp is clock cycles, not microseconds: 2^46 cycles is 6.5 days at
125 MHz. For a longer run, pass the records through unwrap_ts() (one
continuous file stream) or unwrap_near() (one piece of a run, placed by its
tie-points) before converting to seconds.

Time: the FPGA counter sets every time difference; the host clock only places
the run on the UNIX axis (clock_model). Keep times as seconds since the run
start (counter * tick) -- a float64 UNIX time only resolves ~240 ns.

    ts, energy, direction = unpack(load_run("run1/events_*.bin"))
    a, b, ppm = fit_clock("run1/tiepoints.csv")
    t_abs = counter_to_unix(unwrap_ts(ts), a, b)
"""

import os, time, signal, base64
import numpy as np

TS_BITS  = 46
E_BITS   = 16
DIR_LSB  = 46
TS_MASK  = (1 << TS_BITS) - 1
TS_SPAN  = 1 << TS_BITS          # counter wrap period, in cycles

MARK_CODE = 2                    # direction code 2'b10: a marker, not an event
CLK_HZ   = 125_000_000           # default; overridden from the config
TICK_NS  = 1e9 / CLK_HZ          # nominal ns per count (8.0 at 125 MHz)


def dir_code(u64):
    """The raw 2-bit direction field of each record."""
    return ((np.asarray(u64, dtype='<u8') >> DIR_LSB) & 0x3).astype(np.uint8)


def split_markers(u64):
    """Split a raw record stream into (events, markers).

    With mark_en set, the FPGA writes a marker record on every direction
    change, carrying code 2'b10 -- which the direction encoder never produces
    -- and the flip index in place of the energy. Call this before anything
    else: a marker decoded as an event would look like a direction-0 record
    with a nonsense energy.

    Each returned stream is in counter order on its own. The mixed stream is
    not: an event record is written n_delay cycles after the instant it
    carries, so a marker can be stored before an event with an earlier
    timestamp. Splitting first is what makes unwrap_ts() valid.
    """
    u64 = np.asarray(u64, dtype='<u8')
    is_mark = dir_code(u64) == MARK_CODE
    return u64[~is_mark], u64[is_mark]


def unpack_markers(u64):
    """Decode marker records -> (timestamp_cycles, flip_index).

    flip_index is the FPGA's 16-bit count of direction changes, so a gap in it
    is a marker that was lost (both BRAM buffers full). Pass it through
    unwrap_idx() before using it to count reference periods.
    """
    u64 = np.asarray(u64, dtype='<u8')
    ts = (u64 & TS_MASK).astype('u8')
    idx = ((u64 >> (TS_BITS + 2)) & 0xFFFF).astype(np.uint16)
    return ts, idx


def unwrap_idx(idx):
    """Undo the 16-bit flip-index roll (every 65536 changes)."""
    idx = np.asarray(idx, dtype=np.int64)
    if idx.size == 0:
        return idx
    return idx[0] + np.concatenate(([0], np.cumsum(np.diff(idx) % 65536)))


def unpack(u64, strict=True):
    """Decode a raw uint64 array -> (timestamp_cycles, energy, direction).

    energy    : int16, the boxcar average as the FPGA computed it
    direction : int8 in {-1, 0, +1}

    With strict (the default), refuses a stream that still contains marker
    records, because they would decode as direction-0 events with a nonsense
    energy -- silently polluting the energy spectrum. Call split_markers()
    first. Pass strict=False only to look at a raw stream deliberately.
    """
    u64 = np.asarray(u64, dtype='<u8')
    if strict:
        n_mark = int(np.count_nonzero(dir_code(u64) == MARK_CODE))
        if n_mark:
            raise ValueError(
                f"{n_mark} of {u64.size} records are direction-change markers "
                f"(code 2); call split_markers() first, or unpack(..., "
                f"strict=False) to decode them as events anyway")
    ts     = (u64 & TS_MASK).astype('u8')
    energy = ((u64 >> (TS_BITS + 2)) & 0xFFFF).astype(np.uint16).view(np.int16)

    code = ((u64 >> DIR_LSB) & 0x3).astype(np.uint8)
    direction = np.zeros(code.shape, dtype=np.int8)
    direction[code == 1] =  1
    direction[code == 3] = -1
    return ts, energy, direction


def unwrap_ts(ts):
    """Undo the 46-bit counter rollover in a time-ordered record stream.

    Records are written in counter order, so a decrease means the counter
    wrapped. Returns an int64 array of monotonically increasing cycle counts.
    Only meaningful for one continuous run (one clear_ts).
    """
    ts = np.asarray(ts, dtype=np.int64)
    if ts.size == 0:
        return ts
    wraps = np.zeros(ts.size, dtype=np.int64)
    # A real wrap is a drop of nearly the whole span. A small decrease is the
    # event/marker interleaving instead -- an event is stored n_delay cycles
    # after the instant it carries -- and must NOT be counted as a wrap, which
    # would add 2**46 cycles and ruin everything after it. Split the streams
    # with split_markers() first and each is monotonic anyway; this threshold
    # is what makes the function safe if you forget.
    wraps[1:] = np.cumsum(np.diff(ts) < -(TS_SPAN // 2))
    return ts + wraps * TS_SPAN


def unwrap_near(ts, ref_counter):
    """Full cycle count for each raw 46-bit timestamp: the value congruent to
    it modulo 2**46 that lies nearest ref_counter.

    Unlike unwrap_ts() this needs no earlier data, so one piece of a long run
    can be decoded on its own: take ref_counter from that piece's tie-points
    (tiepoint_counter). Valid for records within +-3.25 days of the reference.
    """
    ts = np.asarray(ts, dtype=np.int64)
    ref = int(ref_counter)
    half = TS_SPAN // 2
    return ref + (ts - ref + half) % TS_SPAN - half


def limits_from_config(config):
    """What configure()/check_settings() need from an FPGA config dict."""
    acq = config.get('acquisition', {})
    st = config['modules']['trig_logger_clock_count'].get('settings', {})
    return {
        'clk_hz':        acq.get('clk_hz', CLK_HZ),
        'frame_len':     acq.get('frame_len', 4096),
        'max_log_avg':   st.get('MAX_LOG_AVG', 11),
        # one BRAM, two buffers -> 2**(ADDR_BITS-1) records each
        'max_frame_len': 1 << (st.get('ADDR_BITS', 13) - 1),
    }


def check_settings(n_avg=256, n_delay=625, dir_thr=0.1, dir_thr_pos=None,
                   dir_thr_neg=None, trig_sel=0, trig_invert=0, trig_dead=0,
                   flush_ms=100, frame_len=4096, max_log_avg=11,
                   max_frame_len=4096, clk_hz=CLK_HZ):
    """Validate configure()'s arguments without touching the hardware.

    Returns the values configure() writes (log_n_avg instead of n_avg, both
    thresholds resolved). Raises ValueError on anything the FPGA would
    silently misread. See configure() for the meaning of each argument.
    """
    # frame_len-1 is truncated to ADDR_BITS-1 bits in the FPGA, so 0 would
    # silently mean a full buffer while the host drained nothing, and
    # anything above max_frame_len would overlap the two buffers.
    if not 1 <= int(frame_len) <= max_frame_len:
        raise ValueError(f"frame_len must be 1..{max_frame_len}, "
                         f"got {frame_len}")

    if n_avg < 1 or (n_avg & (n_avg - 1)) != 0:
        raise ValueError(f"n_avg must be a power of two, got {n_avg}")
    log_n_avg = int(n_avg).bit_length() - 1
    if log_n_avg > max_log_avg:
        raise ValueError(f"n_avg must be <= {1 << max_log_avg} "
                         f"(MAX_LOG_AVG={max_log_avg}), got {n_avg}")

    if not 0 <= int(trig_sel) <= 15:
        raise ValueError(f"trig_sel must be 0..15, got {trig_sel}")

    if dir_thr_pos is None:
        dir_thr_pos = abs(dir_thr)
    if dir_thr_neg is None:
        dir_thr_neg = -abs(dir_thr)
    # signed 16-bit registers scaled by 2**15: -1 .. 1-2**-15 of full scale
    for name, val in (("dir_thr_pos", dir_thr_pos), ("dir_thr_neg", dir_thr_neg)):
        if not -1.0 <= val <= 1.0 - 2**-15:
            raise ValueError(f"{name} must be within the ADC full scale "
                             f"(-1 .. +1), got {val}")
    if dir_thr_neg > dir_thr_pos:
        raise ValueError(f"dir_thr_neg ({dir_thr_neg}) is above dir_thr_pos "
                         f"({dir_thr_pos})")

    # Both are plain cycle counts in 32-bit registers. Check each one:
    # trig_dead was previously unchecked, and a value that wrapped would
    # have silently become a short holdoff rather than a long one.
    for name, val in (("n_delay", n_delay), ("trig_dead", trig_dead)):
        if int(val) != val or not 0 <= int(val) < (1 << 32):
            raise ValueError(f"{name} must be a whole number of clock "
                             f"cycles in 0..2**32-1, got {val!r}")

    if not 0 <= flush_ms * 1e-3 * clk_hz < (1 << 32):
        raise ValueError(f"flush_ms must be 0..{(1 << 32) / clk_hz * 1e3:.0f}, "
                         f"got {flush_ms}")

    return {
        'frame_len':   int(frame_len),
        'log_n_avg':   log_n_avg,
        'n_delay':     int(n_delay),
        'trig_dead':   int(trig_dead),
        'dir_thr_pos': float(dir_thr_pos),
        'dir_thr_neg': float(dir_thr_neg),
        'trig_sel':    int(trig_sel),
        'trig_invert': int(bool(trig_invert)),
        'flush_ms':    flush_ms,
    }


class TrigLoggerClockCount:
    def __init__(self, dev):
        """
        dev: a connected redpitaya_dev instance whose config has a
             'trig_logger_clock_count' module and an 'acquisition' section.
        """
        self.dev = dev
        self.rp  = dev.base

        acq = dev.config['acquisition']
        self.bram_addr = self.rp._to_int(acq['logger_bram'])
        self.cdma_addr = self.rp._to_int(acq['cdma_addr'])
        self.ddr_addr  = self.rp._to_int(acq['ddr_addr'])
        lim = limits_from_config(dev.config)
        self.frame_len     = lim['frame_len']
        self.clk_hz        = lim['clk_hz']
        self.max_log_avg   = lim['max_log_avg']
        self.max_frame_len = lim['max_frame_len']
        self.mon       = '/opt/redpitaya/bin/monitor'
        self._armed    = False

    # ---------------------------------------------------------------- helpers
    def cycles(self, seconds):
        """Seconds -> clock cycles (the module's only time unit)."""
        return int(round(seconds * self.clk_hz))

    def seconds(self, cycles):
        """Clock cycles -> seconds."""
        return np.asarray(cycles, dtype=float) / self.clk_hz

    # ------------------------------------------------------------- configure
    def configure(self, n_avg=256, n_delay=625, dir_thr=0.1,
                  dir_thr_pos=None, dir_thr_neg=None, trig_sel=0,
                  trig_invert=0, trig_dead=0, flush_ms=100,
                  frame_len=None, mark_en=False):
        """Configure the logger. Uses dev.set_register for everything.

        n_avg        boxcar length in SAMPLES; must be a power of two, up to
                     2**MAX_LOG_AVG (2048 by default)
        n_delay      CLOCK CYCLES from the trigger edge to the energy latch,
                     8 ns each at 125 MHz. This is the register's own unit --
                     there is no prescaler anywhere in this module. Use
                     log.cycles(seconds) if you would rather think in time:
                     log.cycles(5e-6) == 625.
        trig_dead    CLOCK CYCLES of extra holdoff after each record, on top
                     of n_delay. Total dead time is n_delay + trig_dead.
        dir_thr      symmetric direction threshold in VOLTS: IN2 >= +dir_thr
                     is +1, <= -dir_thr is -1, in between is 0. Pass
                     dir_thr_pos / dir_thr_neg instead for an asymmetric pair.
                     (Volts on the LV jumper setting; the register is a
                     fraction of the ADC full scale.)
        trig_sel     which digital pin, 0-15 = exp_p[0..7] then exp_n[0..7]
        trig_invert  1 = trigger on the falling edge
        mark_en      1 = write a marker record on every direction change, for
                     clock calibration against a reference square wave on
                     IN2. Markers carry direction code 2 and the flip index
                     in place of the energy; split them out with
                     split_markers() before unpack(). Set dir_thr=0 so each
                     reference edge gives exactly one crossing. Default off,
                     because a marker decoded as an event is a silent
                     pollution of the energy spectrum.
        flush_ms     MILLISECONDS before a partially filled buffer is
                     published, so a low trigger rate still produces data
                     (0 = never). Host-latency housekeeping, not signal
                     timing, which is why this one stays in human units.
        """
        v = check_settings(n_avg, n_delay, dir_thr, dir_thr_pos, dir_thr_neg,
                           trig_sel, trig_invert, trig_dead, flush_ms,
                           self.frame_len if frame_len is None else frame_len,
                           self.max_log_avg, self.max_frame_len, self.clk_hz)
        self.frame_len = v['frame_len']

        s = self.dev.set_register
        s('trig_logger_clock_count', 'arm', 0, raw=True)
        s('trig_logger_clock_count', 'frame_len',   self.frame_len, raw=True)
        # flush_ticks counts clock cycles: the timestamp has no prescaler.
        s('trig_logger_clock_count', 'flush_ticks', self.cycles(flush_ms * 1e-3), raw=True)
        s('trig_logger_clock_count', 'log_n_avg',   v['log_n_avg'], raw=True)
        s('trig_logger_clock_count', 'n_delay',     v['n_delay'], raw=True)
        s('trig_logger_clock_count', 'trig_dead',   v['trig_dead'], raw=True)
        s('trig_logger_clock_count', 'dir_thr_pos', v['dir_thr_pos'])
        s('trig_logger_clock_count', 'dir_thr_neg', v['dir_thr_neg'])
        s('trig_logger_clock_count', 'trig_sel',    v['trig_sel'], raw=True)
        s('trig_logger_clock_count', 'trig_invert', v['trig_invert'], raw=True)
        s('trig_logger_clock_count', 'mark_en',     int(bool(mark_en)), raw=True)

        self.mark_en   = bool(mark_en)
        self.n_avg     = n_avg
        self.n_delay   = v['n_delay']
        self.trig_dead = v['trig_dead']

    # ------------------------------------------------------------ run control
    def arm(self, clear=True):
        self.dev.set_register('trig_logger_clock_count', 'reset', 1, raw=True)
        self.dev.set_register('trig_logger_clock_count', 'reset', 0, raw=True)
        if clear:
            self.dev.set_register('trig_logger_clock_count', 'clear_ts', 1, raw=True)
            self.dev.set_register('trig_logger_clock_count', 'arm', 1, raw=True)
            self.dev.set_register('trig_logger_clock_count', 'clear_ts', 0, raw=True)
        else:
            self.dev.set_register('trig_logger_clock_count', 'arm', 1, raw=True)
        self._armed = True

    def disarm(self):
        self.dev.set_register('trig_logger_clock_count', 'arm', 0, raw=True)
        self._armed = False

    def snap_counter(self):
        """Latch and read the 46-bit clock-cycle counter."""
        self.dev.set_register('trig_logger_clock_count', 'snap', 1, raw=True)
        self.dev.set_register('trig_logger_clock_count', 'snap', 0, raw=True)
        lo = self.dev.get_register('trig_logger_clock_count', 'ts_snap_lo', raw=True)
        hi = self.dev.get_register('trig_logger_clock_count', 'ts_snap_hi', raw=True)
        return (hi << 32) | lo

    def tie_point(self):
        """Return (host_unix_ns, fpga_counter_cycles).

        time_ns() (not clock_gettime_ns, which is Unix-only) so this runs on
        Windows too; both read the realtime clock in ns since the epoch. The
        host clock's own granularity is coarse on Windows -- ~15.6 ms before
        Python 3.13 -- but that is per-point jitter, not bias, and fit_clock()
        averages it out over a run.
        """
        host_ns, ctr, _ = self.tie_point_rtt()
        return host_ns, ctr

    def tie_point_rtt(self):
        """Return (host_unix_ns, fpga_counter_cycles, round_trip_ns).

        Snap and both reads go out as ONE remote shell command, so the window
        the counter was latched in is one SSH round trip (snap_counter() is
        six). host_unix_ns is the middle of that window; round_trip_ns is its
        width, the tie-point's uncertainty.
        """
        r = self.dev.modules['trig_logger_clock_count']['registers']
        addr = lambda n: self.rp._to_int(r[n]['base']) + self.rp._to_int(r[n]['offset'])
        ctrl, bit = addr('snap'), 1 << r['snap']['lsb']
        hi_mask = (1 << (r['ts_snap_hi']['msb'] + 1)) - 1
        m = self.mon
        script = (f"sh -lc 'W=$({m} {ctrl}); {m} {ctrl} $(( W | {bit} )) >/dev/null; "
                  f"{m} {ctrl} $(( W & ~{bit} )) >/dev/null; "
                  f"{m} {addr('ts_snap_lo')}; {m} {addr('ts_snap_hi')}'")
        t0 = time.time_ns()
        out = self.rp._sh(script)
        t1 = time.time_ns()
        try:
            lo, hi = (int(x.strip(), 16) for x in out.split())
        except ValueError:
            raise RuntimeError(f"tie point: unexpected monitor output {out!r}")
        ctr = ((hi & hi_mask) << 32) | (lo & 0xFFFFFFFF)
        return (t0 + t1) // 2, ctr, t1 - t0

    def status(self):
        """Read the status bits as a dict (handy during bring-up)."""
        g = self.dev.get_register
        return {
            'ready':      g('trig_logger_clock_count', 'ready',      raw=True),
            'ready_buf':  g('trig_logger_clock_count', 'ready_buf',  raw=True),
            'busy':       g('trig_logger_clock_count', 'busy',       raw=True),
            'avg_ready':  g('trig_logger_clock_count', 'avg_ready',  raw=True),
            'trig_level': g('trig_logger_clock_count', 'trig_level', raw=True),
            'marks':      g('trig_logger_clock_count', 'marks',      raw=True),
            'mark_lost':  g('trig_logger_clock_count', 'mark_lost',  raw=True),
            'events':     self.total_events(),
            'dropped':    self.dropped(),
            'skipped':    self.skipped(),
            'energy_now': g('trig_logger_clock_count', 'energy_now'),
            'dir_now':    self.dir_now(),
        }

    def counters(self):
        """events / dropped / skipped since arming, with the host time read."""
        return {'unix_ns': time.time_ns(), 'events': self.total_events(),
                'dropped': self.dropped(), 'skipped': self.skipped()}

    def dropped(self):
        """Records lost because both BRAM buffers were full (host too slow)."""
        return self.dev.get_register('trig_logger_clock_count', 'dropped', raw=True)

    def skipped(self):
        """Triggers ignored: arrived during n_delay / trig_dead, or before the
        boxcar window was primed. Not a host problem -- a rate problem."""
        return self.dev.get_register('trig_logger_clock_count', 'skipped', raw=True)

    def total_events(self):
        lo = self.dev.get_register('trig_logger_clock_count', 'events_lo', raw=True)
        hi = self.dev.get_register('trig_logger_clock_count', 'events_hi', raw=True)
        return (hi << 32) | lo

    def dir_now(self):
        """Live direction code decoded to -1 / 0 / +1."""
        code = self.dev.get_register('trig_logger_clock_count', 'dir_now', raw=True)
        return {0: 0, 1: 1, 3: -1}.get(code, 0)

    # ----------------------------------------------------------------- drain
    def _drain_once(self):
        """CDMA one ready buffer to host. Returns raw bytes or None.
        Does NOT ack -- caller must ack after a durable write."""
        base = self.rp._to_int(
            self.dev.modules['trig_logger_clock_count']['registers']['status']['base'])
        b = base
        c, d = self.cdma_addr, self.ddr_addr
        R_STATUS = 0x30
        R_COUNT  = 0x34
        script = f"""sh -lc '
ST=$({self.mon} $(({b}+{R_STATUS})))
if [ $((ST & 0x1)) -eq 0 ]; then echo NOTREADY; exit 0; fi
BUF=$(( (ST>>1) & 1 ))
CNT=$({self.mon} $(({b}+{R_COUNT})))
N=$((CNT * 8))
SA=$(( {self.bram_addr} + BUF * {self.frame_len} * 8 ))
{self.mon} $(({c}+0x00)) 4 >/dev/null
{self.mon} $(({c}+0x00)) 0 >/dev/null
{self.mon} $(({c}+0x18)) $SA >/dev/null
{self.mon} $(({c}+0x20)) {d} >/dev/null
{self.mon} $(({c}+0x28)) $N >/dev/null
for i in $(seq 1 100000); do
    CST=$({self.mon} $(({c}+0x04)))
    [ $((CST & 0x2)) -ne 0 ] && break
    [ $((CST & 0x10)) -ne 0 ] && echo "ERROR: CDMA error $CST" >&2 && exit 1
done
dd if=/dev/mem bs=$N count=1 iflag=skip_bytes skip={d} 2>/dev/null | base64
'"""
        out = self.rp._sh(script).strip()
        if out == "" or out.startswith("NOTREADY"):
            return None
        return base64.b64decode(out)

    def _ack(self):
        self.dev.set_register('trig_logger_clock_count', 'ack', 1, raw=True)
        self.dev.set_register('trig_logger_clock_count', 'ack', 0, raw=True)

    def _reconnect(self, wait_s, stop):
        t_end = time.time() + wait_s
        while time.time() < t_end and not stop[0]:
            time.sleep(0.1)
        try:
            self.rp.disconnect()
        except Exception:
            pass
        self.rp.connect()

    def run(self, duration=None, output_dir="events", tie_period_s=1.0,
            idle_sleep_s=0.001, verbose=True, sink=None, clock_cal=None,
            counters_period_s=60.0, max_retries=20, retry_wait_s=5.0):
        """Continuous acquisition. Ctrl+C stops gracefully.

        duration: seconds, or None for infinite.
        sink: where records and tie-points go. None = the original layout,
              output_dir/events_YYYYMMDD_HH.bin + tiepoints.csv
              (run_files.HourlyFiles). Pass a run_files.SegmentedRun for
              subruns and segments; output_dir is then ignored.
        clock_cal: also write the measured clock calibration to
              clock_cal.json beside the records. True for MarkerCal's
              defaults, or a dict of its keyword arguments --
              dict(flip_period_s=0.5, parity=None). Off by default on
              purpose: flip_period_s is the period of YOUR reference, and a
              guessed one would put a confidently wrong ppm in a file. The
              markers stay in the records either way, so write_clock_cal()
              can produce or redo this at any time. With your own sink, pass
              cal=lambda: MarkerCal(...) to its constructor instead.
        counters_period_s: how often events/dropped/skipped are read and
              handed to the sink, so a long run shows WHEN records were lost.
        max_retries: consecutive device errors (SSH drop, CDMA error) that
              are survived by reconnecting, retry_wait_s apart. The logger
              stays armed in the FPGA meanwhile; a buffer is acked only after
              it is on disk, so a retry re-reads it rather than losing it.

        Sets self.arm_unix_ns (host time just after the counter was cleared),
        self.stop_reason ("duration" or "interrupted") and self.n_retries.
        """
        import paramiko
        from .run_files import HourlyFiles
        if sink is None:
            cal = None
            if clock_cal is not None and clock_cal is not False:
                kw = {} if clock_cal is True else dict(clock_cal)
                cal = lambda: MarkerCal(**kw)
            sink = HourlyFiles(output_dir, cal=cal)
        elif clock_cal is not None:
            raise ValueError(
                "clock_cal applies to the default sink only; pass "
                "cal=lambda: MarkerCal(...) to your own sink's constructor")
        retriable = (OSError, EOFError, RuntimeError, paramiko.SSHException)

        self.arm(clear=True)
        self.arm_unix_ns = time.time_ns()
        self.stop_reason = None
        self.n_retries   = 0

        stop = [False]
        prev_handler = signal.getsignal(signal.SIGINT)
        def _handler(sig, frame):
            stop[0] = True
        signal.signal(signal.SIGINT, _handler)

        t_end    = (time.time() + duration) if duration else float('inf')
        next_tie = time.time()
        next_ctr = time.time()
        n_rec    = 0
        failures = 0
        need_reconnect = False

        try:
            sink.start(self.arm_unix_ns)
            while time.time() < t_end and not stop[0]:
                sink.poll()
                try:
                    if need_reconnect:
                        self._reconnect(retry_wait_s, stop)
                        need_reconnect = False
                        print("  reconnected")
                    now = time.time()
                    if now >= next_tie:
                        sink.tie(*self.tie_point_rtt())
                        # after a stall, resume the cadence instead of
                        # firing a burst of catch-up tie-points
                        next_tie = max(next_tie + tie_period_s, now)
                    if counters_period_s and now >= next_ctr:
                        sink.counters(self.counters())
                        next_ctr = max(next_ctr + counters_period_s, now)

                    data = self._drain_once()
                    if data:
                        sink.write(data)
                        self._ack()
                        n_rec += len(data) // 8
                    else:
                        time.sleep(idle_sleep_s)
                    failures = 0
                except retriable as exc:
                    failures += 1
                    self.n_retries += 1
                    if failures > max_retries:
                        raise
                    print(f"  ! device error ({failures}/{max_retries}): {exc!r}"
                          f" -- reconnecting in {retry_wait_s:g} s")
                    need_reconnect = True
            self.stop_reason = "interrupted" if stop[0] else "duration"
        finally:
            try:
                sink.close()
            finally:
                try:
                    self.disarm()
                except Exception as exc:
                    print(f"  ! could not disarm: {exc!r}")
                signal.signal(signal.SIGINT, prev_handler)

        if verbose:
            print(f"Logged {n_rec} records, "
                  f"dropped={self.dropped()}, skipped={self.skipped()}")
        return n_rec


# ---------------------------------------------------------------- offline tools
def fit_clock(tiepoint_path, tick_ns=TICK_NS):
    """Fit host_unix_ns = a + b*counter. Returns (a, b, ppm).

    b is ns per counter tick; nominally tick_ns (8.0 at 125 MHz), so ppm is the
    crystal's fractional error against the host's NTP-disciplined clock.
    Over a short run the host's jitter dominates b; clock_model() is the
    better tool (counter rate by default, robust offset).
    """
    data = np.loadtxt(tiepoint_path, delimiter=',', comments='#')
    ctr, host_ns = data[:, 1], data[:, 0]
    b, a = np.polyfit(ctr, host_ns, 1)
    ppm = (b / tick_ns - 1.0) * 1e6
    return a, b, ppm


def _select_parity(ts, k, parity):
    """Keep only flips whose index has the given parity (0, 1 or None=all).

    The flip index is absolute and 65536 is even, so parity survives the
    16-bit roll and survives a lost marker -- it is not a running count that
    can slip.
    """
    if parity is None:
        return ts, k
    if parity not in (0, 1):
        raise ValueError(f"parity must be 0, 1 or None, got {parity!r}")
    sel = (k % 2) == parity
    if sel.sum() < 2:
        raise ValueError(f"only {int(sel.sum())} markers have index parity "
                         f"{parity}; try the other one")
    return ts[sel], k[sel]


def duty_from_markers(ts, idx):
    """Measure the IN2 waveform's duty cycle from the markers themselves.

    Returns (duty, n_even, n_odd): duty is the fraction of the period spent in
    the state that follows an even-index flip, measured in FPGA cycles, so it
    needs no reference and no clock accuracy. ~0.5 means a symmetric square
    wave and every edge is usable; anything else (a 1 PPS pulse, say) means
    the edges are NOT uniformly spaced and only one parity may be used.

    Uses only adjacent pairs (index gap 1), so lost markers are skipped
    rather than averaged in.
    """
    ts = unwrap_ts(np.asarray(ts, dtype=np.int64))
    k = unwrap_idx(idx)
    dk, dts = np.diff(k), np.diff(ts).astype(float)
    adj = dk == 1
    if not adj.any():
        return float('nan'), 0, 0
    even = adj & ((k[:-1] % 2) == 0)
    odd = adj & ((k[:-1] % 2) == 1)
    if not even.any() or not odd.any():
        return float('nan'), int(even.sum()), int(odd.sum())
    m_even, m_odd = np.median(dts[even]), np.median(dts[odd])
    return float(m_even / (m_even + m_odd)), int(even.sum()), int(odd.sum())


def check_ref_rate(ts, idx, tol=1e-3):
    """Is the reference on IN2 running at ONE rate for this whole stretch?

    flip_period_s is a single number for the whole fit, so a reference whose
    rate changes part way through breaks the identity between flip index and
    reference time: the index keeps counting, but each step is a different
    amount of time after the change. Nothing else here notices -- the duty
    cycle stays ~0.5 across a rate change, and a lost marker looks the same
    either way -- so check it against the data.

    Works on cycles per index step, dts/dk, so a lost marker divides out. That
    quantity is flat to ~1e-8 under the +-1-count noise, which puts tol=1e-3
    far below any real rate change (usually a factor of two) and far above
    anything the oscillator itself can do.

    Returns a dict:
        cycles_per_flip  median cycles per index step
        spread           (p99 - p1) / median, fractional
        n_outliers       intervals off the median by more than tol
        changes          flip indices where a SUSTAINED different rate starts
                         (>= 3 outlying intervals in a row, so an isolated
                         glitch is counted but not reported as a change)
        ok               no sustained change found
    """
    ts = unwrap_ts(np.asarray(ts, dtype=np.int64))
    k = unwrap_idx(idx)
    nan = float('nan')
    if ts.size < 3:
        return {'cycles_per_flip': nan, 'spread': nan, 'n_outliers': 0,
                'changes': [], 'ok': True}
    dk, dts = np.diff(k), np.diff(ts).astype(float)
    good = dk > 0
    if not good.any():
        return {'cycles_per_flip': nan, 'spread': nan, 'n_outliers': 0,
                'changes': [], 'ok': True}
    r = dts[good] / dk[good]
    k_at = k[:-1][good]
    med = float(np.median(r))
    if not med > 0:
        return {'cycles_per_flip': med, 'spread': nan, 'n_outliers': 0,
                'changes': [], 'ok': True}
    bad = np.abs(r / med - 1.0) > tol
    changes = []
    if bad.size >= 3:
        run3 = np.convolve(bad.astype(np.int8), np.ones(3, np.int8), 'valid')
        hit = np.flatnonzero(run3 == 3)
        if hit.size:
            first = np.concatenate(([True], np.diff(hit) > 1))
            changes = [int(k_at[i]) for i in hit[first]]
    p1, p99 = np.percentile(r, [1, 99])
    return {'cycles_per_flip': med, 'spread': float((p99 - p1) / med),
            'n_outliers': int(bad.sum()), 'changes': changes,
            'ok': not changes}


def clock_from_markers(ts, idx, flip_period_s=0.5, parity=None,
                       check_uniform=True, tick_ns=TICK_NS):
    """Measure this clock against the reference square wave on IN2.

    The FPGA timestamps every direction change, and the reference's edges are
    at known absolute times, so the cycles between consecutive markers are a
    reciprocal frequency measurement of the FPGA clock gated by the reference.
    That is the whole point of feeding the standard in as a 1 Hz signal rather
    than as the ADC clock: no MMCM to lose lock, and the accuracy is recovered
    here instead.

    ts, idx         from unpack_markers() on the marker stream
    flip_period_s   seconds per flip-index step: half the period of the wave
                    on IN2, since each period has a rising AND a falling edge.
                    For a 1 s period that is 0.5, not 1.0.
    parity          None = use every edge, which is only valid if IN2 is a
                    SYMMETRIC square wave (checked, see check_uniform).
                    0 or 1 = use only flips whose index has that parity, i.e.
                    only one polarity of edge. Those are exactly one full
                    period apart whatever the duty cycle, so a 1 PPS pulse
                    train works with no change to flip_period_s. Costs half
                    the markers, so sigma_fit is ~sqrt(2) worse; for a PPS
                    prefer the parity that lands on the rising edge, which is
                    the instant the standard actually specifies (the falling
                    edge is only as stable as the pulse width).
    check_uniform   with parity None, measure the duty cycle from the markers
                    and refuse to fit if it is not ~0.5. Set False to fit
                    anyway.

    Returns a dict:
        t_ref       reference time of each marker (s), from the flip index
        f_inst      clock frequency over each interval (Hz)
        ppm_inst    the same as a fractional error against 1/tick_ns
        sigma_inst  the +-1-count precision of ONE interval, fractional.
                    f_inst scatter at or near this is quantisation noise, not
                    the clock moving -- see below. It is an estimate: it
                    assumes the two edge errors are independent, whereas a
                    clock sitting at a fixed beat against the reference gives
                    a deterministic sawtooth instead, up to ~1.2x worse.
        f_fit       least-squares frequency over the whole span (Hz)
        ppm_fit     the same as a fractional error, in ppm
        sigma_fit   fractional precision of f_fit
        n_lost      markers missing from the index (buffers were full)

    Precision. One edge is localised to +-1 cycle, sigma = tick/sqrt(12) =
    2.3 ns at 125 MHz, and an interval has two of them, so a single interval
    of length T has fractional precision 3.3e-9 / T. Over one 0.5 s gate that
    is 6.6e-9 -- far above the oscillator's own short-term instability, so
    the per-interval numbers are mostly counting noise and should be smoothed
    before being read as anything physical. The least-squares fit over N
    markers spanning T does much better, sigma ~ 2.3e-9*sqrt(12/N)/T, which
    for an hour of 2 Hz markers is around 1e-13.

    Use counter_to_ref() to actually put the event timestamps on the
    reference timebase; this function is for seeing what the clock is doing.
    """
    ts = unwrap_ts(np.asarray(ts, dtype=np.int64))
    k = unwrap_idx(idx)
    if ts.size < 2:
        raise ValueError(f"need at least 2 markers, got {ts.size}")

    # The ONE place the waveform's shape enters: t_ref below assumes every
    # index step is the same amount of reference time. True for a symmetric
    # square wave, false for anything else, so check it against the data
    # rather than trust it -- a silently wrong rate is the worst outcome here.
    if parity is None and check_uniform and ts.size >= 4:
        duty, n_even, n_odd = duty_from_markers(ts, k)
        if np.isfinite(duty) and abs(duty - 0.5) > 0.02:
            raise ValueError(
                f"IN2 is not a symmetric square wave: duty cycle measured "
                f"from the markers is {duty:.4f}, so consecutive edges are "
                f"{duty / 0.5:.3f} and {(1 - duty) / 0.5:.3f} times "
                f"flip_period_s apart, not 1.0. Pass parity=0 or parity=1 to "
                f"use only same-polarity edges, which are one full period "
                f"apart whatever the duty cycle (keep flip_period_s at half "
                f"the period). Or check_uniform=False to fit anyway.")

    # The other way t_ref can be wrong: the reference itself changed rate part
    # way through. Same consequence, and invisible to the duty check above.
    if check_uniform:
        rate = check_ref_rate(ts, k)
        if rate['changes']:
            raise ValueError(
                f"the reference on IN2 changed rate during this stretch: "
                f"{rate['cycles_per_flip']:.0f} cycles per flip for most of "
                f"it, with a sustained different rate starting at flip index "
                f"{rate['changes'][0]} ({len(rate['changes'])} change(s) "
                f"found). flip_period_s is one number for the whole fit, so "
                f"split the markers at the change(s) on the flip index and "
                f"fit each stretch with its own flip_period_s. "
                f"check_uniform=False fits anyway.")

    ts, k = _select_parity(ts, k, parity)
    t_ref = (k - k[0]) * float(flip_period_s)
    dk, dts = np.diff(k), np.diff(ts).astype(float)
    dt_ref = dk * float(flip_period_s)

    f_nom = 1e9 / tick_ns
    f_inst = dts / dt_ref
    sigma_t = tick_ns * 1e-9 / np.sqrt(12.0)      # one edge, seconds
    sigma_inst = np.sqrt(2.0) * sigma_t / dt_ref

    # ts = f * t_ref + const
    f_fit, _ = np.polyfit(t_ref, ts.astype(float), 1)
    resid = ts.astype(float) - np.polyval([f_fit, _], t_ref)
    span = t_ref[-1] - t_ref[0]
    sigma_fit = (resid.std(ddof=2) / f_nom) * np.sqrt(12.0 / ts.size) / span \
        if span > 0 else np.nan

    return {'t_ref': t_ref, 'f_inst': f_inst, 'ppm_inst': (f_inst / f_nom - 1) * 1e6,
            'sigma_inst': sigma_inst, 'f_fit': f_fit,
            'ppm_fit': (f_fit / f_nom - 1) * 1e6, 'sigma_fit': sigma_fit,
            'n_lost': int(dk.sum() - dk.size)}


def counter_to_ref(counter_cycles, mark_ts, mark_idx, flip_period_s=0.5,
                   parity=None):
    """Put FPGA cycle counts on the reference timebase, in seconds.

    Piecewise-linear between markers, so every drift of the oscillator between
    one reference edge and the next is taken out -- which is the accuracy the
    rubidium was for. Returns seconds since the first marker.

    counter_cycles  event timestamps, through unwrap_ts() first
    mark_ts, mark_idx  from unpack_markers() on the marker stream

    Counts outside the marker span are extrapolated flat by np.interp, so trim
    to the covered interval if that matters. A gap in the index is harmless:
    the reference time comes from the index, not from counting markers.

    parity as in clock_from_markers(): leave it None only for a symmetric
    square wave, pass 0 or 1 for any other duty cycle. Unlike that function
    this one cannot check for you -- it interpolates whatever it is given, so
    a wrong parity setting here silently warps the timebase between edges.
    """
    mark_ts = unwrap_ts(np.asarray(mark_ts, dtype=np.int64))
    k = unwrap_idx(mark_idx)
    mark_ts, k = _select_parity(mark_ts, k, parity)
    t_ref = (k - k[0]) * float(flip_period_s)
    return np.interp(np.asarray(counter_cycles, dtype=float),
                     mark_ts.astype(float), t_ref)


def counter_to_unix(counter_cycles, a, b):
    """Map an FPGA cycle count -> absolute UNIX time (seconds).

    Pass counts through unwrap_ts() first for runs longer than 6.5 days.
    Resolution is ~250 ns (float64 at 1.8e18 ns); keep counter seconds for
    anything finer.
    """
    return (a + b * np.asarray(counter_cycles, dtype=float)) / 1e9


def tiepoint_counter(host_ns, raw_counter, arm_unix_ns, tick_ns=TICK_NS):
    """Full (unwrapped) counter of each tie-point, placed by the host clock.

    The host time since arming says roughly how many cycles have passed;
    that picks the wrap count unambiguously (a wrap is 6.5 days, the host is
    good to seconds). Lets any piece of a run be decoded on its own.
    """
    host_ns = np.asarray(host_ns, dtype=np.int64)
    raw = np.asarray(raw_counter, dtype=np.int64)
    expected = (host_ns - int(arm_unix_ns)) / tick_ns
    k = np.round((expected - raw) / TS_SPAN).astype(np.int64)
    return raw + k * TS_SPAN


def clock_model(host_ns, counter, tick_ns=TICK_NS, mode="nominal", clip=5.0):
    """Place counter time on the UNIX axis from tie-points.

        t      = counter * tick_ns * 1e-9          seconds since clear_ts
        t_unix = unix_ref + (t - t_ref) * scale

    The counter sets every time difference. The host clock only supplies the
    offset -- a robust median, so slow tie-points and NTP steps don't matter.

    mode "nominal": scale = 1, the counter runs at tick_ns exactly. Right when
                    the device clock is the better one (or locked to a
                    reference with tick_ns set to match).
    mode "fit":     scale from a line fit of host vs counter time, i.e. the
                    crystal is corrected to the host's rate. Used only if the
                    fitted rate is significant (> 3 sigma); otherwise falls
                    back to nominal and says so in 'note'.

    The fitted rate and residuals are reported in both modes as diagnostics.
    rate_ppm > 0 means the FPGA counter runs slow against the host clock.
    Outliers (> clip * robust sigma) are excluded from the fit and offset.
    """
    host_ns = np.asarray(host_ns, dtype=np.int64)
    counter = np.asarray(counter, dtype=np.int64)
    if host_ns.size == 0:
        raise ValueError("clock_model: no tie-points")
    if mode not in ("nominal", "fit"):
        raise ValueError(f"clock mode must be 'nominal' or 'fit', got {mode!r}")

    t = counter * (tick_ns * 1e-9)
    h0 = int(host_ns[0])
    off = (host_ns - h0) * 1e-9 - t          # host minus counter, seconds
    t_ref = float(np.median(t))
    x = t - t_ref

    keep = np.ones(t.size, dtype=bool)
    c1, c0 = 0.0, float(np.median(off))
    for _ in range(10):
        if keep.sum() >= 3 and np.ptp(x[keep]) > 0:
            c1, c0 = np.polyfit(x[keep], off[keep], 1)
        r = off - (c0 + c1 * x)
        mad = 1.4826 * np.median(np.abs(r[keep] - np.median(r[keep])))
        new = np.abs(r) <= max(clip * mad, 1e-4)   # never clip inside 0.1 ms
        if (new == keep).all():
            break
        keep = new

    rk, xk = r[keep], x[keep]
    if keep.sum() >= 3 and np.ptp(xk) > 0:
        c1_err = rk.std(ddof=2) / np.sqrt(np.sum((xk - xk.mean()) ** 2))
    else:
        c1_err = float('inf')

    note = ""
    use_fit = mode == "fit" and np.isfinite(c1_err) and abs(c1) > 3 * c1_err
    if mode == "fit" and not use_fit:
        note = "fitted rate not significant over this span; used the nominal rate"
    if use_fit:
        scale, offset = 1.0 + float(c1), float(c0)
    else:
        scale, offset = 1.0, float(np.median(off[keep]))

    return {
        'mode':         "fit" if use_fit else "nominal",
        'unix_ref':     h0 * 1e-9 + t_ref + offset,
        't_ref':        t_ref,
        'scale':        scale,
        'tick_ns':      float(tick_ns),
        'rate_ppm':     float(c1) * 1e6,
        'rate_ppm_err': float(c1_err) * 1e6,
        'resid_rms_ms': float(rk.std()) * 1e3 if rk.size else float('nan'),
        'resid_max_ms': float(np.abs(rk).max()) * 1e3 if rk.size else float('nan'),
        'n_tie':        int(t.size),
        'n_clipped':    int((~keep).sum()),
        'note':         note,
    }


def to_unix(t, model):
    """Counter seconds (t = counter * tick) -> UNIX seconds, per clock_model()."""
    return model['unix_ref'] + (np.asarray(t, dtype=float) - model['t_ref']) * model['scale']


def load_run(events_glob):
    """Load hourly record files, concatenate, dedup restarts."""
    import glob
    u = [np.fromfile(f, dtype='<u8') for f in sorted(glob.glob(events_glob))]
    u = np.concatenate(u) if u else np.zeros(0, dtype='<u8')
    if u.size:
        keep = np.ones(u.size, dtype=bool)
        keep[1:] = u[1:] != u[:-1]
        u = u[keep]
    return u


# ------------------------------------------------------- saved clock calibration
def _jnum(x):
    """A JSON-safe number: None for NaN/inf, which json would write as a
    literal that strict parsers reject."""
    try:
        x = float(x)
    except (TypeError, ValueError):
        return None
    return x if np.isfinite(x) else None


class MarkerCal:
    """Accumulate markers during a run and summarise the clock calibration.

    TrigLoggerClockCount.run() hands every drained buffer to one of these and
    the sink writes summary() to clock_cal.json, so a finished run carries its
    own measured ppm instead of leaving it only in whatever script happened to
    read the markers. The raw markers stay in events_*.bin and remain the
    truth: this file is a derived summary, and write_clock_cal() can rebuild
    it from the records at any time.

    flip_period_s, parity, check_uniform, tick_ns  as clock_from_markers().
                    These are physics you have to state -- a guessed
                    flip_period_s would put a confidently wrong number in a
                    file -- which is why run() does not enable this by default.
    max_markers     stop storing past this many (32 MB at the default, which
                    is 23 days of a 2 Hz reference). Guards against a
                    chattering input filling memory; the summary says so.
    """

    def __init__(self, flip_period_s=0.5, parity=None, check_uniform=True,
                 tick_ns=TICK_NS, max_markers=4_000_000):
        self.flip_period_s = float(flip_period_s)
        self.parity = parity
        self.check_uniform = bool(check_uniform)
        self.tick_ns = float(tick_ns)
        self.max_markers = int(max_markers)
        self._chunks = []
        self.n_kept = 0
        self.n_markers = 0
        self.n_events = 0
        self.capped = False

    def update(self, data):
        """Take one drained buffer: raw bytes, or a uint64 array."""
        if isinstance(data, (bytes, bytearray, memoryview)):
            n = len(data) // 8
            u = np.frombuffer(data, dtype='<u8', count=n)
        else:
            u = np.asarray(data, dtype='<u8')
        if u.size == 0:
            return
        ev, mk = split_markers(u)       # boolean index: a copy, not a view
        self.n_events += int(ev.size)
        self.n_markers += int(mk.size)
        if mk.size and not self.capped:
            room = self.max_markers - self.n_kept
            if mk.size > room:
                mk, self.capped = mk[:room], True
            if mk.size:
                self._chunks.append(mk)
                self.n_kept += int(mk.size)

    def markers(self):
        """Every marker record kept so far, in arrival order."""
        if not self._chunks:
            return np.zeros(0, dtype='<u8')
        if len(self._chunks) > 1:
            self._chunks = [np.concatenate(self._chunks)]
        return self._chunks[0]

    def summary(self):
        """The calibration as a JSON-ready dict. Never raises: a run must not
        die because the clock fit was refused, and 'error' is the point of the
        file in that case."""
        out = {
            'tool':              'trig_logger_clock_count.MarkerCal',
            'generated_unix_ns': time.time_ns(),
            'generated_local':   time.strftime('%Y-%m-%dT%H:%M:%S%z'),
            'tick_ns':           self.tick_ns,
            'f_nominal_hz':      1e9 / self.tick_ns,
            'flip_period_s':     self.flip_period_s,
            'parity':            self.parity,
            'check_uniform':     self.check_uniform,
            'n_events':          int(self.n_events),
            'n_markers':         int(self.n_markers),
            'n_markers_kept':    int(self.n_kept),
            'markers_capped':    bool(self.capped),
            'ok':                False,
            'error':             None,
        }
        try:
            mk = self.markers()
            if mk.size < 2:
                out['error'] = f'only {mk.size} marker(s): nothing to fit'
                return out
            ts, idx = unpack_markers(mk)
            ts = unwrap_ts(ts.astype(np.int64))
            k = unwrap_idx(idx)
            duty, n_even, n_odd = duty_from_markers(ts, k)
            rate = check_ref_rate(ts, k)
            out.update({
                'counter_first':    int(ts[0]),
                'counter_last':     int(ts[-1]),
                'flip_index_first': int(k[0]),
                'flip_index_last':  int(k[-1]),
                'span_s_nominal':   _jnum((ts[-1] - ts[0]) * self.tick_ns * 1e-9),
                'duty':             _jnum(duty),
                'n_even':           int(n_even),
                'n_odd':            int(n_odd),
                'cycles_per_flip':  _jnum(rate['cycles_per_flip']),
                'rate_spread':      _jnum(rate['spread']),
                'rate_outliers':    int(rate['n_outliers']),
                'rate_changes_at_flip_index': rate['changes'],
            })
            try:
                clk = clock_from_markers(
                    ts, k, flip_period_s=self.flip_period_s,
                    parity=self.parity, check_uniform=self.check_uniform,
                    tick_ns=self.tick_ns)
            except ValueError as exc:
                out['error'] = str(exc)
                return out
            out.update({
                'ok':               True,
                'n_markers_used':   int(clk['t_ref'].size),
                'n_lost':           int(clk['n_lost']),
                'reference_span_s': _jnum(clk['t_ref'][-1] - clk['t_ref'][0]),
                'f_fit_hz':         _jnum(clk['f_fit']),
                'ppm_fit':          _jnum(clk['ppm_fit']),
                'sigma_fit':        _jnum(clk['sigma_fit']),
                'ppm_fit_err':      _jnum(clk['sigma_fit'] * 1e6),
                'ppm_inst_std':     _jnum(np.std(clk['ppm_inst'])
                                          if clk['ppm_inst'].size else np.nan),
                'sigma_inst_ppm':   _jnum(np.mean(clk['sigma_inst']) * 1e6
                                          if clk['sigma_inst'].size else np.nan),
            })
        except Exception as exc:                      # never kill a run
            out['error'] = f'{type(exc).__name__}: {exc}'
        return out


def write_clock_cal(events_glob, path=None, **kw):
    """Build clock_cal.json from records already on disk.

    For runs taken before the sinks wrote it, after a crash that skipped the
    sink's own write, or to redo the summary with a different parity or
    flip_period_s. events_glob as for load_run(); path defaults to
    clock_cal.json beside the first file. kw go to MarkerCal.

    Returns the summary dict, so this is also the one-liner for asking what a
    finished run's clock was doing.
    """
    import glob
    from .run_files import write_json_atomic
    files = sorted(glob.glob(events_glob))
    if not files:
        raise FileNotFoundError(f"no record files match {events_glob!r}")
    cal = MarkerCal(**kw)
    for f in files:
        cal.update(np.fromfile(f, dtype='<u8'))
    out = cal.summary()
    if path is None:
        path = os.path.join(os.path.dirname(files[0]) or '.', 'clock_cal.json')
    write_json_atomic(path, out)
    return out
