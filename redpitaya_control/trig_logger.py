"""Host-side driver for the FPGA trig_logger core.

Three inputs, one record per digital trigger:

    IN1 (fast ADC ch A)  energy, boxcar-averaged over n_avg samples
    IN2 (fast ADC ch B)  piezo direction, thresholded to -1 / 0 / +1
    DIO pin              pulse trigger (rising edge by default)

Usage:
    dev = redpitaya_dev("171.64.56.120", "config/trig_logger.json")
    dev.base.load_bitfile()

    log = TrigLogger(dev)
    log.configure(n_avg=4, n_delay=16, dir_thr=0.1,
                  trig_sel=0, flush_ms=100)   # n_delay is CYCLES: 16 = 128 ns
    log.run(duration=60, output_dir="run1")   # None = run until Ctrl+C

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

CLK_HZ   = 125_000_000           # default; overridden from the config
TICK_NS  = 1e9 / CLK_HZ          # nominal ns per count (8.0 at 125 MHz)


def unpack(u64):
    """Decode a raw uint64 array -> (timestamp_cycles, energy, direction).

    energy    : int16, the boxcar average as the FPGA computed it
    direction : int8 in {-1, 0, +1}
    """
    u64 = np.asarray(u64, dtype='<u8')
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
    wraps[1:] = np.cumsum(np.diff(ts) < 0)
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


LOGGER_MODULES = ('trig_logger', 'trig_logger_clock_count')


def logger_module(config):
    """Name of the logger module in an FPGA config dict.

    trig_logger_clock_count has trig_logger's register map plus mark_en,
    mark_lost and marks, so this driver runs either bitstream. Only the
    clock-count one can write direction-change markers (configure(mark_en=)).
    """
    mods = config.get('modules', {})
    for name in LOGGER_MODULES:
        if name in mods:
            return name
    raise KeyError(f"no logger module in the FPGA config: expected one of {LOGGER_MODULES}")


def has_markers(config):
    """True if the bitstream can write direction-change markers (mark_en)."""
    return 'mark_en' in config['modules'][logger_module(config)].get('registers', {})


def limits_from_config(config):
    """What configure()/check_settings() need from an FPGA config dict."""
    acq = config.get('acquisition', {})
    st = config['modules'][logger_module(config)].get('settings', {})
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


class TrigLogger:
    def __init__(self, dev):
        """
        dev: a connected redpitaya_dev instance whose config has a
             'trig_logger' or 'trig_logger_clock_count' module and an
             'acquisition' section.
        """
        self.dev = dev
        self.rp  = dev.base
        self.mod = logger_module(dev.config)
        self.markers = has_markers(dev.config)   # bitstream can write markers
        self.mark_en = False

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
        flush_ms     MILLISECONDS before a partially filled buffer is
                     published, so a low trigger rate still produces data
                     (0 = never). Host-latency housekeeping, not signal
                     timing, which is why this one stays in human units.
        mark_en      trig_logger_clock_count bitstream only: also write a
                     marker record (direction code 2, the FPGA's flip index
                     in the energy field) on every change of the IN2
                     direction code. Use one threshold (dir_thr_pos ==
                     dir_thr_neg): a dead zone turns one edge into two
                     changes. Readers must drop or split the markers
                     (trig_logger_clock_count.split_markers) -- unpack() here
                     decodes one as a direction-0 record.
        """
        if mark_en and not self.markers:
            raise ValueError(f"mark_en needs the trig_logger_clock_count bitstream; "
                             f"this FPGA config has {self.mod!r}")
        v = check_settings(n_avg, n_delay, dir_thr, dir_thr_pos, dir_thr_neg,
                           trig_sel, trig_invert, trig_dead, flush_ms,
                           self.frame_len if frame_len is None else frame_len,
                           self.max_log_avg, self.max_frame_len, self.clk_hz)
        self.frame_len = v['frame_len']

        s = self.dev.set_register
        s(self.mod, 'arm', 0, raw=True)
        s(self.mod, 'frame_len',   self.frame_len, raw=True)
        # flush_ticks counts clock cycles: the timestamp has no prescaler.
        s(self.mod, 'flush_ticks', self.cycles(flush_ms * 1e-3), raw=True)
        s(self.mod, 'log_n_avg',   v['log_n_avg'], raw=True)
        s(self.mod, 'n_delay',     v['n_delay'], raw=True)
        s(self.mod, 'trig_dead',   v['trig_dead'], raw=True)
        s(self.mod, 'dir_thr_pos', v['dir_thr_pos'])
        s(self.mod, 'dir_thr_neg', v['dir_thr_neg'])
        s(self.mod, 'trig_sel',    v['trig_sel'], raw=True)
        s(self.mod, 'trig_invert', v['trig_invert'], raw=True)
        if self.markers:            # always written, so an old setting can't linger
            s(self.mod, 'mark_en', int(bool(mark_en)), raw=True)
        self.mark_en   = bool(mark_en)

        self.n_avg     = n_avg
        self.n_delay   = v['n_delay']
        self.trig_dead = v['trig_dead']
        self.flush_ms  = flush_ms
        # what recover() writes back after the FPGA logic was reset
        self._configure_kw = dict(n_avg=n_avg, n_delay=n_delay, dir_thr=dir_thr,
                                  dir_thr_pos=dir_thr_pos, dir_thr_neg=dir_thr_neg,
                                  trig_sel=trig_sel, trig_invert=trig_invert,
                                  trig_dead=trig_dead, flush_ms=flush_ms,
                                  frame_len=self.frame_len, mark_en=bool(mark_en))

    # ------------------------------------------------------------ run control
    def arm(self, clear=True):
        self.dev.set_register(self.mod, 'reset', 1, raw=True)
        self.dev.set_register(self.mod, 'reset', 0, raw=True)
        if clear:
            self.dev.set_register(self.mod, 'clear_ts', 1, raw=True)
            self.dev.set_register(self.mod, 'arm', 1, raw=True)
            self.dev.set_register(self.mod, 'clear_ts', 0, raw=True)
        else:
            self.dev.set_register(self.mod, 'arm', 1, raw=True)
        self._armed = True

    def disarm(self):
        self.dev.set_register(self.mod, 'arm', 0, raw=True)
        self._armed = False

    def snap_counter(self):
        """Latch and read the 46-bit clock-cycle counter."""
        self.dev.set_register(self.mod, 'snap', 1, raw=True)
        self.dev.set_register(self.mod, 'snap', 0, raw=True)
        lo = self.dev.get_register(self.mod, 'ts_snap_lo', raw=True)
        hi = self.dev.get_register(self.mod, 'ts_snap_hi', raw=True)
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
        r = self.dev.modules[self.mod]['registers']
        addr = lambda n: self.rp._to_int(r[n]['base']) + self.rp._to_int(r[n]['offset'])
        ctrl, bit = addr('snap'), 1 << r['snap']['lsb']
        hi_mask = (1 << (r['ts_snap_hi']['msb'] + 1)) - 1
        if self.rp.helper is not None:          # one round trip, ~1 ms
            t0 = time.time_ns()
            raw = self.rp.helper.snap(ctrl, bit, addr('ts_snap_lo'), addr('ts_snap_hi'))
            t1 = time.time_ns()
            ctr = (((raw >> 32) & hi_mask) << 32) | (raw & 0xFFFFFFFF)
            return (t0 + t1) // 2, ctr, t1 - t0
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

    def health(self):
        """Is the logger still set up as configure() and arm() left it?

        One remote command reads the control word and frame_len. Returns
        {'ok': bool, 'why': str, 'ctrl': int, 'frame_len': int}. A reset of
        the FPGA logic clears both (arm bit 0, frame_len 0).
        """
        r = self.dev.modules[self.mod]['registers']
        addr = lambda n: self.rp._to_int(r[n]['base']) + self.rp._to_int(r[n]['offset'])
        m = self.mon
        if self.rp.helper is not None:
            ctrl, fl = self.rp.helper.read(addr('arm')), self.rp.helper.read(addr('frame_len'))
        else:
            out = self.rp._sh(f"sh -lc '{m} {addr('arm')}; {m} {addr('frame_len')}'")
            try:
                ctrl, fl = (int(x.strip(), 16) for x in out.split())
            except ValueError:
                raise RuntimeError(f"health: unexpected monitor output {out!r}")
        fl &= (1 << (r['frame_len']['msb'] + 1)) - 1
        why = []
        if self._armed and not (ctrl >> r['arm']['lsb']) & 1:
            why.append("arm bit cleared")
        if fl != self.frame_len:
            why.append(f"frame_len {fl} (set {self.frame_len})")
        return {'ok': not why, 'why': ", ".join(why), 'ctrl': ctrl, 'frame_len': fl}

    def recover(self):
        """Write the last configure() settings back and re-arm with a fresh
        counter. Returns the new arm time (host ns). Raises RuntimeError if
        the settings do not read back."""
        if not getattr(self, '_configure_kw', None):
            raise RuntimeError("recover() needs a previous configure()")
        self.configure(**self._configure_kw)
        self.arm(clear=True)
        arm_ns = time.time_ns()
        h = self.health()
        if not h['ok']:
            raise RuntimeError(f"re-arm did not take: {h['why']}")
        return arm_ns

    def status(self):
        """Read the status bits as a dict (handy during bring-up)."""
        g = self.dev.get_register
        st = {
            'ready':      g(self.mod, 'ready',      raw=True),
            'ready_buf':  g(self.mod, 'ready_buf',  raw=True),
            'busy':       g(self.mod, 'busy',       raw=True),
            'avg_ready':  g(self.mod, 'avg_ready',  raw=True),
            'trig_level': g(self.mod, 'trig_level', raw=True),
            'events':     self.total_events(),
            'dropped':    self.dropped(),
            'skipped':    self.skipped(),
            'energy_now': g(self.mod, 'energy_now'),
            'dir_now':    self.dir_now(),
        }
        if self.markers:
            st['marks']     = g(self.mod, 'marks', raw=True)
            st['mark_lost'] = g(self.mod, 'mark_lost', raw=True)
        return st

    def counters(self):
        """events / dropped / skipped since arming, with the host time read
        (and marks / mark_lost with markers on)."""
        c = {'unix_ns': time.time_ns(), 'events': self.total_events(),
             'dropped': self.dropped(), 'skipped': self.skipped()}
        if self.mark_en:
            g = self.dev.get_register
            c['marks'] = g(self.mod, 'marks', raw=True)
            c['mark_lost'] = g(self.mod, 'mark_lost', raw=True)
        return c

    def dropped(self):
        """Records lost because both BRAM buffers were full (host too slow)."""
        return self.dev.get_register(self.mod, 'dropped', raw=True)

    def skipped(self):
        """Triggers ignored: arrived during n_delay / trig_dead, or before the
        boxcar window was primed. Not a host problem -- a rate problem."""
        return self.dev.get_register(self.mod, 'skipped', raw=True)

    def total_events(self):
        lo = self.dev.get_register(self.mod, 'events_lo', raw=True)
        hi = self.dev.get_register(self.mod, 'events_hi', raw=True)
        return (hi << 32) | lo

    def dir_now(self):
        """Live direction code decoded to -1 / 0 / +1."""
        code = self.dev.get_register(self.mod, 'dir_now', raw=True)
        return {0: 0, 1: 1, 3: -1}.get(code, 0)

    # ----------------------------------------------------------------- drain
    def _drain_once(self):
        """CDMA one ready buffer to host. Returns raw bytes or None.
        Does NOT ack -- caller must ack after a durable write."""
        base = self.rp._to_int(
            self.dev.modules[self.mod]['registers']['status']['base'])
        b = base
        c, d = self.cdma_addr, self.ddr_addr
        R_STATUS = 0x30
        R_COUNT  = 0x34
        if self.rp.helper is not None:          # same steps, one round trip
            return self.rp.helper.drain(b + R_STATUS, b + R_COUNT, self.bram_addr,
                                        self.frame_len, c, d)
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
        self.dev.set_register(self.mod, 'ack', 1, raw=True)
        self.dev.set_register(self.mod, 'ack', 0, raw=True)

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
            idle_sleep_s=0.001, verbose=True, sink=None,
            counters_period_s=60.0, max_retries=20, retry_wait_s=5.0,
            on_status=None, status_period_s=5.0,
            auto_recover=False, health_period_s=10.0, on_reset=None,
            before_recover=None):
        """Continuous acquisition. Ctrl+C stops gracefully.

        duration: seconds, or None for infinite.
        sink: where records and tie-points go. None = the original layout,
              output_dir/events_YYYYMMDD_HH.bin + tiepoints.csv
              (run_files.HourlyFiles). Pass a run_files.SegmentedRun for
              subruns and segments; output_dir is then ignored.
        counters_period_s: how often events/dropped/skipped are read and
              handed to the sink, so a long run shows WHEN records were lost.
        max_retries: consecutive device errors (SSH drop, CDMA error) that
              are survived by reconnecting, retry_wait_s apart. The logger
              stays armed in the FPGA meanwhile; a buffer is acked only after
              it is on disk, so a retry re-reads it rather than losing it.
        on_status: optional callback(dict) every status_period_s with the
              elapsed time, records so far, records in the last interval,
              retries and the last counters() read. Host-side numbers only:
              it adds no device traffic.
        auto_recover: what to do when the FPGA logic was reset under the run
              (its counter jumped off the host clock at a tie-point, or the
              health() check every health_period_s found the arm bit or
              frame_len cleared). False: report it and carry on as before,
              so the logger stays disarmed. True: write the settings back,
              re-arm with a fresh counter and start a new subrun there
              (sink.restart), losing a few seconds of data.
        on_reset: optional callback(dict) for each detected reset, with
              its time, the reason, the counter before/after and whether
              (and when) it was recovered. Also kept in self.resets.
        before_recover: optional callback(dict) run before each recovery
              attempt (after a reconnect), with the pending reset event;
              e.g. reload the bitstream when the board rebooted into another
              image. Keys it adds to the event are kept (self.resets,
              on_reset, sink.restart). An exception from it counts as a
              device error: reconnect and retry, up to max_retries.

        Sets self.arm_unix_ns (host time just after the counter was cleared,
        the latest one after a recovery), self.stop_reason ("duration" or
        "interrupted"), self.n_retries and self.resets.
        """
        import paramiko
        from .run_files import HourlyFiles
        if sink is None:
            sink = HourlyFiles(output_dir)
        retriable = (OSError, EOFError, RuntimeError, paramiko.SSHException)
        if auto_recover and not hasattr(sink, 'restart'):
            raise ValueError("auto_recover needs a sink with restart() (run_files.SegmentedRun)")

        self.arm(clear=True)
        self.arm_unix_ns = time.time_ns()
        self.stop_reason = None
        self.n_retries   = 0
        self.last_counters = None
        self.resets      = []
        last_tie = None          # (host_ns, counter) of the last good tie-point
        pending  = None          # a detected reset still to be recovered
        tol_ns   = 0.5e9         # counter vs host-clock disagreement that means a reset

        def _reset(reason, host_ns, ctr_before, ctr_after):
            ev = {'unix_ns': host_ns, 'local': time.strftime('%Y-%m-%d %H:%M:%S',
                                                             time.localtime(host_ns / 1e9)),
                  'reason': reason, 'counter_before': ctr_before,
                  'counter_after': ctr_after, 'recovered': False,
                  'rearm_unix_ns': None}
            self.resets.append(ev)
            if on_reset:
                on_reset(ev)
            else:
                print(f"  ! FPGA logic reset at {ev['local']}: {reason}"
                      + ("" if auto_recover else " (auto_recover off: not re-armed)"))
            return ev

        stop = [False]
        prev_handler = signal.getsignal(signal.SIGINT)
        def _handler(sig, frame):
            stop[0] = True
        signal.signal(signal.SIGINT, _handler)

        t_end    = (time.time() + duration) if duration else float('inf')
        next_tie = time.time()
        next_ctr = time.time()
        next_health = time.time() + health_period_s if health_period_s else float('inf')
        n_rec    = 0
        failures = 0
        need_reconnect = False
        t_run0 = next_status = time.time()
        last_status = (t_run0, 0)

        try:
            sink.start(self.arm_unix_ns)
            while time.time() < t_end and not stop[0]:
                sink.poll()
                if on_status and time.time() >= next_status:
                    now = time.time()
                    on_status({'elapsed_s': now - t_run0, 'n_records': n_rec,
                               'interval_s': now - last_status[0],
                               'interval_records': n_rec - last_status[1],
                               'retries': self.n_retries, 'counters': self.last_counters})
                    last_status = (now, n_rec)
                    next_status = max(next_status + status_period_s, now)
                try:
                    if need_reconnect:
                        self._reconnect(retry_wait_s, stop)
                        need_reconnect = False
                        print("  reconnected")
                    if pending is not None:
                        # Records still in the FPGA belong to the reset
                        # logic's counter: re-arming clears them (<~1 s).
                        if before_recover:
                            before_recover(pending)
                        arm_ns = self.recover()
                        self.arm_unix_ns = arm_ns
                        pending.update(recovered=True, rearm_unix_ns=arm_ns)
                        sink.restart(arm_ns, dict(pending))
                        if on_reset:
                            on_reset(pending)
                        else:
                            print(f"  re-armed after {(arm_ns - pending['unix_ns']) / 1e9:.1f} s, new subrun")
                        pending, last_tie = None, None
                        next_tie = time.time()
                        next_health = time.time() + (health_period_s or float('inf'))
                    now = time.time()
                    if now >= next_tie:
                        host_ns, ctr, rtt = self.tie_point_rtt()
                        why = None
                        if last_tie is not None:
                            # the counter must advance with the host clock,
                            # modulo its 46-bit wrap (6.5 days)
                            exp = last_tie[1] + (host_ns - last_tie[0]) * self.clk_hz / 1e9
                            off = (ctr - exp + TS_SPAN / 2) % TS_SPAN - TS_SPAN / 2
                            if abs(off) * 1e9 / self.clk_hz > tol_ns + rtt:
                                why = (f"counter {last_tie[1]} -> {ctr}, "
                                       f"{off / self.clk_hz:+.3f} s off the host clock")
                        if why is None:
                            sink.tie(host_ns, ctr, rtt)
                            last_tie = (host_ns, ctr)
                        else:
                            ev = _reset(why, host_ns, last_tie[1], ctr)
                            if auto_recover:
                                pending = ev
                            else:
                                sink.tie(host_ns, ctr, rtt)    # as before: keep logging ties
                                last_tie = (host_ns, ctr)
                        # after a stall, resume the cadence instead of
                        # firing a burst of catch-up tie-points
                        next_tie = max(next_tie + tie_period_s, now)
                    if pending is None and now >= next_health:
                        next_health = now + health_period_s
                        h = self.health()
                        # without auto_recover the logger stays reset, so only
                        # the first failed check is news
                        if not h['ok'] and (auto_recover or not self.resets):
                            ev = _reset(h['why'], time.time_ns(),
                                        last_tie[1] if last_tie else None, None)
                            if auto_recover:
                                pending = ev
                    if pending is not None:
                        continue
                    if counters_period_s and now >= next_ctr:
                        self.last_counters = self.counters()
                        sink.counters(self.last_counters)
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

            # Collect what the FPGA still holds at the stop: a partly filled
            # buffer is only published after flush_ms, so keep draining that
            # long (the logger is still armed; a few late records come too).
            if not need_reconnect:
                t_tail = time.time() + max(2e-3 * getattr(self, 'flush_ms', 100), 0.3)
                while time.time() < t_tail:
                    try:
                        data = self._drain_once()
                        if data:
                            sink.write(data)
                            self._ack()
                            n_rec += len(data) // 8
                        else:
                            time.sleep(idle_sleep_s)
                    except retriable as exc:
                        print(f"  ! final drain stopped: {exc!r}")
                        break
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
