"""TrigLoggerV2 -- the trig_logger host driver rebuilt for high rate and for
runs that last weeks.

Same FPGA, same bitstream, same register map, same 64-bit record layout, same
analysis functions. Everything here is host-side.

Why v2
------
v1 spent three ssh channels per 32 kB buffer (the drain script, then ack=1,
then ack=0), each one a fresh `sh -lc` login shell on the board plus about a
dozen fork/execs of /opt/redpitaya/bin/monitor, plus a `seq 1 100000` whose
expansion alone cost more than the DMA. That is 50-100 ms of pure overhead per
buffer, so the sustained ceiling was roughly

    4096 records / 0.07 s  ~  60 ke/s

against the ~200 ke/s the FPGA front end will do at n_delay = 625. The link was
never the limit: at 60 ke/s the records are 0.5 MB/s, a few percent of what ssh
on this board can carry. The limit was round trips.

v2 opens ONE ssh channel for the whole run and keeps ONE long-lived Python
process on the board behind it (rp_trig_drain.py), speaking a framed binary
protocol. A buffer costs one round trip and no process spawns:

    v1   3 channels + ~12 forks + base64      per buffer
    v2   1 round trip on an open channel      per buffer

which should put the ceiling well past what the FPGA can generate, leaving the
front-end dead time (n_delay + trig_dead) as the only thing that sets the
maximum event rate. Measure it with bench() before trusting that.

The three v1 failure modes, fixed
---------------------------------
1. A corrupt drain reply killed the run. v1 ran base64.b64decode() on the
   reply, and binascii.Error is a ValueError, which was not in its retriable
   set -- so one bad reply raised straight out of run(). v2 drops base64
   entirely (binary frames with an explicit byte count), parses strictly, and
   treats a malformed reply as retriable like any other device error. The
   buffer has not been acked at that point, so the retry re-reads it.

2. Channel exhaustion. v1 opened three channels per buffer and closed only
   stdout's; at a few tens of buffers a second this could reach sshd's
   MaxSessions (10 by default) and start raising SSHException, which burned
   the retry budget until run() gave up. v2 opens one channel per run.

3. fsync per buffer. run_files._fsync_write fsync'd every 32 kB write, which on
   Windows in particular is slow enough to throttle the loop. v2 sets
   run_files.set_fsync_period(), so data is always flush()ed to the OS but
   fsync'd on a timer. A segment is still fsync'd before it is renamed to
   .bin, so a closed segment is as durable as it was in v1; the exposure is a
   bounded amount of the OPEN segment on a power cut, not on a crash.

Weeks-long runs
---------------
Everything v1 gained for long runs is kept: the logger is armed once and its
counter runs through the whole run, a buffer is acked only after it is on disk,
a device error reconnects instead of raising, the tie-point cadence resumes
rather than firing a catch-up burst after a stall, and SegmentedRun's atomic
.part -> .bin renames mean a reader never sees a growing file.

Added on top, all aimed at the link surviving weeks:

* ssh-level keepalive (`transport.set_keepalive`) plus TCP SO_KEEPALIVE. This
  is the piece v1 never had. The old "dies after a few hours" failure is what
  an idle NAT or firewall state table does to a quiet connection; v1 survived
  it by reconnecting after the fact, v2 keeps the connection from going quiet.
* a read timeout on the channel, so a half-open TCP connection raises instead
  of blocking the loop forever. This is the one that matters most: without it
  a dead peer that never sends a RST hangs the run with no exception to retry.
* a stall watchdog: if nothing has succeeded for stall_timeout_s, reconnect
  even though no call has raised.
* retry budget measured in TIME, not in consecutive failures. v1's
  max_retries=20 at retry_wait_s=5 gave up after 100 s of trouble, which over
  three weeks is a near certainty; v2 keeps retrying with capped backoff until
  give_up_s (default 30 min) of UNBROKEN failure has passed.
* 32-bit `dropped` and `skipped` are accumulated across their wrap. At a high
  skipped rate the raw register wraps in under a day, so a weeks-long run read
  them wrong in v1.
* a duplicate guard. A buffer is acked only after it is on disk, so a
  reconnect in that window makes the board hand the same buffer over again --
  v1 took duplicates over data loss and said so, but left them in the file.
  v2 drops the re-read prefix by timestamp and counts it in n_duplicates.

Usage
-----
    from redpitaya_control import redpitaya_dev
    from redpitaya_control.trig_logger_v2 import TrigLoggerV2
    from redpitaya_control.run_files import SegmentedRun
    import time

    dev = redpitaya_dev("171.64.56.120", "config/trig_logger.json")
    dev.base.load_bitfile()

    log = TrigLoggerV2(dev)
    log.configure(n_avg=256, n_delay=625, dir_thr=0.1, trig_sel=0, flush_ms=100)
    print(log.status())          # trig_level / avg_ready before arming
    print(log.bench())           # measured buffers/s and the implied ceiling

    sink = SegmentedRun("runs/week1", "fe57", time.time(),
                        segment_s=600, subrun_s=3600, clk_hz=log.clk_hz)
    log.run(duration=None, sink=sink)      # None = until Ctrl+C

Analysis is unchanged -- unpack, unwrap_ts, unwrap_near, fit_clock,
counter_to_unix, load_run all come from trig_logger.
"""

import base64
import json
import signal
import socket
import time

from . import run_files
from .trig_logger import TS_MASK, TS_SPAN, TrigLogger

HELPER_NAME = "rp_trig_drain.py"
REMOTE_HELPER = "/tmp/rp_trig_drain.py"

# Register fields the remote helper needs to find its way around the bank.
# Pulled from the config so there is one copy of the register map, not two.
_REG_WORDS = ("status", "ready_count", "dropped", "skipped",
              "ts_snap_lo", "ts_snap_hi", "events_lo", "events_hi")
_CTRL_BITS = ("arm", "snap", "ack")
_STATUS_BITS = ("ready", "ready_buf")


def helper_source():
    """The remote helper's source, read from the installed package."""
    import os.path
    return open(os.path.join(os.path.dirname(__file__), HELPER_NAME), "rb").read()


def accumulate(prev_raw, prev_total, raw, bits=32):
    """Follow a counter that wraps at 2**bits. Returns the extended total.

    `dropped` and `skipped` are 32-bit registers. At even a modest skip rate
    the raw value wraps in well under a day, so over a run of weeks the raw
    read is meaningless on its own.
    """
    if prev_raw is None:
        return raw
    step = (raw - prev_raw) % (1 << bits)
    return prev_total + step


class FastLink:
    """One ssh channel and one remote helper process, for a whole run.

    Every call is a single round trip on an already-open channel. Any failure
    raises OSError, EOFError or RuntimeError, which is what run() retries on.
    """

    def __init__(self, logger, read_timeout_s=20.0, keepalive_s=30.0,
                 python="python3", cdma_timeout_s=0.5):
        self.log = logger
        self.rp = logger.rp
        self.read_timeout_s = read_timeout_s
        self.keepalive_s = keepalive_s
        self.python = python
        self.cdma_timeout_s = cdma_timeout_s
        self.chan = None
        self.buf = bytearray()
        self.reg_off = None
        self.bits = None

    # --- the map handed to the helper ---------------------------------------
    def _remote_config(self):
        regs = self.log.dev.modules["trig_logger"]["registers"]
        to_int = self.rp._to_int
        reg_off = {"control": to_int(regs["arm"]["offset"])}
        for name in _REG_WORDS:
            reg_off[name] = to_int(regs[name]["offset"])
        bits = {}
        for name in _CTRL_BITS + _STATUS_BITS:
            bits[name] = to_int(regs[name]["lsb"])
        return {
            "reg_base":  to_int(regs["status"]["base"]),
            "reg_span":  max(reg_off.values()) + 4,
            "cdma_addr": self.log.cdma_addr,
            "bram_addr": self.log.bram_addr,
            "ddr_addr":  self.log.ddr_addr,
            "frame_len": self.log.frame_len,
            "reg_off":   reg_off,
            "bits":      bits,
            "count_bits": to_int(regs["ready_count"]["msb"]) + 1,
            "ts_hi_bits": to_int(regs["ts_snap_hi"]["msb"]) + 1,
            "cdma_timeout_s": self.cdma_timeout_s,
        }

    # --- lifecycle ----------------------------------------------------------
    def open(self):
        """(Re)connect ssh if needed, ship the helper, start it."""
        self.close()
        if self.rp.ssh is None or self.rp.ssh.get_transport() is None \
                or not self.rp.ssh.get_transport().is_active():
            self.rp.connect()

        tr = self.rp.ssh.get_transport()
        # Keepalive is the weeks-long-run fix: an ssh connection that goes
        # quiet gets dropped by NAT and firewall state tables after an hour or
        # so. These keep it from ever being quiet.
        tr.set_keepalive(int(self.keepalive_s))
        try:
            tr.sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        except OSError:
            pass          # not every platform exposes it; the ssh-level one carries

        sftp = self.rp.ssh.open_sftp()
        try:
            with sftp.open(REMOTE_HELPER, "wb") as f:
                f.write(helper_source())
        finally:
            sftp.close()

        cfg = self._remote_config()
        self.reg_off = cfg["reg_off"]
        self.bits = cfg["bits"]
        arg = base64.b64encode(json.dumps(cfg).encode()).decode()
        self.chan = tr.open_session()
        self.chan.set_combine_stderr(False)
        # A read timeout, so a half-open connection raises socket.timeout (an
        # OSError) instead of blocking the acquisition loop forever.
        self.chan.settimeout(self.read_timeout_s)
        self.chan.exec_command(f"{self.python} -u {REMOTE_HELPER} {arg}")
        self.buf = bytearray()

        hello = self._line()
        if not hello.startswith("HELLO"):
            raise RuntimeError(f"drain helper did not start: {hello!r}"
                               f"{self._stderr_tail()}")

    def close(self):
        if self.chan is not None:
            try:
                self.chan.close()
            except Exception:
                pass
            self.chan = None
        self.buf = bytearray()

    # --- framed reads -------------------------------------------------------
    def _fill(self):
        chunk = self.chan.recv(65536)
        if not chunk:
            raise EOFError("drain helper channel closed"
                           + self._stderr_tail())
        self.buf += chunk

    def _line(self):
        while True:
            i = self.buf.find(b"\n")
            if i >= 0:
                out = bytes(self.buf[:i])
                del self.buf[:i + 1]
                return out.decode("utf-8", "replace")
            self._fill()

    def _exact(self, n):
        while len(self.buf) < n:
            self._fill()
        out = bytes(self.buf[:n])
        del self.buf[:n]
        return out

    def _stderr_tail(self):
        """Whatever the helper managed to put on stderr, for the error text.

        The helper is written never to use stderr -- an undrained stderr would
        fill the ssh window and wedge it -- so anything here came from the
        interpreter itself, e.g. no python3 on the board.
        """
        if self.chan is None or not self.chan.recv_stderr_ready():
            return ""
        try:
            return " | stderr: " + self.chan.recv_stderr(4096).decode(
                "utf-8", "replace").strip()
        except Exception:
            return ""

    def _ask(self, cmd):
        self.chan.sendall(cmd.encode() + b"\n")
        line = self._line()
        if line.startswith("ERR "):
            raise RuntimeError("drain helper: " + line[4:])
        return line

    # --- commands -----------------------------------------------------------
    def drain(self):
        """One ready buffer as raw bytes, or None. Acks the previous one.

        The ack rides along with this command rather than taking its own round
        trip. run() only calls drain() once the previous buffer is written, so
        nothing is acked before it is safe.
        """
        line = self._ask("D")
        if line == "NONE":
            return None
        if not line.startswith("RDY "):
            raise RuntimeError(f"drain helper: unexpected reply {line!r}")
        n = int(line[4:])
        if n <= 0 or n % 8 or n > self.log.frame_len * 8:
            raise RuntimeError(f"drain helper: bad byte count {n}")
        return self._exact(n)

    def ack(self):
        self._ask("A")

    def tie_point_rtt(self):
        """(host_unix_ns, counter_cycles, round_trip_ns), same as v1's.

        One round trip on an open channel instead of a whole ssh session, so
        the window the counter was latched in is tens of times narrower and
        the tie-point is correspondingly better.
        """
        t0 = time.time_ns()
        line = self._ask("T")
        t1 = time.time_ns()
        if not line.startswith("TIE "):
            raise RuntimeError(f"drain helper: unexpected reply {line!r}")
        return (t0 + t1) // 2, int(line[4:]), t1 - t0

    def raw_counters(self):
        """(events, dropped_raw, skipped_raw) straight from the registers."""
        line = self._ask("C")
        if not line.startswith("CNT "):
            raise RuntimeError(f"drain helper: unexpected reply {line!r}")
        return tuple(int(x) for x in line[4:].split())

    def status_word(self):
        line = self._ask("S")
        if not line.startswith("STA "):
            raise RuntimeError(f"drain helper: unexpected reply {line!r}")
        return int(line[4:])

    def read_reg(self, off):
        """One register of the bank by byte offset."""
        line = self._ask(f"R {int(off)}")
        if not line.startswith("REG "):
            raise RuntimeError(f"drain helper: unexpected reply {line!r}")
        return int(line[4:])

    def is_armed(self):
        """True while the FPGA still has arm set.

        arm lives in the AXI register bank, whose only reset is
        s_axi_aresetn. So arm reading 0 after the host set it means the PL
        was reset -- a lost MMCM lock or an FCLK_RESET0_N pulse -- not
        anything the host did.
        """
        control = self.read_reg(self.reg_off["control"])
        return bool(control & (1 << self.bits["arm"]))

    def ping(self):
        if self._ask("P") != "PONG":
            raise RuntimeError("drain helper: bad ping reply")


class TrigLoggerV2(TrigLogger):
    """trig_logger host driver for high rate and multi-week runs.

    configure(), arm(), disarm(), status() and the analysis helpers are
    inherited unchanged -- they are one-off, and they are already proven. Only
    the acquisition loop is new.
    """

    def __init__(self, dev, read_timeout_s=20.0, keepalive_s=30.0,
                 python="python3"):
        super().__init__(dev)
        self.link = FastLink(self, read_timeout_s=read_timeout_s,
                             keepalive_s=keepalive_s, python=python)
        self.n_duplicates = 0
        self.totals = {'events': 0, 'dropped': 0, 'skipped': 0}
        self._raw_prev = {'events': None, 'dropped': None, 'skipped': None}
        self._cfg = None
        self.n_fpga_resets = 0

    # ------------------------------------------------------------- configure
    def configure(self, **kw):
        """As TrigLogger.configure(), but remembers the settings.

        An s_axi_aresetn pulse zeroes the whole register bank, so recovering
        from one means writing every setting again. Keeping the arguments here
        is what makes that possible without the caller re-stating them.
        """
        super().configure(**kw)
        self._cfg = dict(kw)

    # ----------------------------------------------------------------- bench
    def bench(self, seconds=2.0):
        """Measure the link, with no triggers needed.

        Returns the round-trip time of a drain call and the event rate that
        implies: one buffer of frame_len records must be drained in the time
        the FPGA takes to fill it, so

            max rate ~ frame_len / round_trip

        Compare it against the front end's own ceiling,
        clk_hz / (n_delay + trig_dead + 1), which this also reports when
        configure() has been called.
        """
        self.link.open()
        try:
            self.link.ping()
            t0 = time.monotonic()
            n = 0
            while time.monotonic() - t0 < seconds:
                self.link.drain()      # NONE while unarmed: pure round trip
                n += 1
            dt = (time.monotonic() - t0) / n
        finally:
            self.link.close()
        out = {'round_trip_ms': dt * 1e3,
               'buffers_per_s': 1.0 / dt,
               'host_max_events_per_s': self.frame_len / dt,
               'host_max_mb_per_s': self.frame_len * 8 / dt / 1e6}
        dead = getattr(self, 'n_delay', None)
        if dead is not None:
            dead += self.trig_dead + 1
            out['fpga_max_events_per_s'] = self.clk_hz / dead
            out['limited_by'] = ('host' if out['host_max_events_per_s']
                                 < out['fpga_max_events_per_s'] else 'fpga')
        return out

    # ------------------------------------------------------------------- run
    def _dedup(self, data, last_ts):
        """Drop records a reconnect made us read twice.

        A buffer is acked only after it is on disk. If the link dies in that
        window the board still has it marked ready and hands it over again, so
        the first block after a reconnect can repeat records already written.
        Records are written in counter order, so anything at or below the last
        timestamp on disk is a repeat. Guarded against the 46-bit counter
        wrap, which also looks like a decrease.
        """
        if last_ts is None:
            return data, 0
        import numpy as np
        u = np.frombuffer(data, dtype='<u8')
        ts = (u & TS_MASK).astype('i8')
        if ts[0] > last_ts or (last_ts - int(ts[0])) > TS_SPAN // 2:
            return data, 0                      # no overlap, or a real wrap
        keep = int(np.searchsorted(ts, last_ts, side='right'))
        return data[keep * 8:], keep

    def run(self, duration=None, output_dir="events", tie_period_s=1.0,
            idle_sleep_s=0.001, verbose=True, sink=None,
            counters_period_s=60.0, give_up_s=1800.0, retry_wait_s=2.0,
            max_retry_wait_s=30.0, stall_timeout_s=120.0, fsync_period_s=5.0,
            progress_period_s=0.0, health_period_s=2.0):
        """Continuous acquisition. Ctrl+C stops gracefully.

        duration           seconds, or None for no limit
        sink               where records and tie-points go. None = the v1
                           layout, output_dir/events_YYYYMMDD_HH.bin +
                           tiepoints.csv (run_files.HourlyFiles). Pass a
                           run_files.SegmentedRun for a long run.
        counters_period_s  how often events/dropped/skipped are read and
                           handed to the sink, so a long run shows WHEN
                           records were lost
        give_up_s          how long UNBROKEN failure is tolerated before
                           run() raises. Retries back off from retry_wait_s
                           to max_retry_wait_s. A single success resets it,
                           so this is a budget for one bad patch, not for the
                           run -- which is what a run of weeks needs.
        stall_timeout_s    reconnect if nothing has succeeded for this long
                           even though nothing raised, which is what a
                           half-open TCP connection looks like
                           (channel reads also have their own timeout)
        fsync_period_s     how often appended data is fsync'd; it is always
                           flush()ed to the OS, and a segment is fsync'd
                           before it is renamed, so this only bounds what a
                           POWER CUT could take out of the open segment.
                           0 = fsync every buffer, as v1 did.
        progress_period_s  seconds between one-line progress prints
                           (0 = none)
        health_period_s    how often to check that the FPGA still has arm
                           set. An s_axi_aresetn pulse -- a lost MMCM lock on
                           the ADC clock, or an FCLK_RESET0_N pulse from the
                           PS -- zeroes the whole AXI register bank while the
                           bitstream stays loaded and ssh keeps working, so
                           the logger simply stops with no error anywhere.
                           Without this check a run looks alive and writes
                           nothing until it ends. On detection the settings
                           are written again, the logger re-armed, and a
                           note recorded. 0 disables the check.

        Sets self.arm_unix_ns, self.stop_reason ("duration" or "interrupted"),
        self.n_retries, self.n_duplicates, self.n_fpga_resets, self.totals.
        """
        if health_period_s and self._cfg is None:
            raise ValueError(
                "call configure() before run(), so a reset can be recovered "
                "from, or pass health_period_s=0 to disable the check")
        import paramiko
        from .run_files import HourlyFiles
        if sink is None:
            sink = HourlyFiles(output_dir)
        run_files.set_fsync_period(fsync_period_s)
        retriable = (OSError, EOFError, RuntimeError, ValueError,
                     paramiko.SSHException)

        self.stop_reason = None
        self.n_retries = 0
        self.n_duplicates = 0
        self.n_fpga_resets = 0
        self.totals = {'events': 0, 'dropped': 0, 'skipped': 0}
        self._raw_prev = {'events': None, 'dropped': None, 'skipped': None}

        # The first connect is not retried: if the board cannot be reached at
        # all there is nothing to salvage, and failing here is clearer than
        # spending give_up_s on it. Everything after this point reconnects.
        self.link.open()
        self.link.ping()

        self.arm(clear=True)
        self.arm_unix_ns = time.time_ns()

        stop = [False]
        prev_handler = signal.getsignal(signal.SIGINT)

        def _handler(sig, frame):
            stop[0] = True
        signal.signal(signal.SIGINT, _handler)

        t_end = (time.time() + duration) if duration else float('inf')
        next_tie = time.time()
        next_ctr = time.time()
        next_prog = time.time() + progress_period_s
        next_health = time.time() + health_period_s
        n_rec = 0
        last_ts = None
        check_overlap = False
        wait = retry_wait_s
        bad_since = None
        last_ok = time.monotonic()

        try:
            sink.start(self.arm_unix_ns)
            while time.time() < t_end and not stop[0]:
                sink.poll()
                try:
                    if self.link.chan is None:
                        self.link.open()
                        check_overlap = True
                        print("  reconnected")
                    if time.monotonic() - last_ok > stall_timeout_s:
                        # Nothing raised, nothing succeeded: a half-open
                        # connection. Tear it down so the next pass reopens.
                        raise RuntimeError(
                            f"stalled {stall_timeout_s:g} s with no reply")

                    now = time.time()
                    if now >= next_tie:
                        sink.tie(*self.link.tie_point_rtt())
                        # after a stall, resume the cadence instead of firing
                        # a burst of catch-up tie-points
                        next_tie = max(next_tie + tie_period_s, now)
                    if counters_period_s and now >= next_ctr:
                        sink.counters(self._counters())
                        next_ctr = max(next_ctr + counters_period_s, now)

                    if health_period_s and now >= next_health:
                        next_health = max(next_health + health_period_s, now)
                        if not self.link.is_armed():
                            self._recover(sink)
                            # the timestamp origin has moved, and the buffers
                            # that could have held a duplicate are gone
                            last_ts = None
                            check_overlap = False

                    data = self.link.drain()
                    if data:
                        if check_overlap:
                            data, dropped_n = self._dedup(data, last_ts)
                            self.n_duplicates += dropped_n
                            check_overlap = False
                        if data:
                            sink.write(data)
                            n_rec += len(data) // 8
                            last_ts = int(
                                int.from_bytes(data[-8:], "little") & TS_MASK)
                    else:
                        time.sleep(idle_sleep_s)

                    last_ok = time.monotonic()
                    bad_since = None
                    wait = retry_wait_s

                    if progress_period_s and time.time() >= next_prog:
                        next_prog = time.time() + progress_period_s
                        print(f"  {n_rec} records, "
                              f"dropped={self.totals['dropped']}, "
                              f"skipped={self.totals['skipped']}, "
                              f"retries={self.n_retries}, "
                              f"fpga_resets={self.n_fpga_resets}")
                except retriable as exc:
                    now = time.monotonic()
                    if bad_since is None:
                        bad_since = now
                    elif now - bad_since > give_up_s:
                        raise
                    self.n_retries += 1
                    print(f"  ! device error ({exc!r}) -- reconnecting in "
                          f"{wait:g} s")
                    self.link.close()
                    self._sleep_until(now + wait, stop)
                    wait = min(wait * 2, max_retry_wait_s)
                    last_ok = time.monotonic()
            self.stop_reason = "interrupted" if stop[0] else "duration"
        finally:
            try:
                sink.close()
            finally:
                try:
                    if self.link.chan is not None:
                        self.link.ack()    # the last buffer is on disk now
                        self._counters()   # leaves the unwrapped totals set
                except Exception as exc:
                    print(f"  ! could not read final counters: {exc!r}")
                try:
                    self.disarm()
                except Exception as exc:
                    print(f"  ! could not disarm: {exc!r}")
                self.link.close()
                signal.signal(signal.SIGINT, prev_handler)

        if verbose:
            print(f"Logged {n_rec} records "
                  f"({self.stop_reason}), "
                  f"dropped={self.totals['dropped']}, "
                  f"skipped={self.totals['skipped']}, "
                  f"retries={self.n_retries}, "
                  f"duplicates dropped={self.n_duplicates}, "
                  f"fpga_resets={self.n_fpga_resets}")
        return n_rec

    # --------------------------------------------------------------- helpers
    def _counters(self):
        """events/dropped/skipped with the 32-bit counters un-wrapped."""
        events, dropped, skipped = self.link.raw_counters()
        t, raw = self.totals, self._raw_prev
        # All three are cumulative across both their register roll and an FPGA
        # reset (which sets them back to 0 and is handled by seeding raw to 0
        # in _recover, so the next read's step is the raw value itself).
        for name, value, bits in (('events', events, 46),
                                  ('dropped', dropped, 32),
                                  ('skipped', skipped, 32)):
            t[name] = accumulate(raw[name], t[name], value, bits)
            raw[name] = value
        return {'unix_ns': time.time_ns(), 'events': t['events'],
                'dropped': t['dropped'], 'skipped': t['skipped'],
                'events_raw': events, 'dropped_raw': dropped,
                'skipped_raw': skipped, 'fpga_resets': self.n_fpga_resets}

    def _recover(self, sink):
        """Bring the logger back after the PL was reset under us.

        The register bank is zeroed by an s_axi_aresetn pulse, so arm, every
        setting and all three counters are gone, along with whatever records
        were still in the BRAM buffers (up to frame_len of them, plus the
        other buffer). The bitstream is still loaded, so this is a
        reconfigure and re-arm, not a reload.

        The new run starts its timestamp at 0, which is why the note matters:
        unwrap_ts() across the boundary would silently produce nonsense, and
        fit_clock() has to be run per interval between resets rather than over
        the whole stretch.
        """
        self.n_fpga_resets += 1
        lost_max = self.frame_len * 2
        print(f"  ! FPGA logic was reset (#{self.n_fpga_resets}) -- "
              f"reconfiguring and re-arming; up to {lost_max} buffered "
              f"records lost, timestamp restarts at 0")

        self.configure(**self._cfg)
        self.arm(clear=True)
        self.arm_unix_ns = time.time_ns()

        # The FPGA counters restarted at 0. Seed the previous raw reads with 0
        # rather than None so the next read adds the new count to the running
        # totals instead of replacing them.
        self._raw_prev = {'events': 0, 'dropped': 0, 'skipped': 0}

        info = {'index': self.n_fpga_resets,
                'rearm_unix_ns': self.arm_unix_ns,
                'max_records_lost': lost_max,
                'totals_before': dict(self.totals)}
        if hasattr(sink, 'note'):
            sink.note('fpga_reset', info)
        return info

    @staticmethod
    def _sleep_until(t_mono, stop):
        """Sleep, but notice Ctrl+C within 100 ms."""
        while time.monotonic() < t_mono and not stop[0]:
            time.sleep(0.1)
