"""Self-checking tests for TrigLoggerV2, with no board.

The real rp_trig_drain.py protocol loop runs as a subprocess against a
simulated ping-pong buffer (fake_board.py), and the real FastLink drives it
over a pipe that stands in for the ssh channel. So the framing, the command
dispatch, the ack bookkeeping, the duplicate guard and the counter unwrap are
all exercised as shipped; only the ssh transport and /dev/mem are stubbed.

    python3 tests/test_trig_logger_v2.py
"""
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from redpitaya_control.trig_logger import TS_SPAN, unpack
from redpitaya_control.trig_logger_v2 import FastLink, TrigLoggerV2, accumulate

HERE = os.path.dirname(os.path.abspath(__file__))
FAKE = os.path.join(HERE, "fake_board.py")

checks = []


def check(name, ok, detail=""):
    checks.append((name, ok, detail))
    print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"   {detail}" if detail else ""))


class PipeChan:
    """A paramiko Channel stand-in backed by the helper subprocess's pipes."""

    def __init__(self, args=()):
        self.p = subprocess.Popen([sys.executable, FAKE, *args],
                                  stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE)

    def sendall(self, data):
        self.p.stdin.write(data)
        self.p.stdin.flush()

    def recv(self, n):
        return self.p.stdout.read1(n)

    def settimeout(self, t):
        pass

    def set_combine_stderr(self, flag):
        pass

    def recv_stderr_ready(self):
        return False

    def close(self):
        try:
            self.p.stdin.close()
        except Exception:
            pass
        self.p.wait(timeout=5)


class StubLogger:
    """The little FastLink actually needs from its logger."""
    frame_len = 4096
    rp = None
    dev = None


def link_on(args=()):
    link = FastLink(StubLogger())
    link.chan = PipeChan(args)
    hello = link._line()
    assert hello.startswith("HELLO"), hello
    return link


# ---------------------------------------------------------------- protocol
def test_protocol():
    link = link_on(["--buffers", "3", "--count", "8"])
    try:
        link.ping()
        check("ping round trip", True)

        blocks = []
        while True:
            data = link.drain()
            if data is None:
                break
            blocks.append(data)
        check("drains every buffer then reports NONE", len(blocks) == 3,
              f"got {len(blocks)}")
        check("each buffer is 8 records of 8 bytes",
              all(len(b) == 64 for b in blocks),
              f"{[len(b) for b in blocks]}")

        ts, energy, direction = unpack(np.frombuffer(b"".join(blocks), '<u8'))
        check("timestamps strictly increasing across buffers",
              bool(np.all(np.diff(ts.astype('i8')) > 0)))
        check("energy decodes as the fake wrote it",
              list(energy[:3]) == [100, 101, 102], str(energy[:3]))
        check("direction decodes to -1/0/+1",
              set(np.unique(direction)) <= {-1, 0, 1},
              str(np.unique(direction)))

        host_ns, ctr, rtt = link.tie_point_rtt()
        check("tie point returns a counter and a positive round trip",
              ctr > 0 and rtt > 0, f"ctr={ctr} rtt={rtt} ns")

        events, dropped, skipped = link.raw_counters()
        check("counters read back", events == 24 and dropped == 0,
              f"events={events} dropped={dropped} skipped={skipped}")

        check("status word reads", isinstance(link.status_word(), int))
    finally:
        link.close()


def test_error_is_retriable():
    """A failing drain must raise RuntimeError, not kill the link.

    This is v1 bug 1: there, a bad reply raised binascii.Error (a ValueError),
    which was not in run()'s retriable set, so one bad buffer ended the run.
    """
    link = link_on(["--buffers", "3", "--count", "8", "--fail-at", "2"])
    try:
        link.drain()
        raised = None
        try:
            link.drain()
        except Exception as exc:
            raised = exc
        check("a drain error raises RuntimeError",
              isinstance(raised, RuntimeError), repr(raised))
        check("RuntimeError is in run()'s retriable set",
              isinstance(raised, (OSError, EOFError, RuntimeError, ValueError)))
        check("the link still works after the error",
              link.drain() is not None)
    finally:
        link.close()


def test_dead_helper_is_retriable():
    """A dead helper must raise something run() retries on.

    Which exception depends on whether the write or the read notices first --
    BrokenPipeError here, SSHException or socket.timeout over real ssh. All
    that matters is that it lands in the retriable set, so the run reconnects
    instead of ending. This is v1 bug 2's other half: there, the exception
    that mattered was eventually fatal because the retry budget ran out.
    """
    link = link_on(["--buffers", "0"])
    link.chan.p.kill()
    link.chan.p.wait()
    raised = None
    try:
        for _ in range(3):
            link.drain()
    except Exception as exc:
        raised = exc
    check("a dead helper raises a retriable error",
          isinstance(raised, (OSError, EOFError, RuntimeError, ValueError)),
          repr(raised))
    link.close()


# ------------------------------------------------------------- duplicates
def test_dedup():
    log = TrigLoggerV2.__new__(TrigLoggerV2)

    def block(start, n=8):
        return b"".join(((1000 + 10 * (start + i)) | (100 << 48)).to_bytes(8, "little")
                        for i in range(n))

    first = block(0)
    last_ts = 1000 + 10 * 7

    data, n = log._dedup(block(0), last_ts)
    check("a fully repeated buffer is dropped", data == b"" and n == 8,
          f"{len(data)} bytes, {n} dropped")

    data, n = log._dedup(block(4), last_ts)
    check("a partly repeated buffer keeps only the new records",
          n == 4 and len(data) == 32, f"{len(data)} bytes, {n} dropped")

    data, n = log._dedup(block(8), last_ts)
    check("a fresh buffer is untouched", n == 0 and len(data) == 64)

    data, n = log._dedup(block(0), None)
    check("nothing on disk yet means no dedup", n == 0 and len(data) == 64)

    # a counter wrap also looks like a decrease; it must not be mistaken
    wrapped = b"".join(((5 + 10 * i) | (100 << 48)).to_bytes(8, "little")
                       for i in range(8))
    data, n = log._dedup(wrapped, TS_SPAN - 100)
    check("a 46-bit counter wrap is not mistaken for a duplicate",
          n == 0 and len(data) == 64, f"{n} dropped")


def test_stuck_ack_is_caught_by_dedup():
    """What a reconnect does: the board hands the same buffer over again."""
    link = link_on(["--buffers", "3", "--count", "8", "--stuck-ack"])
    log = TrigLoggerV2.__new__(TrigLoggerV2)
    try:
        a = link.drain()
        b = link.drain()
        check("a stuck ack really does repeat the buffer", a == b)
        last_ts = int(int.from_bytes(a[-8:], "little") & ((1 << 46) - 1))
        data, n = log._dedup(b, last_ts)
        check("the duplicate guard drops the whole repeat",
              data == b"" and n == 8, f"{len(data)} bytes, {n} dropped")
    finally:
        link.close()


# ---------------------------------------------------------- counter unwrap
def test_accumulate():
    check("first read seeds the total", accumulate(None, 0, 7) == 7)
    check("a normal step adds the difference",
          accumulate(10, 10, 25) == 25)
    check("a 32-bit wrap keeps counting",
          accumulate(2**32 - 5, 2**32 - 5, 5) == 2**32 + 5,
          str(accumulate(2**32 - 5, 2**32 - 5, 5)))
    # 0 -> 2**31 -> 2**32-1 -> 3 (wrap) -> 2**31 (wrap)
    # steps: seed, +2**31, +2**31-1, +4, +2**31-3  ==  2**32 + 2**31
    total, prev = 0, None
    for raw in (0, 2**31, 2**32 - 1, 3, 2**31):
        total = accumulate(prev, total, raw)
        prev = raw
    check("a run of wraps accumulates to the right total",
          total == 2**32 + 2**31, str(total))


# -------------------------------------------------------- byte-count guard
def test_bad_byte_count():
    class BadChan(PipeChan):
        def __init__(self):
            self.sent = []
            self.out = bytearray(b"HELLO 1\nRDY 7\n")

        def sendall(self, data):
            self.sent.append(data)

        def recv(self, n):
            out = bytes(self.out[:n])
            del self.out[:n]
            return out or b""

        def close(self):
            pass

    link = FastLink(StubLogger())
    link.chan = BadChan()
    link._line()
    raised = None
    try:
        link.drain()
    except Exception as exc:
        raised = exc
    check("a byte count that is not a whole number of records is rejected",
          isinstance(raised, RuntimeError), repr(raised))


# ------------------------------------------------------------------- run()
class FakeDev:
    """Enough of redpitaya_dev for arm()/disarm(). configure() is not called."""

    def __init__(self):
        self.writes = []

    def set_register(self, mod, name, value, raw=False):
        self.writes.append((name, value))

    def get_register(self, mod, name, raw=False):
        return 0


def logger_on(tmp, args):
    """A TrigLoggerV2 whose link opens a pipe to the fake board."""
    log = TrigLoggerV2.__new__(TrigLoggerV2)
    log.dev = FakeDev()
    log.rp = None
    log.frame_len = 4096
    log.clk_hz = 125_000_000
    log._armed = False
    log.n_duplicates = 0
    log.totals = {'events': 0, 'dropped': 0, 'skipped': 0}
    log._raw_prev = {'dropped': None, 'skipped': None}
    log.link = FastLink(StubLogger())
    log.n_opens = 0

    def fake_open():
        log.link.close()
        log.link.chan = PipeChan(args)
        log.link.buf = bytearray()
        log.n_opens += 1
        hello = log.link._line()
        assert hello.startswith("HELLO"), hello

    log.link.open = fake_open
    return log


def read_all(d):
    out = b""
    for name in sorted(os.listdir(d)):
        if name.endswith(".bin"):
            out += open(os.path.join(d, name), "rb").read()
    return out


def test_run_clean():
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        log = logger_on(tmp, ["--buffers", "5", "--count", "16",
                              "--state", os.path.join(tmp, "s.json")])
        n = log.run(duration=3.0, output_dir=tmp, tie_period_s=0.2,
                    counters_period_s=0.5, verbose=False, fsync_period_s=5.0)
        check("run() logged every record", n == 80, f"{n} records")
        data = read_all(tmp)
        check("every record reached the file", len(data) == 80 * 8,
              f"{len(data)} bytes")
        ts, energy, direction = unpack(np.frombuffer(data, "<u8"))
        check("records on disk are in counter order",
              bool(np.all(np.diff(ts.astype("i8")) > 0)))
        check("no duplicates on a clean run", log.n_duplicates == 0)
        check("no retries on a clean run", log.n_retries == 0)
        check("stop reason is the duration", log.stop_reason == "duration",
              str(log.stop_reason))
        check("the logger was armed and disarmed",
              ("arm", 1) in log.dev.writes and ("arm", 0) in log.dev.writes)
        check("tie-points were written",
              os.path.getsize(os.path.join(tmp, "tiepoints.csv")) > 0)
        check("counters were unwrapped and recorded",
              log.totals["events"] == 80, str(log.totals))


def test_run_survives_a_reconnect():
    """A mid-run device error must reconnect and lose nothing.

    The board still has the un-acked buffer marked ready, so it hands the same
    one over again; the duplicate guard drops the repeat. Net: every record
    exactly once, which is what v1 promised but did not deliver -- it left the
    duplicate in the file.
    """
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        log = logger_on(tmp, ["--buffers", "5", "--count", "16", "--fail-at", "3",
                              "--state", os.path.join(tmp, "s.json")])
        n = log.run(duration=6.0, output_dir=tmp, tie_period_s=0.2,
                    counters_period_s=0.5, verbose=False,
                    retry_wait_s=0.2, max_retry_wait_s=0.2)
        check("the error forced exactly one reconnect", log.n_opens == 2,
              f"{log.n_opens} opens")
        check("the retry was counted", log.n_retries == 1,
              f"{log.n_retries} retries")
        data = read_all(tmp)
        ts, _, _ = unpack(np.frombuffer(data, "<u8"))
        check("no record is on disk twice",
              len(np.unique(ts)) == len(ts),
              f"{len(ts)} records, {len(np.unique(ts))} unique")
        check("records are still in counter order",
              bool(np.all(np.diff(ts.astype("i8")) > 0)))
        check("the re-read buffer was detected and dropped",
              log.n_duplicates > 0, f"{log.n_duplicates} dropped")
        check("every record landed exactly once", n == 80 and len(ts) == 80,
              f"n={n} on disk={len(ts)}")


def test_run_gives_up_eventually():
    """give_up_s is a budget for one bad patch, not a retry count."""
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        # fail-at 1 breaks the link; every reopen after that fails too, so
        # this is one unbroken outage rather than a flaky link.
        log = logger_on(tmp, ["--buffers", "0", "--count", "16",
                              "--fail-at", "1"])
        first = log.link.open

        def open_once_then_fail():
            if log.n_opens == 0:
                return first()
            raise OSError("simulated link down")

        log.link.open = open_once_then_fail
        raised = None
        t0 = time.monotonic()
        try:
            log.run(duration=60.0, output_dir=tmp, verbose=False,
                    give_up_s=1.0, retry_wait_s=0.2, max_retry_wait_s=0.2)
        except Exception as exc:
            raised = exc
        dt = time.monotonic() - t0
        check("an unbroken outage eventually raises",
              isinstance(raised, OSError), repr(raised))
        check("it kept the stall watchdog from firing first",
              "simulated link down" in str(raised), repr(raised))
        check("it raises after give_up_s, not after a retry count",
              1.0 <= dt < 6.0, f"{dt:.1f} s")
        check("it retried many times before giving up", log.n_retries >= 3,
              f"{log.n_retries} retries")


def test_fsync_period():
    """Bug 3: v1 fsync'd every buffer. The knob must actually take effect."""
    from redpitaya_control import run_files
    run_files.set_fsync_period(0.0)
    check("default is fsync every write", run_files._FSYNC_PERIOD_S == 0.0)
    run_files.set_fsync_period(5.0)
    check("the period is settable", run_files._FSYNC_PERIOD_S == 5.0)
    import tempfile
    with tempfile.TemporaryDirectory() as tmp:
        calls = []
        real = os.fsync
        run_files.os.fsync = lambda fd: calls.append(fd)
        try:
            sink = run_files.HourlyFiles(tmp)
            sink.start(0)
            for _ in range(20):
                sink.write(b"\x00" * 8)
            sink.close()
        finally:
            run_files.os.fsync = real
        check("20 buffers inside the period cost one fsync, not 20",
              len(calls) == 1, f"{len(calls)} fsyncs")
    run_files.set_fsync_period(0.0)


def main():
    for fn in (test_protocol, test_error_is_retriable,
               test_dead_helper_is_retriable, test_dedup,
               test_stuck_ack_is_caught_by_dedup, test_accumulate,
               test_bad_byte_count, test_run_clean,
               test_run_survives_a_reconnect, test_run_gives_up_eventually,
               test_fsync_period):
        print(f"{fn.__name__}:")
        fn()
    n_fail = sum(1 for _, ok, _ in checks if not ok)
    print(f"\n{len(checks) - n_fail}/{len(checks)} checks passed")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
