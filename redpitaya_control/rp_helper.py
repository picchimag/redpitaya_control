"""Persistent register helper on the Red Pitaya.

Every register access used to be its own remote shell running
/opt/redpitaya/bin/monitor: one process start per word. On Red Pitaya OS 2.x
that costs ~23 ms per access (monitor loads 11 shared libraries) plus ~45 ms
per login shell, so one logger drain + ack took ~0.5 s and a 5 kHz trigger
rate overflowed the FPGA buffers.

Instead, one small Python program runs on the board for the whole
connection. It maps the physical addresses it is asked for (/dev/mem,
uncached) and answers one-line commands over a single SSH channel, so an
access costs one network round trip (~1 ms) and a whole drain one round
trip plus the data.

    h = RemoteHelper(ssh); h.start()
    h.read(0x40004030); h.write(addr, value); h.rmw(addr, mask, value)
    h.snap(ctrl_addr, bit, lo_addr, hi_addr)       # latch + read the counter
    h.drain(...)                                   # one logger buffer, or None

Used by redpitaya_base when start_helper() was called; everything falls
back to the shell + monitor path otherwise.

Protocol (one line per command, integers decimal or 0x..):
    r A            -> "V <value>"
    R A N          -> "V <v0> <v1> ..."        N consecutive words
    w A V          -> "K"
    m A MASK V     -> "K"                      word = (word & ~MASK) | (V & MASK)
    s CTRL BIT LO HI -> "V <counter>"          set+clear BIT in CTRL, read LO, HI
    d ST CNT BRAM FLEN CDMA DDR -> "D <nbytes>" + raw bytes (0 = nothing ready)
    p              -> "K"
    q              -> exits
Errors come back as "E <message>"; a bus error kills the helper (EOF here).
"""

import time

# Runs on the board. Python 3.5-compatible (no f-strings): OS 1.x ships 3.5.
REMOTE_SCRIPT = r'''
import mmap, os, sys, time
fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
PAGE = 0x1000
words = {}      # page base -> (mmap, uint32 memoryview)
bulks = {}      # (base, size) -> mmap

def word_view(a):
    pb = a & ~(PAGE - 1)
    v = words.get(pb)
    if v is None:
        m = mmap.mmap(fd, PAGE, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=pb)
        v = (m, memoryview(m).cast("I"))
        words[pb] = v
    return v[1], (a - pb) >> 2

def rd(a):
    mv, i = word_view(a)
    return mv[i]

def wr(a, val):
    mv, i = word_view(a)
    mv[i] = val & 0xFFFFFFFF

def bulk(a, n):
    pb = a & ~(PAGE - 1)
    off = a - pb
    size = (off + n + PAGE - 1) & ~(PAGE - 1)
    m = bulks.get((pb, size))
    if m is None:
        m = mmap.mmap(fd, size, mmap.MAP_SHARED, mmap.PROT_READ, offset=pb)
        bulks[(pb, size)] = m
    return m[off:off + n]

def wait(a, mask, want, timeout, what):
    t_end = time.time() + timeout
    while True:
        v = rd(a)
        if (v & mask) == want:
            return v
        if time.time() > t_end:
            raise RuntimeError("%s timeout (0x%08x)" % (what, v))

def drain(st, cnt, bram, flen, c, d):
    s = rd(st)
    if not s & 1:
        return b""
    buf = (s >> 1) & 1
    n = rd(cnt) * 8
    if n == 0:
        return b""
    sa = bram + buf * flen * 8
    wr(c + 0x00, 4)                                  # CDMA soft reset ...
    wait(c + 0x00, 4, 0, 0.1, "CDMA reset")          # ... self-clears when done
    wr(c + 0x00, 0)
    wr(c + 0x18, sa)
    wr(c + 0x20, d)
    wr(c + 0x28, n)                                  # BTT starts the copy
    t_end = time.time() + 1.0
    while True:
        cs = rd(c + 0x04)
        if cs & 0x70:                                # DMA internal / slave / decode error
            raise RuntimeError("CDMA error 0x%08x" % cs)
        if cs & 0x2:
            break
        if time.time() > t_end:
            raise RuntimeError("CDMA timeout 0x%08x" % cs)
    return bulk(d, n)

out = sys.stdout.buffer
def reply(s):
    out.write(s.encode() + b"\n")
    out.flush()

for line in sys.stdin:
    p = line.split()
    if not p:
        continue
    try:
        a = [int(x, 0) for x in p[1:]]
        op = p[0]
        if op == "r":
            reply("V %d" % rd(a[0]))
        elif op == "R":
            reply("V " + " ".join(str(rd(a[0] + 4 * i)) for i in range(a[1])))
        elif op == "w":
            wr(a[0], a[1]); reply("K")
        elif op == "m":
            wr(a[0], (rd(a[0]) & ~a[1]) | (a[2] & a[1])); reply("K")
        elif op == "s":
            w0 = rd(a[0])
            wr(a[0], w0 | a[1]); wr(a[0], w0 & ~a[1])
            reply("V %d" % ((rd(a[3]) << 32) | rd(a[2])))
        elif op == "d":
            data = drain(*a)
            out.write(("D %d\n" % len(data)).encode()); out.write(data); out.flush()
        elif op == "p":
            reply("K")
        elif op == "q":
            break
        else:
            reply("E unknown command %r" % op)
    except Exception as exc:
        reply("E %r" % (exc,))
'''


class RemoteHelper:
    """Host side of the helper: one SSH channel, one command at a time."""

    def __init__(self, ssh, remote_path="/tmp/rp_helper.py", python="python3",
                 timeout=10.0):
        self.ssh = ssh
        self.remote_path = remote_path
        self.python = python
        self.timeout = timeout
        self.chan = None

    # ------------------------------------------------------------ lifecycle
    def start(self):
        sftp = self.ssh.open_sftp()
        with sftp.file(self.remote_path, "w") as f:
            f.write(REMOTE_SCRIPT)
        sftp.close()
        chan = self.ssh.get_transport().open_session()
        chan.settimeout(self.timeout)
        chan.exec_command(f"exec {self.python} -u {self.remote_path}")
        self.chan = chan
        self._in = chan.makefile("wb")
        self._out = chan.makefile("rb")
        t0 = time.perf_counter()
        self._cmd("p")                       # waits for python to come up
        self.startup_s = time.perf_counter() - t0
        return self

    def close(self):
        if self.chan is None:
            return
        try:
            self._in.write(b"q\n"); self._in.flush()
        except Exception:
            pass
        try:
            self.chan.close()
        finally:
            self.chan = None

    @property
    def alive(self):
        return self.chan is not None and not self.chan.closed

    # ------------------------------------------------------------- protocol
    def _send(self, line):
        if self.chan is None:
            raise EOFError("register helper is not running")
        self._in.write(line.encode() + b"\n")
        self._in.flush()

    def _line(self):
        s = self._out.readline()
        if not s:
            err = b""
            try:
                if self.chan.recv_stderr_ready():
                    err = self.chan.recv_stderr(4096)
            except Exception:
                pass
            self.chan = None
            raise EOFError("register helper exited"
                           + (f": {err.decode(errors='replace').strip()}" if err else
                              " (bus error on an unmapped address?)"))
        s = s.decode().rstrip("\n")
        if s.startswith("E "):
            raise RuntimeError(f"register helper: {s[2:]}")
        return s

    def _cmd(self, line):
        self._send(line)
        return self._line()

    # ------------------------------------------------------------- commands
    def read(self, addr):
        return int(self._cmd(f"r {int(addr)}").split()[1])

    def read_words(self, addr, count):
        return [int(x) for x in self._cmd(f"R {int(addr)} {int(count)}").split()[1:]]

    def write(self, addr, value):
        self._cmd(f"w {int(addr)} {int(value) & 0xFFFFFFFF}")

    def rmw(self, addr, mask, value):
        """word = (word & ~mask) | (value & mask), in one round trip."""
        self._cmd(f"m {int(addr)} {int(mask) & 0xFFFFFFFF} {int(value) & 0xFFFFFFFF}")

    def snap(self, ctrl_addr, bit, lo_addr, hi_addr):
        """Pulse BIT in the control word, then read the latched 64-bit value."""
        return int(self._cmd(f"s {int(ctrl_addr)} {int(bit)} {int(lo_addr)} {int(hi_addr)}").split()[1])

    def drain(self, status_addr, count_addr, bram_addr, frame_len, cdma_addr, ddr_addr):
        """CDMA one ready logger buffer to DDR and return its bytes (None if
        nothing is ready). Same steps as TrigLogger's shell drain."""
        self._send(f"d {int(status_addr)} {int(count_addr)} {int(bram_addr)} "
                   f"{int(frame_len)} {int(cdma_addr)} {int(ddr_addr)}")
        head = self._line()
        n = int(head.split()[1])
        if n == 0:
            return None
        data = bytearray()
        while len(data) < n:
            chunk = self._out.read(n - len(data))
            if not chunk:
                self.chan = None
                raise EOFError("register helper exited during a drain")
            data += chunk
        return bytes(data)
