#!/usr/bin/env python3
"""Remote drain helper for trig_logger. Runs ON THE RED PITAYA.

trig_logger_v2.FastLink ships this file to /tmp and starts it as one
long-lived process over ONE ssh channel:

    python3 -u rp_trig_drain.py <base64 of a json map>

The v1 driver spent three ssh channels and about a dozen process spawns per
32 kB buffer, which capped the sustained event rate at a few tens of ke/s and
made the run fragile. Here the channel and the process are opened once for the
whole run, so a buffer costs one round trip and no forks at all.

Protocol: one command line in on stdin, one framed reply out on stdout.

    D   ack the buffer handed over last, then drain the next one
          -> "RDY <nbytes>\\n" followed by nbytes of raw little-endian records
          -> "NONE\\n"                    nothing ready
    A   ack the buffer handed over last   -> "OK\\n"
    T   snap and read the event counter   -> "TIE <counter>\\n"
    C   read the counters                 -> "CNT <events> <dropped> <skipped>\\n"
    S   read the status word              -> "STA <word>\\n"
    P   ping                              -> "PONG\\n"
    Q   quit                              -> "BYE\\n"

Anything that goes wrong -> "ERR <text>\\n", and the host decides whether to
retry or reconnect. Nothing is ever written to stderr: the host does not drain
stderr in the fast path, so a write there would eventually fill the ssh window
and wedge this process. That is also why every reply is a single frame -- the
host always knows exactly how many bytes to read.

Register access matches what is known to work on this board:

  * control/status registers and the CDMA go through mmap(), the way
    /opt/redpitaya/bin/monitor does it, so they are an uncached device mapping.
  * the DDR landing buffer is read with pread(), the way `dd if=/dev/mem` does
    it, so the cache behaviour of the v1 drain path is unchanged.

The address map, the register offsets and the frame length all come from the
host as base64'd JSON, derived from config/trig_logger.json -- there is no
second copy of the register map here to drift out of step with the RTL, and no
shell quoting to get wrong.
"""

import base64
import json
import mmap
import os
import struct
import sys
import time

# CDMA (AXI Central DMA) register offsets, from the Xilinx datasheet.
CDMA_CR, CDMA_SR, CDMA_SA, CDMA_DA, CDMA_BTT = 0x00, 0x04, 0x18, 0x20, 0x28
CDMA_SR_IDLE = 0x02
CDMA_SR_ERR = 0x40 | 0x20 | 0x10      # DMA decode / slave / internal error
CDMA_CR_RESET = 0x04

PAGE = 0x1000


class Window:
    """One mmap'd page-aligned window on /dev/mem, addressed by byte offset."""

    def __init__(self, fd, base, length=PAGE):
        start = base & ~(PAGE - 1)
        self.skew = base - start
        span = ((self.skew + length + PAGE - 1) // PAGE) * PAGE
        self.m = mmap.mmap(fd, span, mmap.MAP_SHARED,
                           mmap.PROT_READ | mmap.PROT_WRITE, offset=start)

    def rd(self, off):
        return struct.unpack_from("<I", self.m, self.skew + off)[0]

    def wr(self, off, val):
        struct.pack_into("<I", self.m, self.skew + off, val & 0xFFFFFFFF)


class Drain:
    def __init__(self, cfg):
        self.cfg = cfg
        self.ddr = cfg["ddr_addr"]
        self.bram = cfg["bram_addr"]
        self.frame_bytes = cfg["frame_len"] * 8
        self.reg_off = cfg["reg_off"]          # name -> byte offset in the bank
        self.bits = cfg["bits"]                # name -> bit position in control
        self.cdma_timeout_s = cfg.get("cdma_timeout_s", 0.5)

        # O_SYNC so the mmap'd register windows are uncached device memory.
        self.fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        self.regs = Window(self.fd, cfg["reg_base"], cfg["reg_span"])
        self.cdma = Window(self.fd, cfg["cdma_addr"])
        self.pending_ack = False

    # --- registers ----------------------------------------------------------
    def reg(self, name):
        return self.regs.rd(self.reg_off[name])

    def reg_at(self, off):
        """One register by byte offset in the bank, bounds-checked.

        The host uses this to read the control word back: arm is cleared by an
        s_axi_aresetn pulse, so a 0 there means the FPGA logic was reset under
        us even though the bitstream is still loaded.
        """
        if off < 0 or off % 4 or off + 4 > self.cfg["reg_span"]:
            raise RuntimeError("register offset %d out of range" % off)
        return self.regs.rd(off)

    def ctrl_pulse(self, name):
        """Read-modify-write a 0->1->0 pulse on one control bit.

        Read-modify-write rather than a literal value, so this cannot disturb
        arm or any control bit added later.
        """
        off = self.reg_off["control"]
        bit = 1 << self.bits[name]
        w = self.regs.rd(off)
        self.regs.wr(off, w | bit)
        self.regs.wr(off, w & ~bit)

    def counter(self):
        self.ctrl_pulse("snap")
        lo = self.reg("ts_snap_lo")
        hi = self.reg("ts_snap_hi") & ((1 << self.cfg["ts_hi_bits"]) - 1)
        return (hi << 32) | lo

    # --- commands -----------------------------------------------------------
    def ack(self):
        if self.pending_ack:
            self.ctrl_pulse("ack")
            self.pending_ack = False

    def drain(self):
        """Returns the records of one ready buffer, or None. Acks first.

        The ack of the previous buffer happens here rather than in its own
        round trip, which is what makes a buffer cost one round trip instead
        of three. The host only sends D once the previous buffer is on disk,
        so a buffer is still never acked before it is safe.
        """
        self.ack()
        status = self.reg("status")
        if not (status & (1 << self.bits["ready"])):
            return None
        buf = (status >> self.bits["ready_buf"]) & 1
        count = self.reg("ready_count") & ((1 << self.cfg["count_bits"]) - 1)
        if count == 0:
            # A flush published an empty buffer. Ack it and report nothing,
            # rather than setting up a zero-length CDMA transfer.
            self.ctrl_pulse("ack")
            return None

        nbytes = count * 8
        src = self.bram + buf * self.frame_bytes
        self.cdma.wr(CDMA_SA, src)
        self.cdma.wr(CDMA_DA, self.ddr)
        self.cdma.wr(CDMA_BTT, nbytes)        # writing BTT starts the transfer

        deadline = time.time() + self.cdma_timeout_s
        while True:
            sr = self.cdma.rd(CDMA_SR)
            if sr & CDMA_SR_ERR:
                self.reset_cdma()
                raise RuntimeError("CDMA error, status 0x%08x" % sr)
            if sr & CDMA_SR_IDLE:
                break
            if time.time() > deadline:
                self.reset_cdma()
                raise RuntimeError("CDMA timeout, status 0x%08x" % sr)

        data = os.pread(self.fd, nbytes, self.ddr)
        if len(data) != nbytes:
            raise RuntimeError("short read from DDR: %d of %d bytes"
                               % (len(data), nbytes))
        self.pending_ack = True
        return data

    def reset_cdma(self):
        self.cdma.wr(CDMA_CR, CDMA_CR_RESET)
        self.cdma.wr(CDMA_CR, 0)

    def counters(self):
        events = ((self.reg("events_hi") & ((1 << self.cfg["ts_hi_bits"]) - 1)) << 32) \
            | self.reg("events_lo")
        return events, self.reg("dropped"), self.reg("skipped")


def main():
    out = sys.stdout.buffer
    try:
        d = Drain(json.loads(base64.b64decode(sys.argv[1])))
    except Exception as exc:
        out.write(b"ERR open: %s\n" % str(exc).encode())
        out.flush()
        return 1

    out.write(b"HELLO 1\n")
    out.flush()

    for line in sys.stdin:
        cmd = line.strip()
        if not cmd:
            continue
        try:
            if cmd == "D":
                data = d.drain()
                if data is None:
                    out.write(b"NONE\n")
                else:
                    out.write(b"RDY %d\n" % len(data))
                    out.write(data)
            elif cmd == "A":
                d.ack()
                out.write(b"OK\n")
            elif cmd == "T":
                out.write(b"TIE %d\n" % d.counter())
            elif cmd == "C":
                out.write(b"CNT %d %d %d\n" % d.counters())
            elif cmd == "S":
                out.write(b"STA %d\n" % d.reg("status"))
            elif cmd.startswith("R "):
                out.write(b"REG %d\n" % d.reg_at(int(cmd[2:])))
            elif cmd == "P":
                out.write(b"PONG\n")
            elif cmd == "Q":
                out.write(b"BYE\n")
                out.flush()
                return 0
            else:
                out.write(b"ERR unknown command %s\n" % cmd.encode())
        except Exception as exc:
            out.write(b"ERR %s\n" % str(exc).encode())
        out.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
