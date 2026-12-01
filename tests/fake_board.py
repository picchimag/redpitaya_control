"""Run the REAL rp_trig_drain.py protocol loop against a simulated FPGA.

rp_trig_drain.Drain is the only part that touches /dev/mem, so swapping it for
a model of the ping-pong buffer exercises the real framing, the real command
dispatch and the real ack bookkeeping without a board. Used by
test_trig_logger_v2.py, which drives it over a pipe exactly as FastLink drives
the channel over ssh.

    python3 fake_board.py [--buffers N] [--count M] [--fail-at K] [--stuck-ack]
"""
import argparse
import base64
import json
import os
import sys

# Load the helper straight from its file, not through the package: on the
# board it runs on stdlib alone, with no paramiko and no numpy, and this test
# should fail if that ever stops being true.
import importlib.util
import os
_src = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                    "redpitaya_control", "rp_trig_drain.py")
_spec = importlib.util.spec_from_file_location("rp_trig_drain", _src)
rp_trig_drain = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(rp_trig_drain)

TS_MASK = (1 << 46) - 1


def record(ts, energy, direction):
    code = {0: 0, 1: 1, -1: 3}[direction]
    return ((energy & 0xFFFF) << 48) | (code << 46) | (ts & TS_MASK)


class FakeDrain:
    """A model of the FPGA side: `buffers` buffers of `count` records each.

    fail_at    raise on the Nth drain, to exercise the host's retry path
    stuck_ack  never clear the pending ack, so the same buffer is handed over
               again -- what a reconnect looks like to the host
    state      a file the buffer position is kept in, so a restart of this
               process behaves like the board does across an ssh reconnect:
               the un-acked buffer is still marked ready and gets handed over
               exactly once more. Without it a restart would re-serve the
               whole run, which no real board does.
    """

    def __init__(self, buffers=3, count=8, fail_at=None, stuck_ack=False,
                 state=None, reset_at=None):
        self.buffers = buffers
        self.count = count
        self.fail_at = fail_at
        self.stuck_ack = stuck_ack
        self.state = state
        self.reset_at = reset_at
        self.reported_reset = False
        self.served = 0
        self.failed = False
        if state and os.path.exists(state):
            saved = json.load(open(state))
            self.served = saved["served"]
            self.failed = saved.get("failed", False)
            self.reported_reset = saved.get("reported_reset", False)
        self.n_drain = 0
        self.n_ack = 0
        self.pending_ack = False
        self.events = 0
        self.dropped = 0
        self.skipped = 0

    def _save(self):
        if self.state:
            json.dump({"served": self.served, "failed": self.failed,
                       "reported_reset": self.reported_reset},
                      open(self.state, "w"))

    def ack(self):
        if self.pending_ack:
            self.n_ack += 1
            if not self.stuck_ack:
                self.served += 1
                self._save()
            self.pending_ack = False

    def drain(self):
        self.n_drain += 1
        if (self.fail_at is not None and self.n_drain == self.fail_at
                and not self.failed):
            self.failed = True
            self._save()
            raise RuntimeError("simulated CDMA error")
        self.ack()
        if self.served >= self.buffers:
            return None
        base = self.served * self.count
        out = b"".join(
            record(1000 + 10 * (base + i), 100 + i, (i % 3) - 1).to_bytes(8, "little")
            for i in range(self.count))
        self.pending_ack = True
        self.events = (self.served + 1) * self.count
        return out

    def counter(self):
        return 1000 + 10 * self.served * self.count

    def counters(self):
        return self.events, self.dropped, self.skipped

    def reg(self, name):
        return 0x21 if self.pending_ack else 0x20

    def reg_at(self, off):
        """The control word at offset 0; bit 0 is arm.

        With --reset-at N, arm reads 0 once after the Nth drain, which is what
        an s_axi_aresetn pulse looks like to the host: the bank is zeroed, so
        arm is gone even though the link is fine.
        """
        if off != 0:
            return 0
        if (self.reset_at is not None and self.n_drain >= self.reset_at
                and not self.reported_reset):
            self.reported_reset = True
            self._save()
            return 0
        return 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--buffers", type=int, default=3)
    ap.add_argument("--count", type=int, default=8)
    ap.add_argument("--fail-at", type=int, default=None)
    ap.add_argument("--stuck-ack", action="store_true")
    ap.add_argument("--state", default=None)
    ap.add_argument("--reset-at", type=int, default=None)
    a = ap.parse_args()

    fake = FakeDrain(a.buffers, a.count, a.fail_at, a.stuck_ack, a.state,
                     a.reset_at)
    rp_trig_drain.Drain = lambda cfg: fake
    # main() parses argv[1] as the base64'd register map; the fake ignores it
    sys.argv = [sys.argv[0], base64.b64encode(b"{}").decode()]
    return rp_trig_drain.main()


if __name__ == "__main__":
    sys.exit(main())
