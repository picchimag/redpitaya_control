"""File layouts for TrigLogger.run(): where records and tie-points go.

HourlyFiles   the original layout, output_dir/events_YYYYMMDD_HH.bin +
              tiepoints.csv. Files are appended to.

Either sink also writes clock_cal.json -- the clock calibration measured from
the trig_logger_clock_count markers -- if it is given a `cal` factory; see
trig_logger_clock_count.MarkerCal.

SegmentedRun  run / subrun / segment layout for long runs:

    <run_dir>/
        <base>_<subrun start>_s000/              a new subrun every subrun_s
            <base>_<subrun start>_s000_000.bin   a new segment every segment_s
            <base>_<subrun start>_s000_001.bin
            <base>_<subrun start>_s000_tiepoints.csv
            <base>_<subrun start>_s000_info.json
            <base>_<subrun start>_s000_clock_cal.json   with a `cal` factory
        <base>_<subrun start>_s001/
            ...

    A segment is written as <name>.bin.part and renamed to <name>.bin once it
    is closed and fsync'd, so a reader that only looks at *.bin never sees a
    file that is still growing. Subruns and segments are file bookkeeping
    only: the logger is armed once and its counter runs through the whole run,
    so nothing is lost at a boundary. Boundaries fall between buffer drains
    (within ~flush_ms of the nominal time), counted from the run start.

    The start times in the names are local time; the _sNNN index keeps the
    order unambiguous across a daylight-saving change.

    Exception: after the FPGA logic was reset under the run, TrigLogger.run
    (auto_recover) re-arms with a fresh counter and calls restart(). That
    closes the subrun early and opens the next index at once, with the new
    arm_unix_ns and a 'restart' entry in its _info.json; later subruns count
    from there. Each subrun's own arm_unix_ns is the one to decode it with.

A sink has start(arm_unix_ns), poll(), write(bytes), tie(host_ns, ctr, rtt_ns),
counters(dict) and close(); TrigLogger.run() calls them. SegmentedRun also
has restart(arm_unix_ns, why).

Reading: list_subruns(), list_segments(), read_segment(), read_tiepoints().
"""

import os, re, json, time
from datetime import datetime
import numpy as np

STAMP = "%Y%m%d_%H%M%S"
SUBRUN_RE  = re.compile(r"_s(\d+)$")
SEGMENT_RE = re.compile(r"_(\d+)\.bin(\.part)?$")
TIE_HEADER = "# host_unix_ns,fpga_counter_cycles,round_trip_ns\n"


def stamp(unix_s):
    """Local-time stamp used in run, subrun and file names."""
    return datetime.fromtimestamp(unix_s).strftime(STAMP)


def iso(unix_s):
    """Local time with its UTC offset, for the JSON files."""
    return datetime.fromtimestamp(unix_s).astimezone().isoformat(timespec="seconds")


def write_json_atomic(path, obj, retries=20):
    """Write JSON to path via a temporary file and a rename, so a reader
    never sees half a file. On Windows the rename fails while someone has
    the target open; retry briefly before giving up."""
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=2)
        f.flush()
        os.fsync(f.fileno())
    for i in range(retries):
        try:
            os.replace(tmp, path)
            return
        except PermissionError:
            if i == retries - 1:
                raise
            time.sleep(0.05)


def _fsync_write(f, data):
    f.write(data)
    f.flush()
    os.fsync(f.fileno())


# ------------------------------------------------------------------- writers
class HourlyFiles:
    """The original TrigLogger.run() layout: events_YYYYMMDD_HH.bin by host
    wall-clock hour plus tiepoints.csv, all appended to.

    cal   optional factory for a clock-calibration accumulator, e.g.
          lambda: trig_logger_clock_count.MarkerCal(flip_period_s=0.5).
          Every buffer is passed to it and its summary() written to
          clock_cal.json at each hour boundary and at close."""

    def __init__(self, output_dir, cal=None):
        self.output_dir = output_dir
        self.cur_key = None
        self.ef = None
        self.tf = None
        self.cal_factory = cal
        self.cal = None

    def start(self, arm_unix_ns):
        os.makedirs(self.output_dir, exist_ok=True)
        self.tf = open(os.path.join(self.output_dir, "tiepoints.csv"), 'a')
        if self.tf.tell() == 0:
            self.tf.write("# host_unix_ns,fpga_counter_cycles\n"); self.tf.flush()

        self.cal = self.cal_factory() if self.cal_factory else None

    def poll(self):
        pass

    def write(self, data):
        key = time.strftime("%Y%m%d_%H", time.localtime())
        if key != self.cur_key:
            if self.ef:
                self.ef.close()
                self._write_cal()        # keep it current across a long run
            self.ef = open(os.path.join(self.output_dir, f"events_{key}.bin"), 'ab')
            self.cur_key = key
        _fsync_write(self.ef, data)
        if self.cal is not None:
            self.cal.update(data)

    def _write_cal(self):
        if self.cal is None:
            return
        try:
            write_json_atomic(os.path.join(self.output_dir, "clock_cal.json"),
                              self.cal.summary())
        except Exception as exc:          # a derived file must not stop a run
            print(f"  ! could not write clock_cal.json: {exc!r}")

    def tie(self, host_ns, ctr, rtt_ns=None):
        _fsync_write(self.tf, f"{host_ns},{ctr}\n")

    def counters(self, c):
        pass

    def close(self):
        if self.ef: self.ef.close()
        if self.tf: self.tf.close()
        self._write_cal()


class SegmentedRun:
    """Run / subrun / segment layout (see the module docstring).

    run_dir     the run's folder; created if missing
    base        name stem, e.g. "fe57_bg"
    start_unix  run start (host time.time()); subrun k is named after
                start_unix + k * subrun_s
    segment_s   seconds per segment file
    subrun_s    seconds per subrun; a whole multiple of segment_s
    cal         optional factory for a clock-calibration accumulator (see
                HourlyFiles); one per subrun, its summary written to
                <subrun>_clock_cal.json at every segment and subrun close.
    on_event    optional callback(kind, info) with kind in "subrun_opened",
                "segment_closed", "subrun_closed", "segments_skipped".
                Called from the
                acquisition loop: keep it quick and off the device.
    """

    def __init__(self, run_dir, base, start_unix, segment_s, subrun_s,
                 on_event=None, clk_hz=None, cal=None):
        n = subrun_s / segment_s
        if segment_s <= 0 or n < 1 or abs(n - round(n)) > 1e-9:
            raise ValueError(f"subrun length ({subrun_s} s) must be a whole "
                             f"multiple of the segment length ({segment_s} s)")
        self.run_dir    = run_dir
        self.base       = base
        self.start_unix = float(start_unix)
        self.segment_s  = float(segment_s)
        self.subrun_s   = float(subrun_s)
        self.per_subrun = int(round(n))
        self.on_event   = on_event
        self.clk_hz     = clk_hz
        self.cal_factory = cal
        self.cal        = None

        self.arm_unix_ns = None
        # An epoch runs from start() or a restart(): segment g of the epoch
        # is subrun epoch_sub + g // per_subrun, named from epoch_unix.
        self.epoch_unix = self.start_unix
        self.epoch_sub  = 0
        self.restart_info = None  # why the current epoch began, None for start()
        self.g    = None          # segment index, counted from the epoch start
        self.sub  = None          # info dict of the open subrun
        self.seg  = None          # info dict of the open segment
        self.sf   = None          # open segment file
        self.tf   = None          # open tie-point file
        self.n_records = 0
        self.subruns   = []       # short summaries, one per subrun opened

    # names ----------------------------------------------------------------
    def subrun_start(self, j):
        return self.epoch_unix + (j - self.epoch_sub) * self.subrun_s

    def subrun_name(self, j):
        return f"{self.base}_{stamp(self.subrun_start(j))}_s{j:03d}"

    def segment_name(self, subrun_name, k):
        return f"{subrun_name}_{k:03d}"

    # sink interface -------------------------------------------------------
    def start(self, arm_unix_ns):
        self.arm_unix_ns = int(arm_unix_ns)
        self.t0 = time.monotonic()
        os.makedirs(self.run_dir, exist_ok=True)
        self._goto(0)

    def poll(self):
        g = int((time.monotonic() - self.t0) // self.segment_s)
        if g != self.g:
            self._goto(g)

    def write(self, data):
        _fsync_write(self.sf, data)
        if self.cal is not None:
            self.cal.update(data)
        n = len(data) // 8
        self.seg['n_records'] += n
        self.sub['n_records'] += n
        self.n_records += n

    def tie(self, host_ns, ctr, rtt_ns=-1):
        _fsync_write(self.tf, f"{host_ns},{ctr},{rtt_ns}\n")

    def counters(self, c):
        if self.sub is not None:
            if self.sub['counters_first'] is None:
                self.sub['counters_first'] = c
            self.sub['counters_last'] = c

    def restart(self, arm_unix_ns, why=None):
        """The logger was re-armed with a fresh counter: close the subrun now
        and open the next index with the new arm time."""
        j = self.sub['index'] + 1 if self.sub is not None else self.epoch_sub
        self.close()
        self.arm_unix_ns  = int(arm_unix_ns)
        self.epoch_unix   = time.time()
        self.epoch_sub    = j
        self.restart_info = why
        self.t0 = time.monotonic()
        self.g  = None
        self._goto(0)

    def close(self):
        try:
            self._close_segment()
        finally:
            self._close_subrun()

    # internals ------------------------------------------------------------
    def _goto(self, g):
        # A stall longer than a segment (e.g. reconnecting) skips indices.
        # Nothing is lost -- the records wait in the FPGA buffer and land in
        # the next segment -- but the gap is recorded so it isn't mistaken
        # for missing data.
        skipped = list(range(self.g + 1, g)) if self.g is not None else []
        per = self.per_subrun
        j, k = divmod(g, per)
        j += self.epoch_sub
        sub_of = lambda s: self.epoch_sub + s // per
        self._close_segment()
        if self.sub is not None:
            self.sub['skipped_segments'] += [s % per for s in skipped if sub_of(s) == self.sub['index']]
        if self.sub is None or self.sub['index'] != j:
            self._close_subrun()
            self._open_subrun(j)
            self.sub['skipped_segments'] += [s % per for s in skipped if sub_of(s) == j]
        self._open_segment(k)
        self.g = g
        if skipped:
            self._emit("segments_skipped", {'global_indices': skipped})

    def _sub_path(self, suffix):
        return os.path.join(self.sub_dir, self.sub['name'] + suffix)

    def _save_sub(self):
        write_json_atomic(self._sub_path("_info.json"), self.sub)

    def _write_cal(self):
        if self.cal is None or self.sub is None:
            return
        try:
            write_json_atomic(self._sub_path("_clock_cal.json"),
                              self.cal.summary())
        except Exception as exc:          # a derived file must not stop a run
            print(f"  ! could not write the clock_cal.json of "
                  f"{self.sub['name']}: {exc!r}")

    def _emit(self, kind, info):
        if self.on_event:
            self.on_event(kind, info)

    def _open_subrun(self, j):
        name = self.subrun_name(j)
        self.sub_dir = os.path.join(self.run_dir, name)
        os.makedirs(self.sub_dir, exist_ok=True)
        start = self.subrun_start(j)
        restart = self.restart_info if j == self.epoch_sub else None
        self.sub = {
            'name':           name,
            'index':          j,
            'complete':       False,
            'start_unix':     start,
            'start_local':    iso(start),
            'opened_unix_ns': time.time_ns(),
            'closed_unix_ns': None,
            'arm_unix_ns':    self.arm_unix_ns,
            'clk_hz':         self.clk_hz,
            'segment_s':      self.segment_s,
            'subrun_s':       self.subrun_s,
            'n_records':      0,
            'segments':       [],
            'skipped_segments': [],
            'counters_first': None,
            'counters_last':  None,
        }
        if restart is not None:
            self.sub['restart'] = restart     # re-armed after an FPGA reset: see the module doc
        self.tf = open(self._sub_path("_tiepoints.csv"), 'x')
        self.tf.write(TIE_HEADER); self.tf.flush()
        self._save_sub()
        self.subruns.append({'name': name, 'index': j, 'complete': False,
                             'n_records': 0, 'n_segments': 0})
        self._emit("subrun_opened", self.sub)

    def _close_subrun(self):
        if self.sub is None:
            return
        try:
            if self.tf:
                self.tf.close()
                self.tf = None
        finally:
            self.sub['complete'] = True
            self.sub['closed_unix_ns'] = time.time_ns()
            self._save_sub()
            self.subruns[-1].update(complete=True, n_records=self.sub['n_records'],
                                    n_segments=len(self.sub['segments']))
            info, self.sub = self.sub, None
            self._emit("subrun_closed", info)

    def _open_segment(self, k):
        name = self.segment_name(self.sub['name'], k)
        self.seg_path = os.path.join(self.sub_dir, name + ".bin")
        self.sf = open(self.seg_path + ".part", 'xb')
        self.seg = {'name': name + ".bin", 'index': k, 'n_records': 0,
                    'opened_unix_ns': time.time_ns(), 'closed_unix_ns': None}

    def _close_segment(self):
        if self.sf is None:
            return
        self.sf.flush()
        os.fsync(self.sf.fileno())
        self.sf.close()
        self.sf = None
        os.replace(self.seg_path + ".part", self.seg_path)
        self.seg['closed_unix_ns'] = time.time_ns()
        self.sub['segments'].append(self.seg)
        self._save_sub()
        self.subruns[-1].update(n_records=self.sub['n_records'],
                                n_segments=len(self.sub['segments']))
        info, self.seg = dict(self.seg, subrun=self.sub['name'], path=self.seg_path), None
        self._emit("segment_closed", info)


# ------------------------------------------------------------------- readers
def list_subruns(run_dir):
    """Subrun folders of a SegmentedRun, in index order: [(index, path)]."""
    out = []
    for name in os.listdir(run_dir):
        p = os.path.join(run_dir, name)
        m = SUBRUN_RE.search(name)
        if m and os.path.isdir(p):
            out.append((int(m.group(1)), p))
    return sorted(out)


def list_segments(subrun_dir, include_open=True):
    """Segment files of one subrun, in index order: [(index, path, is_open)].
    is_open marks a .bin.part (still being written, or left by a crash)."""
    out = []
    for name in os.listdir(subrun_dir):
        m = SEGMENT_RE.search(name)
        if m and (include_open or not m.group(2)):
            out.append((int(m.group(1)), os.path.join(subrun_dir, name), bool(m.group(2))))
    return sorted(out)


def read_segment(path):
    """Raw uint64 records of one segment. A trailing partial record (a .part
    file caught mid-write) is dropped."""
    with open(path, 'rb') as f:
        b = f.read()
    n = len(b) // 8
    return np.frombuffer(b[:n * 8], dtype='<u8')


def read_tiepoints(path):
    """Tie-points as an int64 array of shape (n, 3): host_unix_ns,
    fpga_counter_cycles, round_trip_ns (-1 if the file has no third column)."""
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split(',')
            if len(parts) < 2:
                continue
            try:
                rows.append([int(parts[0]), int(parts[1]),
                             int(parts[2]) if len(parts) > 2 else -1])
            except ValueError:
                continue          # a line cut short by a crash
    return np.array(rows, dtype=np.int64).reshape(-1, 3)
