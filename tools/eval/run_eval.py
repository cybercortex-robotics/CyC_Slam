#!/usr/bin/env python3
# Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
# Author: Sorin Mihai Grigorescu
"""
Runs ThreadSLAM and the baseline SLAM filters on the converted evaluation sequences, one run at a time.

A method is a datablock of etc/datablocks with one active SLAM filter, named after the datablock's file (orbslam3.conf:
orbslam3), except where METHOD_KEYS renames it (thread_slam.conf: ThreadSlam).
For each (method, sequence) pair, the method's datablock is copied with the sequence's paths
(sequence.json -> cyc_conf) and per-sequence output files, then replayed with `App_CycCore --no-viz`.
The core exits by itself at the end of the replay. Sequences without IMU (TUM RGB-D) run the rgbd modes,
with the Imu filter off; the methods that need an IMU (OpenVINS, VINS-RGBD, OKVIS2) are skipped on them.

Outputs, in <out>/<dataset>/ (default <out>: logs/eval):
    <method>_trajectory_<sequence>.txt        TUM trajectory, as published by the filter
    <method>_timing_<sequence>.csv            per-frame tracking time
    orbslam3_final_trajectory_<sequence>.txt  ORB-SLAM3 after all its optimizations
    okvis2_final_trajectory_<sequence>.txt    OKVIS2 after its last loop-closure optimization
    confs/<method>_<sequence>.conf            the conf that was run
    logs/<method>_<sequence>.log              core log (Core.LogFile)
    logs/<method>_<sequence>.console.txt      first and last lines of the console output
    logs/<method>_<sequence>.crash.txt        after a crash (SIGSEGV, SIGABRT, ...): gdb backtrace of every thread, from the
                                              core dump apport wrote to /var/lib/apport/coredump (it keeps the last 5)
    runs/<method>_<sequence>.json             status, exit code, wall time, poses, tracking time
<out>/runs.csv                                latest result of every run (rebuilt from runs/*.json)

A run with a runs/*.json is skipped next time (resume after an interruption): --retry-failed reruns the
ones that did not end "ok", --force reruns everything selected.

Run it with the CyberCortex.AI venv (needs libconf):
    source /home/sorin/dev/src/CyberCortex.AI/venv/bin/activate
    python tools/eval/run_eval.py                                # lists the datasets
    python tools/eval/run_eval.py vcu_rvi --dry-run              # plan + confs, nothing is run
    python tools/eval/run_eval.py vcu_rvi                        # every method on every VCU-RVI sequence
    python tools/eval/run_eval.py tum_rgbd rover                 # several datasets
    python tools/eval/run_eval.py all                            # every dataset
    python tools/eval/run_eval.py vcu_rvi --methods ThreadSlam,orbslam3 --seqs 'lab-simple*'
"""

import argparse
import collections
import csv
import fnmatch
import io
import json
import os
import re
import resource
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath

try:
    import libconf
except ImportError:
    sys.exit("libconf not found: run with the venv, e.g. /home/sorin/dev/src/CyberCortex.AI/venv/bin/python " + " ".join(sys.argv))

REPO = Path(__file__).resolve().parents[2]
DEFAULT_DATA = Path("/home/sorin/data/evaluation/cyc")

CAMERA_TYPE = "CyC_RGBDCAMERA_FILTER_TYPE"
IMU_TYPE = "CyC_IMU_FILTER_TYPE"
VIZ_TYPE_PREFIX = "CyC_VIZ_"                                    # visualization filters: always off (runs use --no-viz)
SLAM_TYPE_RE = re.compile(r"^CyC_(VISUAL|THREAD)_SLAM\w*_FILTER_TYPE$")
METHOD_KEYS = {"thread_slam": "ThreadSlam"}                     # datablock file stem -> method key, where they differ
IMU_ONLY_SLAM_TYPES = {"CyC_VISUAL_SLAM_OPENVINS_FILTER_TYPE", "CyC_VISUAL_SLAM_VINSRGBD_FILTER_TYPE",
                       "CyC_VISUAL_SLAM_OKVIS2_FILTER_TYPE"}
NO_IMU_SLAM_TYPE = {"rgbd_imu": "rgbd", "mono_imu": "mono"}    # slam_type for a sequence without IMU
OUTPUT_PARAMS = ("trajectory", "timing", "final_trajectory")    # per-run files, renamed <stem>_<sequence><ext>
DEFAULT_OUTPUTS = {"trajectory": "{method}_trajectory.txt",    # added to the run's conf when the template has none
                   "timing": "{method}_timing.csv"}            # (e.g. commented out); every SLAM filter writes them

# Set by the VS Code snap in its terminals: GTK/GIO then load the snap's modules, which pull in the snap's libpthread
# ("symbol lookup error: /snap/core20/.../libpthread.so.0: undefined symbol: __libc_pthread_init")
SNAP_ENV_VARS = ("GTK_PATH", "GTK_EXE_PREFIX", "GTK_IM_MODULE_FILE", "GDK_PIXBUF_MODULE_FILE", "GDK_PIXBUF_MODULEDIR",
                 "GIO_MODULE_DIR", "GSETTINGS_SCHEMA_DIR", "LOCPATH")
SNAP_ORIG_SUFFIX = "_VSCODE_SNAP_ORIG"

ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")
CONSOLE_HEAD, CONSOLE_TAIL = 200, 300                           # console lines kept per run
RUN_OVERHEAD_S = 20                                             # start-up + shutdown, for the time estimate
PROGRESS_PERIOD_S = 1.0                                         # live "time left" refresh, on a terminal
CLEAR_EOL = "\x1b[K"

# Crashes. apport (kernel.core_pattern) writes the core of an unpackaged program, as App_CycCore, to CORE_DIR when the
# core size limit is not 0: core.<exe>.<uid>.<boot id>.<pid>.<start time>, readable by the user, the last 5 kept
CORE_DIR = Path("/var/lib/apport/coredump")
CORE_SIGNALS = {signal.SIGSEGV, signal.SIGABRT, signal.SIGBUS, signal.SIGFPE, signal.SIGILL, signal.SIGTRAP,
                signal.SIGSYS, signal.SIGQUIT}
CORE_WAIT_S = 10.0                                              # for the core to appear (the kernel waits for apport
                                                                # when kernel.core_pipe_limit > 0)
GDB_TIMEOUT_S = 300.0
CRASH_CONSOLE_LINES = 40                                        # last console lines in the crash report


# ------------------------------------------------------------------------------------------------ conf helpers
def load_conf(path):
    with io.open(path, encoding="utf-8") as f:
        return libconf.load(f)


def find_params(flt, name):
    return [p for p in flt.get("Parameters", ()) if p.get("name") == name]


def get_param(flt, name, default=None):
    found = find_params(flt, name)
    return found[0]["value"] if found else default


def set_param(flt, name, value, required=True):
    found = find_params(flt, name)
    if not found and required:
        raise ValueError(f"parameter '{name}' not found")
    for p in found:
        p["value"] = str(value)
    return bool(found)


def add_param(flt, name, value):
    """Sets the parameter, appending it when the filter does not have it."""
    if not set_param(flt, name, value, required=False):
        flt["Parameters"] = tuple(flt.get("Parameters", ())) + ({"name": name, "value": str(value)},)


def deactivate(filters, keys):
    """Turns the filters off, and removes them from the inputs of the active ones (the config check refuses an
    inactive input source)."""
    ids = {filters[k]["ID"] for k in keys}
    for k in keys:
        filters[k]["Active"] = False
    for f in filters.values():
        if f.get("Active", False) and "InputSources" in f:
            f["InputSources"] = tuple(s for s in f["InputSources"] if s.get("FilterID") not in ids)


def child_env():
    """Environment for the core: this one, without what the VS Code snap adds to its terminals."""
    env = dict(os.environ)
    for k in SNAP_ENV_VARS:
        if "/snap/" in env.get(k, ""):
            del env[k]
    for k in [k for k in env if k.endswith(SNAP_ORIG_SUFFIX)]:
        orig = env.pop(k)
        base = k[:-len(SNAP_ORIG_SUFFIX)]
        if orig:
            env[base] = orig
        else:
            env.pop(base, None)
    return env


def conf_path_value(path, base):
    """Path as written in a conf: relative to the core's BasePath when inside it, absolute otherwise."""
    path = Path(path).resolve()
    try:
        return str(path.relative_to(base))
    except ValueError:
        return str(path)


# ------------------------------------------------------------------------------------------------ discovery
@dataclass
class Method:
    name: str
    conf_path: Path
    slam_filter: str
    slam_type: str
    needs_imu: bool
    outputs: dict           # param -> template value, for OUTPUT_PARAMS present in the conf, plus DEFAULT_OUTPUTS


@dataclass
class Sequence:
    dataset: str
    name: str
    dir: Path
    meta: dict
    has_imu: bool
    duration_s: float
    imu_rate: float = None


def discover_methods(conf_dir):
    methods, problems = {}, {}
    for path in sorted(conf_dir.glob("*.conf")):
        name = METHOD_KEYS.get(path.stem, path.stem)
        try:
            cfg = load_conf(path)
        except Exception as e:
            problems[name] = f"cannot parse {path.name}: {e}"
            continue
        slam = [(k, f) for k, f in cfg["Filters"].items() if f.get("Active", False) and SLAM_TYPE_RE.match(f.get("Type", ""))]
        if len(slam) != 1:
            problems[name] = f"{path.name} has {len(slam)} active SLAM filters (needs exactly 1)"
            continue
        key, flt = slam[0]
        outputs = {p: get_param(flt, p) for p in OUTPUT_PARAMS if get_param(flt, p)}
        for p, template in DEFAULT_OUTPUTS.items():
            outputs.setdefault(p, template.format(method=name))
        methods[name] = Method(name, path, key, flt["Type"], flt["Type"] in IMU_ONLY_SLAM_TYPES, outputs)
    return methods, problems


def discover_sequences(data_root):
    seqs = []
    for sj in sorted(data_root.glob("*/*/sequence.json")):
        d = sj.parent
        if d.name.endswith(".partial"):     # cyc_convert.py still writing it
            continue
        meta = json.loads(sj.read_text())
        cyc = meta.get("cyc_conf", {})
        has_imu = (d / "datastream_8").is_dir()
        rate = cyc.get("baselines.imu_rate", meta.get("imu_rate_hz")) if has_imu else None
        seqs.append(Sequence(d.parent.name, d.name, d, meta, has_imu, float(meta.get("duration_s", 0.0)), rate))
    return seqs


# ------------------------------------------------------------------------------------------------ one run
@dataclass
class Run:
    method: Method
    seq: Sequence
    out_dir: Path
    files: dict = field(default_factory=dict)   # param -> output path

    @property
    def tag(self):
        return f"{self.method.name}_{self.seq.name}"

    @property
    def conf(self):
        return self.out_dir / "confs" / f"{self.tag}.conf"

    @property
    def log(self):
        return self.out_dir / "logs" / f"{self.tag}.log"

    @property
    def console(self):
        return self.out_dir / "logs" / f"{self.tag}.console.txt"

    @property
    def crash(self):
        return self.out_dir / "logs" / f"{self.tag}.crash.txt"

    @property
    def status_file(self):
        return self.out_dir / "runs" / f"{self.tag}.json"


def make_run(method, seq, out_root):
    run = Run(method, seq, out_root / seq.dataset)
    for param, template in method.outputs.items():
        p = PurePosixPath(template)
        run.files[param] = run.out_dir / f"{p.stem}_{seq.name}{p.suffix}"
    return run


def build_conf(run, app_dir):
    """The method's conf, set up for the run's sequence. Returns the conf text."""
    m, seq = run.method, run.seq
    cfg = load_conf(m.conf_path)
    core = cfg["Core"]
    base = (app_dir / core.get("BasePath", ".")).resolve()
    template_db = str(core.get("ReplayDB", "")).rstrip("/")

    core["ReplayDB"] = str(seq.dir) + "/"
    core["LogFile"] = conf_path_value(run.log, base)
    core["StartupFiltersView"] = []

    filters = cfg["Filters"]
    deactivate(filters, [k for k, f in filters.items() if f.get("Active", False) and str(f.get("Type", "")).startswith(VIZ_TYPE_PREFIX)])
    active = {k: f for k, f in filters.items() if f.get("Active", False)}

    cams = [f for f in active.values() if f.get("Type") == CAMERA_TYPE]
    if len(cams) != 1:
        raise ValueError(f"{m.conf_path.name}: {len(cams)} active camera filters (needs exactly 1)")
    set_param(cams[0], "CalibrationFile", seq.dir / "datastream_1" / "calibration.cal")

    imus = {k: f for k, f in active.items() if f.get("Type") == IMU_TYPE}
    if seq.has_imu:
        for f in imus.values():
            set_param(f, "calibration", seq.dir / "datastream_8" / "calibration.cal")
    else:
        deactivate(filters, list(imus))     # no IMU datastream

    slam = filters[m.slam_filter]
    for param, path in run.files.items():
        add_param(slam, param, conf_path_value(path, base))
    if seq.imu_rate:
        set_param(slam, "imu_rate", int(round(float(seq.imu_rate))), required=False)
    if not seq.has_imu:
        st = get_param(slam, "slam_type")
        if st in NO_IMU_SLAM_TYPE:
            set_param(slam, "slam_type", NO_IMU_SLAM_TYPE[st])

    # Every path of the template's sequence must have been replaced (inactive filters are not loaded by the core)
    if template_db and Path(template_db).resolve() != seq.dir.resolve():
        loaded = libconf.dumps({"Core": core, "Filters": {k: f for k, f in filters.items() if f.get("Active", False)}})
        if re.search(re.escape(template_db) + r'(?=[/"])', loaded):    # whole name: freiburg1_desk is not in .../freiburg1_desk2
            raise ValueError(f"{m.conf_path.name}: a path of {template_db} is left in the conf")
    return libconf.dumps(cfg)


def read_results(run):
    """Poses in the trajectory file and tracking-time statistics of the timing file."""
    res = {"poses": 0, "frames": 0, "frames_with_pose": 0, "track_ms_mean": None, "track_ms_max": None}
    traj = run.files.get("trajectory")
    if traj and traj.exists():
        with open(traj) as f:
            res["poses"] = sum(1 for line in f if line.strip() and not line.startswith("#"))
    timing = run.files.get("timing")
    if timing and timing.exists():
        ms = []
        with open(timing, newline="") as f:
            for row in csv.DictReader(f):
                try:
                    ms.append(float(row["track_ms"]))
                    res["frames_with_pose"] += row.get("pose_valid", "0").strip() == "1"
                except (KeyError, ValueError):
                    pass
        res["frames"] = len(ms)
        if ms:
            res["track_ms_mean"] = round(sum(ms) / len(ms), 3)
            res["track_ms_max"] = round(max(ms), 3)
    final = run.files.get("final_trajectory")
    if final and final.exists():
        with open(final) as f:
            res["final_poses"] = sum(1 for line in f if line.strip() and not line.startswith("#"))
    return res


def exit_reason(log_path):
    """How the core ended, from its log (best effort)."""
    try:
        text = log_path.read_text(errors="replace")
    except OSError:
        return ""
    if "Filters idle after the replay" in text:
        return "replay_end"
    if "Filters still active" in text:
        return "replay_end_drain_cap"
    return ""


def enable_core_dumps():
    """Raises this process's core size limit to the hard one: the cores started from here inherit it, so apport writes
    their core dumps. Returns False when the hard limit is 0 (no core dumps possible)."""
    soft, hard = resource.getrlimit(resource.RLIMIT_CORE)
    if soft != hard:
        resource.setrlimit(resource.RLIMIT_CORE, (hard, hard))
    return hard != 0


def find_core(pid):
    """The core dump apport wrote for this pid (this boot, this user), or None. Waits up to CORE_WAIT_S for it to
    appear and stop growing."""
    try:
        boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    except OSError:
        return None
    key = f".{os.getuid()}.{boot_id}.{pid}."
    deadline = time.monotonic() + CORE_WAIT_S
    size = -1
    while True:
        try:
            found = [p for p in CORE_DIR.glob("core.*") if key in p.name]
        except OSError:
            found = []
        if found:
            core = found[0]
            new_size = core.stat().st_size
            if new_size == size:
                return core
            size = new_size
        if time.monotonic() >= deadline:
            return found[0] if found else None
        time.sleep(0.5)


def write_crash_report(run, app, pid, sig, console_tail):
    """run.crash: the signal, the last console lines and a gdb backtrace of every thread from the core dump.
    Returns the core's path, or None when there is none."""
    lines = [f"{run.tag}: {sig.name}, pid {pid}", f"executable: {app}"]
    core = find_core(pid)
    if core is None:
        lines.append(f"core: none in {CORE_DIR} (core size limit 0, or apport did not write it: see /var/log/apport.log)")
    else:
        lines.append(f"core: {core}")
        lines.append(f"      matches this build only: open it before rebuilding, e.g. gdb {app} {core}")
    lines += ["", "=== last console lines ==="] + list(console_tail)[-CRASH_CONSOLE_LINES:]

    if core is not None:
        # cwd as the core's: filters loaded by a relative path are found again
        cmd = ["gdb", "-batch", "-nx", "-iex", "set debuginfod enabled off", "-ex", "set pagination off",
               "-ex", "echo \\n=== crashing thread ===\\n", "-ex", "bt",
               "-ex", "echo \\n=== all threads ===\\n", "-ex", "thread apply all bt",
               str(app), str(core)]
        try:
            out = subprocess.run(cmd, cwd=app.parent, env=child_env(), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, timeout=GDB_TIMEOUT_S).stdout.decode(errors="replace")
        except FileNotFoundError:
            out = "gdb not found"
        except subprocess.TimeoutExpired:
            out = f"gdb did not finish in {GDB_TIMEOUT_S:.0f} s"
        lines += ["", "=== gdb ===", out]

    run.crash.write_text("\n".join(lines) + "\n")
    return core


def execute(run, args, app, progress=None):
    """Runs the core on the run's conf. Returns (status, exit code, wall time [s]). progress(text), if given, is
    called every PROGRESS_PERIOD_S with the time left."""
    # No stale output from an earlier run. The output files are created empty: the core's config check refuses a
    # parameter path that does not exist (CConfigCheck::check_filter_parameters), and the filters truncate them
    for path in run.files.values():
        path.write_text("")
    for path in (run.log, run.crash):
        if path.exists():
            path.unlink()

    cmd = [str(app), "--no-viz", str(run.conf)]
    if args.cpus:
        cmd = ["taskset", "-c", args.cpus] + cmd
    timeout_s = run.seq.duration_s * args.timeout_factor + args.timeout_margin

    head, tail = [], collections.deque(maxlen=CONSOLE_TAIL)
    t0 = time.monotonic()
    # Own session: a Ctrl-C in the terminal reaches this script only, which then stops the core cleanly
    proc = subprocess.Popen(cmd, cwd=app.parent, env=child_env(), stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, start_new_session=True)

    def reader():
        for raw in proc.stdout:
            line = ANSI_RE.sub("", raw.decode(errors="replace")).rstrip()
            if not line:
                continue
            (head if len(head) < CONSOLE_HEAD else tail).append(line)
    thread = threading.Thread(target=reader, daemon=True)
    thread.start()

    def stop(reason):
        proc.send_signal(signal.SIGINT)     # same path as ESC: filters disabled, files closed
        try:
            proc.wait(timeout=args.shutdown_grace)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
            reason += "_killed"
        return reason

    status = None
    deadline = t0 + timeout_s
    try:
        while True:
            now = time.monotonic()
            if now >= deadline:
                status = stop("timeout")
                break
            try:
                proc.wait(timeout=min(PROGRESS_PERIOD_S, deadline - now) if progress else deadline - now)
                break
            except subprocess.TimeoutExpired:
                pass
            if progress:
                elapsed = time.monotonic() - t0
                left = run.seq.duration_s - elapsed      # the replay runs at real time
                progress(f"{elapsed:.0f} s, ~{left:.0f} s left" if left > 0
                         else f"{elapsed:.0f} s, finishing (timeout in {max(0.0, deadline - time.monotonic()):.0f} s)")
    except KeyboardInterrupt:
        print("\n  interrupted: stopping the core ...", flush=True)
        status = stop("interrupted")
    wall = time.monotonic() - t0
    thread.join(timeout=5)

    with open(run.console, "w") as f:
        f.write("\n".join(head))
        if tail:
            f.write("\n[...]\n" + "\n".join(tail))
        f.write("\n")

    # Crashed (also while stopping): backtrace from its core dump. taskset execs the core, so the pid is the core's
    rc = proc.returncode
    if rc is not None and rc < 0 and -rc in CORE_SIGNALS:
        sig = signal.Signals(-rc)
        if progress:
            progress(f"{sig.name}: writing the backtrace ...")
        write_crash_report(run, app, proc.pid, sig, list(head) + list(tail))
    return status, rc, wall


def record(run, status, rc, wall, out_root):
    res = read_results(run)
    if status is None:
        if rc != 0:
            status = f"crash({signal.Signals(-rc).name})" if rc < 0 else f"exit({rc})"
        else:
            status = "ok" if res["poses"] > 0 else "no_poses"
    entry = {
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "dataset": run.seq.dataset, "sequence": run.seq.name, "method": run.method.name,
        "status": status, "exit_code": rc, "exit_reason": exit_reason(run.log),
        "wall_s": round(wall, 1), "duration_s": run.seq.duration_s,
        **res,
        "conf": str(run.conf), "files": {k: str(v) for k, v in run.files.items()},
        "crash_report": str(run.crash) if run.crash.exists() else None,
    }
    run.status_file.write_text(json.dumps(entry, indent=2) + "\n")
    write_summary(out_root)
    return entry


def write_summary(out_root):
    """<out>/runs.csv: the latest result of every run, rebuilt from <out>/<dataset>/runs/*.json."""
    cols = ["dataset", "sequence", "method", "status", "exit_code", "exit_reason", "wall_s", "duration_s",
            "poses", "final_poses", "frames", "frames_with_pose", "track_ms_mean", "track_ms_max", "time"]
    entries = []
    for p in out_root.glob("*/runs/*.json"):
        try:
            entries.append(json.loads(p.read_text()))
        except (OSError, ValueError):
            pass
    entries.sort(key=lambda e: (e.get("dataset", ""), e.get("sequence", ""), e.get("method", "")))
    tmp = out_root / "runs.csv.tmp"
    with open(tmp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        w.writerows(entries)
    tmp.replace(out_root / "runs.csv")


# ------------------------------------------------------------------------------------------------ main
def split(s):
    return [x.strip() for x in s.split(",") if x.strip()] if s else []


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("datasets", nargs="*", metavar="DATASET",
                    help="dataset folder(s) in --data, e.g. vcu_rvi tum_rgbd rover, or 'all' (none: list the datasets)")
    ap.add_argument("--methods", help="comma list, e.g. ThreadSlam,orbslam3 (default: every datablock in --confs with one SLAM filter)")
    ap.add_argument("--seqs", help="comma list of sequence names or patterns, e.g. 'lab-simple*,freiburg1_desk'")
    ap.add_argument("--order", choices=("seq", "method"), default="seq",
                    help="seq: all methods on a sequence, then the next one; method: one method on all sequences first")
    ap.add_argument("--dry-run", action="store_true", help="write the confs and print the plan; run nothing")
    ap.add_argument("--force", action="store_true", help="rerun runs that already have a result")
    ap.add_argument("--retry-failed", action="store_true", help="rerun runs whose result is not 'ok'")
    ap.add_argument("--cpus", help="pin the core to these CPUs (taskset -c), e.g. 0-3")
    ap.add_argument("--timeout-factor", type=float, default=1.5, help="timeout = factor * duration + margin")
    ap.add_argument("--timeout-margin", type=float, default=120.0, help="[s]")
    ap.add_argument("--shutdown-grace", type=float, default=60.0, help="time to exit after SIGINT before a kill [s]")
    ap.add_argument("--data", type=Path, default=DEFAULT_DATA, help=f"converted datablocks (default {DEFAULT_DATA})")
    ap.add_argument("--confs", type=Path, default=REPO / "etc" / "datablocks", help="folder of the method datablocks (*.conf)")
    ap.add_argument("--app", type=Path, default=REPO / "bin" / "App_CycCore")
    ap.add_argument("--out", type=Path, default=REPO / "logs" / "eval")
    args = ap.parse_args()

    app = args.app.resolve()
    out_root = args.out.resolve()

    methods, problems = discover_methods(args.confs)
    wanted = split(args.methods)
    for name in wanted:
        if name not in methods:
            sys.exit(f"method '{name}': " + problems.get(name, f"no datablock for it in {args.confs} "
                                                                f"(methods: {', '.join(sorted(methods)) or 'none'})"))
    methods = [methods[n] for n in wanted] if wanted else list(methods.values())

    seqs = discover_sequences(args.data)
    available = sorted({s.dataset for s in seqs})
    if not args.datasets:
        print(f"Datasets in {args.data} (select one or more, or 'all'):")
        for d in available:
            ds_seqs = [s for s in seqs if s.dataset == d]
            imu = "camera + IMU" if all(s.has_imu for s in ds_seqs) else "camera only" if not any(s.has_imu for s in ds_seqs) else "mixed IMU"
            print(f"  {d:12s} {len(ds_seqs):3d} sequences, {sum(s.duration_s for s in ds_seqs) / 60:6.1f} min, {imu}")
        return 0
    if "all" not in args.datasets:
        unknown = set(args.datasets) - set(available)
        if unknown:
            sys.exit(f"unknown dataset(s): {', '.join(sorted(unknown))}; available: {', '.join(available)}, all")
        seqs = [s for s in seqs if s.dataset in args.datasets]
    if args.seqs:
        pats = split(args.seqs)
        seqs = [s for s in seqs if any(fnmatch.fnmatch(s.name, p) for p in pats)]
    if not methods or not seqs:
        sys.exit("nothing selected")

    pairs = [(m, s) for s in seqs for m in methods] if args.order == "seq" else [(m, s) for m in methods for s in seqs]

    # Plan
    todo, skipped = [], collections.Counter()
    for m, s in pairs:
        if m.needs_imu and not s.has_imu:
            skipped["needs IMU, sequence has none"] += 1
            continue
        run = make_run(m, s, out_root)
        if run.status_file.exists() and not args.force:
            st = json.loads(run.status_file.read_text()).get("status")
            if not (args.retry_failed and st != "ok"):
                skipped[f"done ({st})"] += 1
                continue
        todo.append(run)

    est_h = sum(r.seq.duration_s + RUN_OVERHEAD_S for r in todo) / 3600.0
    print(f"{len(methods)} method(s): {', '.join(m.name for m in methods)}")
    print(f"{len(seqs)} sequence(s) in {', '.join(sorted({s.dataset for s in seqs}))}")
    print(f"{len(todo)} run(s) to do, about {est_h:.1f} h" + (f"; skipped: " + ", ".join(f"{n} {k}" for k, n in skipped.items()) if skipped else ""))
    if not todo:
        return 0
    if not args.dry_run and not app.exists():
        sys.exit(f"{app} not found")
    if not args.dry_run and not enable_core_dumps():
        print("warning: the hard core size limit is 0: a crash gets no core dump, so no backtrace")

    summary = collections.Counter()
    live = sys.stdout.isatty()      # the countdown rewrites the line: not in a redirected log
    for i, run in enumerate(todo, 1):
        for sub in ("confs", "logs", "runs"):
            (run.out_dir / sub).mkdir(parents=True, exist_ok=True)
        try:
            run.conf.write_text(build_conf(run, app.parent))
        except ValueError as e:
            print(f"[{i}/{len(todo)}] {run.seq.dataset}/{run.seq.name} {run.method.name}: conf error: {e}")
            summary["conf error"] += 1
            continue

        label = f"[{i}/{len(todo)}] {run.seq.dataset}/{run.seq.name} {run.method.name}"
        if args.dry_run:
            print(f"{label}: {run.conf}")
            continue

        prefix = f"{label} ({run.seq.duration_s:.0f} s) ..."
        print(prefix, end=" ", flush=True)
        progress = None
        if live:
            def progress(text, prefix=prefix):
                sys.stdout.write(f"\r{prefix} {text}{CLEAR_EOL}")
                sys.stdout.flush()
        status, rc, wall = execute(run, args, app, progress)
        if live:
            sys.stdout.write(f"\r{prefix} {CLEAR_EOL}")     # the result replaces the countdown
        entry = record(run, status, rc, wall, out_root)
        summary[entry["status"]] += 1
        print(f"{entry['status']}, {wall:.0f} s, {entry['poses']} poses"
              + (f", track {entry['track_ms_mean']:.1f} ms mean" if entry["track_ms_mean"] is not None else "")
              + (f"\n    crash report: {entry['crash_report']}" if entry["crash_report"] else ""), flush=True)
        if entry["status"].startswith("interrupted"):
            break

    if not args.dry_run:
        print("done: " + ", ".join(f"{n} {k}" for k, n in summary.items()) + f"  (results in {out_root}/runs.csv)")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:     # between runs (during a run, execute() stops the core and records it)
        sys.exit("\ninterrupted")
