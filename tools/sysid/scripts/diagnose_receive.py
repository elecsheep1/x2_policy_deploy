#!/usr/bin/env python3
"""Read-only probe/recorder diagnostics. Never changes MC mode or publishes commands."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import yaml
from ament_index_python.packages import get_package_prefix


def capture_threads(pid, directory):
    """Collect /proc before GDB: attachment itself pauses the process."""
    snapshot = {"pid": pid, "capture_steady_ns": time.monotonic_ns(), "threads": {}}
    for task in sorted(Path(f"/proc/{pid}/task").glob("*")):
        values = {}
        for name in ("comm", "status", "wchan", "schedstat", "syscall", "stack"):
            try:
                values[name] = (task / name).read_text()
            except OSError as error:
                values[name] = f"UNAVAILABLE: {error}"
        snapshot["threads"][task.name] = values
    (directory / "threads_before_gdb.json").write_text(json.dumps(snapshot, indent=2))
    gdb = shutil.which("gdb")
    if not gdb:
        (directory / "gdb_status.txt").write_text("unavailable: gdb is not installed; /proc evidence only\n")
        return
    command = [gdb, "--nx", "--batch", "-q", "-p", str(pid),
               "-ex", "set pagination off", "-ex", "info threads",
               "-ex", "thread apply all bt", "-ex", "detach"]
    try:
        result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, timeout=2)
        (directory / "threads_gdb.txt").write_text(result.stdout)
        # GDB can return 0 even when attach fails; require actual backtrace frames.
        frames = any(line.startswith("#0 ") for line in result.stdout.splitlines())
        (directory / "gdb_status.txt").write_text(
            f"returncode={result.returncode}\nbacktrace_observed={int(frames)}\n")
    except subprocess.TimeoutExpired as error:
        text = error.stdout or b""
        if isinstance(text, bytes):
            text = text.decode(errors="replace")
        (directory / "threads_gdb.txt").write_text(text)
        (directory / "gdb_status.txt").write_text("timeout: backtrace incomplete\n")
    finally:
        # Only our own read-only probe, in case debugger interruption left it stopped.
        try:
            os.kill(pid, signal.SIGCONT)
        except ProcessLookupError:
            pass


def stop_child(proc):
    if proc is None or proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--depth", required=True, type=int, choices=(100, 1))
    parser.add_argument("--standalone", action="store_true", help="omit the five-topic recorder")
    args = parser.parse_args()
    cfg = yaml.safe_load(args.config.read_text())
    params = cfg["x2_sysid_joint_probe"]["ros__parameters"]
    output = args.output.resolve()
    # Force the C++ guard as well as execute=false, independent of input config.
    params.update(execute=False, preview_only=True, receive_diagnostics=True,
                  state_depth=args.depth, diagnostic_pause_s=4., output=str(output / "probe"))
    # Keep the original timeout, frequency, gains, bounds and trajectory intact.
    duration = sum(float(params.get(k, default)) * multiplier for k, default, multiplier in
                   [("warmup_s", 2., 1), ("ramp_s", 2., 2), ("test_s", 12., 1)])
    if not 0 < duration <= 120:
        parser.error("diagnostic trajectory duration must be in 0..120 seconds")
    output.mkdir(parents=True, exist_ok=False)
    config = output / "effective.yaml"
    config.write_text(yaml.safe_dump(cfg, sort_keys=False))
    binary_dir = Path(get_package_prefix("x2_sysid")) / "lib/x2_sysid"
    processes = []
    files = []
    code = 1
    captured = False
    try:
        if not args.standalone:
            log = (output / "recorder.log").open("w"); files.append(log)
            recorder = subprocess.Popen(
                [str(binary_dir / "record_states"), "--ros-args", "-p",
                 f"output:={output / 'states'}", "-p", "duration_s:=3600.0"],
                stdout=log, stderr=log, start_new_session=True)
            processes.append(recorder)
            time.sleep(2.)
            if recorder.poll() is not None:
                raise RuntimeError("recorder exited before probe")
        else:
            recorder = None
        log = (output / "probe.log").open("w"); files.append(log)
        probe = subprocess.Popen(
            [str(binary_dir / "joint_probe"), "--ros-args", "--params-file", str(config)],
            stdout=log, stderr=log, start_new_session=True)
        processes.append(probe)
        print(f"READ ONLY: depth={args.depth}, pid={probe.pid}, output={output}", flush=True)
        deadline = time.monotonic() + duration + 25
        while probe.poll() is None:
            if not captured and (output / "probe/fault.ready").exists():
                capture_threads(probe.pid, output)
                captured = True
                print("Fault evidence saved; inspect gdb_status.txt for capture status.", flush=True)
            if recorder is not None and recorder.poll() is not None:
                raise RuntimeError("recorder exited during diagnostic")
            if time.monotonic() > deadline:
                if not captured:
                    capture_threads(probe.pid, output)
                raise RuntimeError("probe failed to finish; captured live threads before stopping read-only child")
            time.sleep(.005)
        code = probe.returncode
    except KeyboardInterrupt:
        code = 130
    finally:
        for proc in reversed(processes):
            stop_child(proc)
        for log in files:
            log.close()
        print(f"Saved: {output}. READ ONLY: no control takeover.", flush=True)
    result = output / "probe/result.txt"
    if result.exists():
        values = dict(line.split("=", 1) for line in result.read_text().splitlines() if "=" in line)
        if values.get("execute") != "0" or values.get("command_messages_published") != "0":
            raise RuntimeError("read-only invariant failed; inspect result.txt")
        print(result.read_text(), end="", flush=True)
    else:
        raise RuntimeError("probe result.txt missing; inspect probe.log")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
