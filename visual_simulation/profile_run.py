"""Sample a local experiment's process tree without importing ROS or opening a UI.

Wrap the normal CLI. GPU and host counters include competing workloads.
"""

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path


def _gpu():
    """Use host NVIDIA counters only when the utility and driver are available."""
    if not shutil.which("nvidia-smi"):
        return {}
    try:
        result = subprocess.run(
            [
                "nvidia-smi",
                "--id=0",
                "--query-gpu=utilization.gpu,memory.used",
                "--format=csv,noheader,nounits",
            ],
            capture_output=True,
            text=True,
            timeout=2,
            check=True,
        )
        load, used = map(int, result.stdout.split(","))
        return {"gpu_pct": load, "gpu_mib": used}
    except (ValueError, OSError, subprocess.SubprocessError):
        return {}


def sample(root, previous, interval):
    """Keep process counters separate. RSS includes any shared pages in each process."""
    import psutil

    rows = {}
    try:
        processes = [root, *root.children(recursive=True)]
    except psutil.Error:
        processes = [root]
    for process in processes:
        try:
            with process.oneshot():
                cpu = process.cpu_times()
                io = process.io_counters()
                key = process.pid, process.create_time()
                times = cpu.user + cpu.system, io.write_bytes
                prior = previous.get(key, times)
                previous[key] = times
                rows[str(process.pid)] = {
                    "name": process.name(),
                    "cpu_pct": round(100 * (times[0] - prior[0]) / interval, 2),
                    "rss_mib": round(process.memory_info().rss / 2**20, 2),
                    "write_mib_s": round((times[1] - prior[1]) / (interval * 2**20), 3),
                }
        except psutil.Error:
            continue
    return dict(
        unix_ns=time.time_ns(),
        host_cpu_pct=psutil.cpu_percent(),
        processes=rows,
        **{
            key: round(sum(row[key] for row in rows.values()), 3)
            for key in ("cpu_pct", "rss_mib", "write_mib_s")
        },
        **_gpu(),
    )


def main():
    """Run without display variables. Interruption reaches both runner and foreground batch."""
    try:
        import psutil
    except ImportError as exc:
        raise SystemExit(
            "主机资源采集需要 python3-psutil。普通 batch 和 run 可直接执行。"
        ) from exc

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record", type=Path)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    opts = parser.parse_args()
    if not opts.command or opts.command[0] not in ("batch", "run"):
        parser.error("需要批次 batch 或单例 run 参数")
    env = os.environ.copy()
    for key in ("DISPLAY", "WAYLAND_DISPLAY"):
        env.pop(key, None)
    opts.record.parent.mkdir(parents=True, exist_ok=True)

    previous = {}
    psutil.cpu_percent()
    with opts.record.open("x", encoding="utf-8") as stream, ExitStack() as handlers:
        for sig in (signal.SIGINT, signal.SIGTERM):
            old = signal.signal(sig, signal.default_int_handler)
            handlers.callback(signal.signal, sig, old)
        process = subprocess.Popen(
            [sys.executable, "-m", "visual_simulation", *opts.command],
            env=env,
            start_new_session=True,
        )
        try:
            root = psutil.Process(process.pid)
            last = time.monotonic() - 1
            while process.poll() is None:
                now = time.monotonic()
                row = sample(root, previous, now - last)
                row["available_gib"] = round(
                    shutil.disk_usage(opts.record.parent).free / 2**30, 2
                )
                print(json.dumps(row), file=stream, flush=True)
                last = now
                time.sleep(max(0, 1 - (time.monotonic() - now)))
        except KeyboardInterrupt:
            pass
        finally:
            if process.poll() is None:
                # Forward each request only to our CLI. It alone owns unshare
                # and can distinguish orderly shutdown from a second interrupt.
                try:
                    process.send_signal(signal.SIGINT)
                    process.wait()
                except KeyboardInterrupt:
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                        process.wait()
        return process.returncode


if __name__ == "__main__":
    raise SystemExit(main())
