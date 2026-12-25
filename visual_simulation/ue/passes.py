"""Summarize the marked interval of an Unreal 5.9 -FarmTiming capture.

GPU/* contains exclusive busy + wait times on graphics queue 0. GPUTime is
the latest RHI frame sample. Asynchronous work can overlap these passes.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from .bench import distribution

# Unreal emits RHIThreadTime only when a separate RHI thread is running.
TIMES = (
    "FrameTime", "GameThreadTime", "RenderThreadTime", "RHIThreadTime", "GPUTime",
    "GameThreadTime_CriticalPath", "RenderThreadTime_CriticalPath", "FarmGameWait", "FarmRenderWait",
    "Exclusive/RenderThread/RayTracing_FinishGatherInstances",
)
COUNTERS = ("GPUMem/LocalUsedMB", "GPUMem/LocalBudgetMB", "RHI/DrawCalls", "RHI/PrimitivesDrawn")
PSO = ("PSO/GraphicsPSOHitchTime", "PSO/ComputePSOHitchTime")


def _read(path):
    """Use the complete trailing header. UE appends metadata on a separate line."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        headers = [row for row in csv.reader(stream) if row and row[0] == "EVENTS"]
        if len(headers) != 2 or "FarmOrdinal" not in headers[-1]:
            raise ValueError(f"{path} 缺少完整的 UE CSV 表头或 FarmOrdinal")
        fields = [(i, name) for i, name in enumerate(headers[-1])
                  if name in TIMES + COUNTERS + PSO + ("FarmOrdinal",) or name.startswith("GPU/")]
        stream.seek(0)
        rows = csv.reader(stream)
        next(rows)
        values = []
        for row in rows:
            if row and row[0] == "EVENTS":
                break
            if row:
                values.append([float(row[i]) if i < len(row) and row[i] else 0.0 for i, _ in fields])
    if not values:
        raise ValueError(f"{path} 没有帧记录")
    return dict(zip((name for _, name in fields), np.asarray(values).T, strict=True))


def summarize(folder):
    """Check source ordinals, excluding startup, warmup and asynchronous shutdown."""
    profile = _read(folder / "passes.csv")
    with (folder / "frames.csv").open(encoding="utf-8-sig") as stream:
        expected = [int(row["step"]) + 1 for row in csv.DictReader(stream)]
    ordinal = profile.pop("FarmOrdinal")
    marked = np.flatnonzero(ordinal)
    if not len(marked) or not np.array_equal(ordinal[marked], expected):
        raise ValueError(f"{folder} UE 计时标记与 frames.csv 不匹配，检查预热及收尾是否完整")
    # A paced run can contain extra engine ticks between consecutive source samples.
    span = slice(marked[0], marked[-1] + 1)
    stages = {name[4:]: arr[span] for name, arr in profile.items() if name.startswith("GPU/")}
    if not stages or "GPUTime" not in profile or not np.any(profile["GPUTime"][span] > 0):
        raise ValueError(f"{folder} 没有有效 GPU 计时，请检查构建类型及 r.GPUCsvStatsEnabled")
    # Rows without graphics timestamps should not count as zero-cost GPU frames.
    measured = np.any(np.stack(list(stages.values())) > 0, axis=0)
    if not measured.any():
        raise ValueError(f"{folder} 图形队列时间均为零")

    def stats(arr):
        return {"samples": len(arr), "mean": np.mean(arr), **distribution(arr)}

    # GPUMem is sampled independently from draw statistics. UE fills unsampled rows
    # with zero, for example when a PSO compiles across a frame boundary.
    counters = {}
    for key in COUNTERS:
        if key in profile:
            values = profile[key][span]
            valid = values > 0 if key.startswith("GPUMem/") else measured
            if valid.any():
                counters[key] = stats(values[valid])

    hitches = []
    for key in PSO:
        if key in profile:
            for idx in np.flatnonzero(profile[key][span]) + marked[0]:
                step = int(ordinal[idx]) - 1 if ordinal[idx] else None
                hitches.append({"step": step, "timer": key, "ms": profile[key][idx]})

    ordered = sorted(stages, key=lambda name: stages[name][measured].mean(), reverse=True)
    return {
        "source_steps": len(marked),
        "engine_frames": len(measured),
        "graphics_frames": int(measured.sum()),
        "time_ms": {k: stats(profile[k][marked if k.startswith("Farm") else span]) for k in TIMES if k in profile},
        "graphics_exclusive_ms": {k: stats(stages[k][measured]) for k in ordered},
        "counters": counters,
        "pso_hitches": hitches,
    }


def main():
    """Keep all measured passes in descending order of their mean queue times."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    payload = json.dumps({run.name: summarize(run) for run in args.runs}, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(payload + "\n")
    else:
        print(payload)


if __name__ == "__main__":
    main()
