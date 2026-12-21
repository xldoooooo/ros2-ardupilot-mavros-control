"""Draw signed route comparisons and a measured, time-aligned camera handover."""

from __future__ import annotations

import argparse
import csv
import json
from collections import defaultdict
from itertools import groupby
from pathlib import Path

import numpy as np

from ..plots import INK, PALETTE, ZH, _chart, _save, font_manager, matplotlib
from ..recording import Recording
from .audit import CONTROL, FOLLOW

ROUTES = {
    "standard": "三 Tag 往返  ·  不校准",
    "standard-tag": "三 Tag 往返  ·  逐点校准",
    "field": "现场纹理往返  ·  不校准",
    "field-tag": "现场纹理往返  ·  逐点校准",
}
GAPS = {
    "broken": "多段间断",
    "middle": "仅中段短线",
    "shove": "缺线时侧向扰动",
    "reset": "缺线时定位重置",
}


def routes(path, samples, scores, selection):
    """Align by measured leg progress. Never join the two signs of a direction reversal."""
    names = [
        name
        for name in selection
        if name in samples and all(scores[name].get("rms_m_" + s) for s in ("straight", "line"))
    ]
    if not names:
        return
    fig, axes = _chart(
        len(names),
        "仿真真值横向误差  /  按原航段进度对齐",
        "正值为航段左侧。浅绿为巡线组画面可见胶带。竖线为原航点，转向后重新定号。曲线约 20 Hz，统计使用全速真值。",
    )
    for ax, name in zip(axes, names, strict=True):
        ax.axhline(0.0, color="#a0b0c0", lw=0.9)
        for (strategy, i), leg in samples[name].items():
            straight = strategy == "straight"
            x = np.clip([float(row["progress"]) for row in leg], 0, 1) + i - 1
            if not straight:
                visible = [row["coverage"] in ("visible", "recovery") for row in leg]
                for cover, idx in groupby(range(len(x)), visible.__getitem__):
                    if cover:
                        group = list(idx)
                        ax.axvspan(x[group[0]], x[group[-1]], color="#e3f5ef", lw=0, zorder=-2)
            y = [float(row["cross_track_m"]) * 1000 for row in leg]
            ax.plot(
                x,
                y,
                color=PALETTE[0 if straight else 1],
                lw=1.65,
                ls="--" if straight else "-",
                label=("直线" if straight else "巡线") if i == 1 else None,
            )
        count = max(i for _, i in samples[name])
        ax.set_xticks(range(count + 1), [f"W{i}" for i in range(count + 1)])
        ax.grid(axis="x", lw=0.7, color="#d5dfe8")
        ax.set_ylabel("横向误差  mm")
        score = scores[name]
        pair = " → ".join(f"{float(score['rms_m_' + s]) * 1000:.1f}" for s in ("straight", "line"))
        ax.set_title(f"{selection[name]}     均方根 {pair} mm", loc="left", fontsize=10, weight="bold")
        ax.legend(loc="lower right", ncol=2, bbox_to_anchor=(1, 1.0), borderaxespad=0)
    _save(fig, path)


def handover(record, path):
    """Show actual controller decisions around the first correction in the partial-offset run."""
    job = json.loads((record.path / "metrics.json").read_text())["jobs"][0]
    native = record.streams["line"]
    matched = [r for r in native if r["session"] == job["session"] and r["revision"] == job["revision"]]
    first = next(r for r in matched if r["event"] in FOLLOW)
    seen = next(r for r in matched if r["event"] == "observed")
    stages = {r["event"]: r["t"] for r in matched if r["event"] in ("resume", "fused")}
    zero = job["times"]["active"]
    release = max(r["t"] for r in native if r["event"] == "released" and r["t"] < zero)
    before = next(r for r in reversed(native) if r["event"] in FOLLOW and r["t"] <= release)
    fig, axes = _chart(
        3,
        "部分校准  /  同一条 raw 直线在新坐标中的残差",
        f"相机交接前 {1000 * before['residual_m']:+.1f} mm，恢复时 {1000 * first['residual_m']:+.1f} mm。"
        "零点为 extnav 生效时刻。浅蓝为 Tag 接管，浅橙为等待融合。",
    )
    lo, hi = release - 3.0, seen["t"] + 1.0
    rows = [r for r in native if lo <= r["t"] <= hi]
    for ax in axes:
        ax.set_xlim(lo - zero, hi - zero)
        ax.axvspan(release - zero, 0, color="#e4ecf7", lw=0)
        ax.axvspan(0, stages["fused"] - zero, color="#fff1dd", lw=0)
        ax.axvline(0, color=PALETTE[3], lw=1)
        ax.axvline(stages["resume"] - zero, color=PALETTE[1], lw=1)
        ax.axvline(seen["t"] - zero, color=PALETTE[2], lw=1, ls="--")
    for moment, label in (
        (release, "交给 Tag"),
        (zero, "应用"),
        (stages["resume"], "恢复"),
        (seen["t"], "重获"),
    ):
        axes[0].text(moment - zero, 1.05, label, transform=axes[0].get_xaxis_transform(), ha="center")
    for key, label, color in (("residual_m", "几何残差", PALETTE[0]), ("shift_m", "实际采用", PALETTE[1])):
        valid = FOLLOW if key == "residual_m" else CONTROL
        axes[0].plot(
            [r["t"] - zero for r in rows],
            [r[key] * 1000 if r["event"] in valid else np.nan for r in rows],
            marker=".",
            ms=3.5,
            color=color,
            label=label,
            lw=1.6,
        )
    axes[0].set_ylabel("横向参考  mm")
    # No line commands during Tag ownership. Keep the legend clear of the event labels above.
    axes[0].legend(
        loc="center", bbox_to_anchor=((release - zero) / 2, 0.5), bbox_transform=axes[0].get_xaxis_transform()
    )
    for stream, label, color in (("truth", "物理真值 Y", PALETTE[1]), ("ekf", "飞控 EKF Y", PALETTE[3])):
        data = [r for r in record.streams[stream] if lo <= r["t"] <= hi]
        axes[1].plot(
            [r["t"] - zero for r in data], [r["pose"][1] * 1000 for r in data], color=color, label=label
        )
    axes[1].set_ylabel("水平位置  mm")
    axes[1].legend(loc="lower right", ncol=2, bbox_to_anchor=(1, 1.0))
    axes[2].plot(
        [r["t"] - zero for r in rows],
        [r["age_s"] if r["event"] in FOLLOW else np.nan for r in rows],
        color=PALETTE[2],
        lw=1.7,
        marker=".",
        ms=4,
    )
    axes[2].set_ylabel("观测年龄  s")
    axes[2].set_xlabel("距首次校准生效的时间  s")
    _save(fig, path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="line.compare 的输出目录")
    parser.add_argument("--partial", type=Path, help="partial-line 原始记录")
    args = parser.parse_args()
    if ZH not in {font.name for font in font_manager.fontManager.ttflist}:
        parser.error("缺少中文字体 fonts-noto-cjk，数值表仍可使用")
    samples = defaultdict(lambda: defaultdict(list))
    with (args.output / "tracks.csv").open() as source:
        for row in csv.DictReader(source):
            samples[row["case"]][row["strategy"], int(row["leg"])].append(row)
    with (args.output / "pairs.csv").open() as source:
        scores = {row["case"]: row for row in csv.DictReader(source)}
    with matplotlib.rc_context(
        {
            "font.family": ZH,
            "axes.unicode_minus": False,
            "axes.labelcolor": INK,
            "text.color": INK,
            "legend.frameon": False,
            "font.size": 9.5,
        }
    ):
        for group, name in ((ROUTES, "routes"), (GAPS, "gaps")):
            routes(args.output / (name + ".png"), samples, scores, group)
        if args.partial:
            handover(Recording(args.partial), args.output / "handover.png")


if __name__ == "__main__":
    main()
