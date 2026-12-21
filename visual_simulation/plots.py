"""Optional diagnostic plots for compare. Numeric export never imports a GUI backend."""

import matplotlib

matplotlib.use("Agg")
from matplotlib import font_manager
from matplotlib import pyplot as plt

from .comparison import COLORS, NAMES, hold_series

INK = "#19314b"
PALETTE = ("#2569b5", "#087f6a", "#a74e95", "#d16e16", "#c83454", "#526674")
ZH = "Noto Sans CJK JP"


def _chart(n, title, subtitle):
    fig, axes = plt.subplots(n, 1, figsize=(10.8, 2.05 * n + 1.5), layout="none", squeeze=False)
    fig.subplots_adjust(
        left=0.105,
        right=0.96,
        top=1 - 0.98 / fig.get_figheight(),
        bottom=0.7 / fig.get_figheight(),
        hspace=0.54,
    )
    fig.text(0.05, 1 - 0.36 / fig.get_figheight(), title, fontsize=17, color=INK, weight="bold")
    fig.text(0.05, 1 - 0.69 / fig.get_figheight(), subtitle, fontsize=10, color="#53667b")
    for ax in axes[:, 0]:
        ax.grid(axis="y", color="#e0e8ef", lw=0.8)
        ax.set_axisbelow(True)
        ax.margins(x=0.012, y=0.15)
        ax.tick_params(length=0, pad=5)
        for spine in ax.spines.values():
            spine.set_visible(False)
        ax.spines.bottom.set_visible(True)
        ax.spines.bottom.set_color("#c7d4e0")
    return fig, axes[:, 0]


def _save(fig, path):
    fig.savefig(path, dpi=150, facecolor="white")
    plt.close(fig)


def _transition(out, job, hold, title):
    values = hold["samples"]
    t0 = hold["anchor"]
    events = [
        ("应用", job["times"]["active"]),
        ("匹配样本", job["times"]["final_sample"]),
        ("航段切换", job["times"]["next_leg"]),
    ]
    fig, (ax, bx, cx) = _chart(
        3, "首轮 Tag 修正与飞控响应", f"{title}    ·    横轴为相对变换生效时刻的秒数    ·    真实尺度"
    )
    error = job.get("transform_error") or {}
    x, y, _ = error.get("measured", [0, 0, 0])
    axis = 1 if abs(x) > abs(y) else 2
    for name, points in values.items():
        ax.plot(
            points[:, 0],
            points[:, axis],
            color=COLORS[name],
            lw=1.8 if name == "truth" else 1.45,
            label=NAMES[name],
            ls="--" if name in ("raw", "reference", "extnav") else "-",
            drawstyle="steps-post" if name == "extnav" else "default",
        )
    ax.legend(ncol=5, loc="lower left", bbox_to_anchor=(0, 1), borderaxespad=0)
    ax.set_ylabel(("X" if axis == 1 else "Y") + " 坐标  /  m")
    for name in ("truth", "ekf"):
        if name in values:
            points = values[name]
            bx.plot(
                points[:, 0], points[:, 5 if axis == 1 else 4], color=COLORS[name], lw=1.6, label=NAMES[name]
            )
    bx.set_ylabel(("俯仰角" if axis == 1 else "横滚角") + "  /  °")
    bx.legend(ncol=2, loc="best")
    points = values["truth"]
    cx.plot(points[:, 0], points[:, 6], color=COLORS["truth"], lw=1.8)
    cx.set_ylabel("真值水平速度\n m/s")
    cx.set_xlabel("相对应用时间  /  s")
    for a in (ax, bx, cx):
        for _, stamp in events:
            if stamp is not None:
                a.axvline(stamp - t0, lw=1.0, color="#738aa1", ls=":")
    for i, (name, stamp) in enumerate(events):
        if stamp is not None:
            cx.text(
                stamp - t0,
                1.05,
                name,
                transform=cx.get_xaxis_transform(),
                size=9,
                color="#53667b",
                ha="right" if i == 0 else "left",
            )
    _save(fig, out / "transition.png")


def draw(output, rows, summaries, holds, example):
    """Use source-time trajectories and the raw physical samples, including repeat runs."""
    if ZH not in {item.name for item in font_manager.fontManager.ttflist}:
        print("未找到 Noto Sans CJK，CSV 与 JSON 已保留。安装 fonts-noto-cjk 可生成中文图表。")
        return
    with matplotlib.rc_context(
        {
            "font.family": ZH,
            "axes.unicode_minus": False,
            "axes.labelcolor": INK,
            "xtick.color": INK,
            "ytick.color": INK,
            "text.color": INK,
            "legend.frameon": False,
            "font.size": 9.5,
        }
    ):
        if example:
            i = next(i for i, x in enumerate(holds) if x is example)
            _transition(output, summaries[i]["jobs"][0], example, rows[i]["name"])
        finished = [
            (r["name"], s["waypoints"])
            for r, s in zip(rows, summaries)
            if s.get("waypoints") and r["status"] == "complete"
        ]
        if finished:
            fig, (ax,) = _chart(
                1,
                "航段结束时的真实水平误差",
                "相对原始绝对航点，以航点顺序分开去程和返程    ·    校准点取悬停结束时刻",
            )
            for i, (name, wp) in enumerate(finished):
                ax.plot(
                    [x["waypoint"] for x in wp],
                    [1000 * x["truth"]["xy_m"] for x in wp],
                    color=PALETTE[i % len(PALETTE)],
                    label=name,
                    marker="o",
                    lw=1.55,
                    ms=4,
                )
            ax.set_ylabel("XY 距离  /  mm")
            ax.set_xticks(sorted({w["waypoint"] for _, wp in finished for w in wp}))
            ax.set_xlabel("航点序号")
            ax.set_ylim(bottom=0)
            ax.legend(ncol=min(4, len(finished)), fontsize=8, loc="best")
            _save(fig, output / "waypoints.png")
        if len([h for h in holds if h]) >= 2:
            fig, (ax, bx) = _chart(
                2,
                "悬停期间的实际运动",
                "校准组从变换生效计时，保持组按首个校准作业的实际延迟对齐    ·    曲线止于各自悬停结束",
            )
            for i, (row, hold) in enumerate(zip(rows, holds)):
                if not hold:
                    continue
                t, travel, speed = hold_series(hold)
                for panel, y in ((ax, travel * 1000), (bx, speed)):
                    panel.plot(t, y, lw=1.65, color=PALETTE[i % len(PALETTE)], label=row["name"])
            for panel in (ax, bx):
                panel.set_ylim(bottom=0)
            ax.set_ylabel("水平位移  /  mm")
            bx.set_ylabel("水平速度  /  m/s")
            ax.legend(ncol=3, fontsize=8.5, loc="best")
            bx.set_xlabel("相对时间  /  s")
            _save(fig, output / "motion.png")
