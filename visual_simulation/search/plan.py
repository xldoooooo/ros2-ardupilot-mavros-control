"""Generate repeatable plans for the existing visual_simulation batch command."""

import argparse

import yaml

# The short track has one designated FIRST at the end and clear space on both sides.
LENGTH = 5.06
OVER, SHORT = -0.04, 0.08  # Signed Odin X drift in metres per metre of travelled path.


def _point(x, **fields):
    return dict(x=x, y=0, z=0.9, **fields)


def _tag(x=LENGTH, number=1):
    return {"id": number, "x": x, "y": 0, "size": 0.15}


def case(
    name,
    drift=OVER,
    *,
    mode="continuous",
    error=None,
    tags=None,
    points=None,
    lines=None,
    camera="refresh",
    **changes,
):
    """Only change the tested inputs. Legacy plans use the earlier public YAML schema."""
    points = points or [_point(0.0), _point(LENGTH, tag_id=1)]
    experiment = {
        "correction": "single",
        "video": {"fps": 15.0},
        "odin": {"drift_m": [drift, 0, 0]},
    }
    if mode in ("continuous", "stops"):
        experiment.update(tag_search=True, search_forward_clearance_m=0.6)
    if mode == "stops":
        experiment.update(search_step_m=0.15, search_dwell_s=0.5)
    experiment.update(changes)
    row = {
        "name": name,
        "camera": camera,
        "experiment": experiment,
        "replace": {
            "waypoints": points,
            "tags": tags or [_tag()],
            "lines": lines or [],
        },
    }
    if error:
        row.update(expect="failed", reason=error, check={"jobs": 0, "applied": 0, "fused": 0})
    else:
        row["check"] = {
            "waypoints": len(points),
            "jobs": 1,
            "applied": 1,
            "matched": 1,
            "fused": 1,
            "released": 1,
        }
    return row


def matrix(modes, repeats):
    """Preserve both repeats and failures under independent names."""
    for n in range(1, repeats + 1):
        for scenario, drift in (("nominal", 0), ("over", OVER), ("short", SHORT)):
            for mode in modes:
                row = case(f"{scenario}-{mode}-{n}", drift, mode=mode)
                if drift and mode in ("off", "legacy"):
                    row.update(
                        expect="failed",
                        reason="未识别到预期 Tag 1",
                        check={"jobs": 1, "fused": 0},
                    )
                yield row


def extra():
    """Isolate each variant or injection from changes to the reference trajectory."""
    yield case("wide-over", camera="intel")
    yield case("wide-short", SHORT, camera="intel")
    yield case("wide-short-off", SHORT, camera="intel", mode="off")
    yield case(
        "unused",
        0.02,
        points=[_point(0.0), _point(20.0, tag_id=4)],
        tags=[_tag(5.0), _tag(10.0, 2), _tag(12.0, 3), _tag(20.0, 4)],
    )
    yield case(
        "reverse",
        0.04,
        points=[_point(0.0), _point(LENGTH), _point(0.0, tag_id=1)],
        tags=[_tag(0.0)],
    )
    yield case("step", generator="step_position", tracker="position_pd_dob")
    yield case("filter", SHORT, generator="second_order_filter", tracker="position_pd_dob")
    yield case("s-curve", generator="jerk_limited_s_curve")
    yield case("no-line", strategy="line")
    yield case(
        "gap",
        strategy="line",
        lines=[[0.2, 1.4], [3.4, 4.91]],
        odin={"drift_m": [OVER, 0.006, 0]},
    )
    # The first strip must still be visible when the line worker finishes cold start.
    yield case(
        "reacquire",
        strategy="line",
        points=[_point(0.0), _point(8.06, tag_id=1)],
        tags=[_tag(8.06)],
        lines=[[0.2, 5.4], [6.5, 7.91]],
        odin={"drift_m": [-0.025, 0.004, 0]},
    )
    yield case("obstacle", SHORT, strategy="hover_on_obstacle")
    yield case("missed", fault="miss_enroute")
    yield case("filter-missed", fault="miss_enroute", generator="second_order_filter")
    yield case("lost", fault="lost_on_stop")
    # The drawn ID and the configured ID are intentionally different.
    failure = "可用净空或搜索范围耗尽"
    wrong = case("wrong", 0, tags=[_tag(number=2)], error=failure)
    wrong["replace"]["configured_tags"] = [_tag(), _tag(number=2)]
    yield wrong
    covered = case("occluded", 0, error=failure)
    covered["replace"]["occluders"] = [
        {
            "points": [[4.8, -0.2], [5.3, -0.2], [5.3, 0.2], [4.8, 0.2]],
            "color": [196, 208, 210],
        }
    ]
    yield covered
    yield case("outside", 0, tags=[_tag(6.16)], error=failure)
    yield case(
        "blocked",
        SHORT,
        strategy="hover_on_obstacle",
        fault="blocked",
        error=["避障", "障碍", "通道"],
    )
    yield case("cancel", fault="search_cancel", error="悬停命令")
    yield case("camera", fault="search_camera", error=["图像", "相机"])
    yield case("odin", fault="search_odin", error=["Odin", "定位"])
    # A short first leg cannot assume free space simply because a search radius is configured.
    failure = ["缺少有效入点方向", "可用净空或搜索范围耗尽"]
    yield case(
        "first",
        0,
        points=[_point(0.0, tag_id=1)],
        error=failure,
        search_forward_clearance_m=0.0,
    )
    yield case(
        "zero",
        0,
        points=[_point(0.0), _point(0.0, tag_id=1)],
        error=failure,
        search_forward_clearance_m=0.0,
    )
    for name, drift in (("window", OVER), ("window-ok", 0)):
        row = case(
            name,
            drift,
            correction="multi",
            tags=[_tag(0.0, 0), _tag()],
            points=[
                _point(0.0, tag_id=0),
                _point(LENGTH, tag_id=1, continue_window=True),
            ],
        )
        if drift:
            row.update(
                expect="failed",
                reason=["RMS", "残差"],
                check={"jobs": 2, "applied": 1, "fused": 1},
            )
        else:
            row.update(
                check={
                    "waypoints": 2,
                    "jobs": 2,
                    "applied": 2,
                    "fused": 2,
                    "matched": 2,
                }
            )
        yield row
    yield case("filter-trajectory", SHORT, generator="second_order_filter")
    yield case(
        "restore",
        generator="step_position",
        tracker="position_pd_dob",
        points=[_point(0.0), _point(LENGTH, tag_id=1), _point(LENGTH + 0.75)],
    )
    yield case(
        "turn",
        SHORT,
        points=[_point(0.0), _point(LENGTH, tag_id=1), dict(_point(LENGTH), y=1.0)],
        search_forward_clearance_m=0.0,
        error="可用净空或搜索范围耗尽",
    )


def plan(modes, repeats=2):
    """Make an ordinary batch plan suitable for snapshots, inspection and resume."""
    cases = list(matrix([m for m in modes if m != "extra"], repeats))
    if "extra" in modes:
        cases.extend(extra())
    return {"defaults": {"scene": "tag13", "seed": 42, "mode": "sitl"}, "cases": cases}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("modes", nargs="+", choices=("off", "continuous", "stops", "legacy", "extra"))
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--only", nargs="+", help="只运行指定的实验名")
    args = parser.parse_args()
    data = plan(args.modes, args.repeats)
    if args.only:
        data["cases"] = [row for row in data["cases"] if row["name"] in args.only]
        unknown = set(args.only) - {row["name"] for row in data["cases"]}
        if unknown:
            parser.error(f"找不到实验 {sorted(unknown)}")
    if not data["cases"] or len(set(args.modes)) != len(args.modes):
        parser.error("实验计划为空或模式重复")
    print(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), end="")


if __name__ == "__main__":
    main()
