"""Expand paired inputs for the existing isolated platform batch runner."""

import argparse
from pathlib import Path

import yaml


def expand(source, side, names=()):
    """Apply the same camera, mission, disturbance and seed to both members of each pair."""
    cases = []
    defaults = source["defaults"]
    if missing := set(names) - {row["name"] for row in source["cases"]}:
        raise ValueError(f"未知场景 {sorted(missing)}")
    for row in source["cases"]:
        entry = {**defaults, **row}
        change = entry.pop("candidate", {})
        if set(change) - {"strategy", "line_exit_after_s"}:
            raise ValueError("仅可单独修改巡线策略与退出故障")
        if names and entry["name"] not in names:
            continue
        for strategy in ("straight", "line"):
            if side not in ("both", strategy):
                continue
            experiment = {**entry["experiment"], "strategy": strategy}
            # Preserve the original raw comparison independently of the platform defaults.
            experiment["video"] = {"rectify": False, **experiment.get("video", {})}
            if strategy == "line":
                experiment.update(change)
            cases.append({**entry, "name": f"{entry['name']}-{strategy}", "experiment": experiment})
    return {"cases": cases}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--input", type=Path, default=Path(__file__).parents[1] / "experiments/line-pairs.yaml"
    )
    parser.add_argument("--side", choices=["both", "straight", "line"], default="both")
    parser.add_argument("names", nargs="*")
    args = parser.parse_args()
    print(
        yaml.safe_dump(expand(yaml.safe_load(args.input.read_text()), args.side, args.names), sort_keys=False)
    )


if __name__ == "__main__":
    main()
