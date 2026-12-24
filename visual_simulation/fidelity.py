"""Compare independent complete DataFlash sorties without treating the EKF as ground truth.

Relative climb crossings and whole-sortie distributions describe closed-loop
responses. No controller parameters or aircraft profiles are written.
"""

import argparse
import math
from pathlib import Path

import numpy as np

from .flight import read_flights
from .metrics import stats
from .recording import sha256, write_json


def describe(flight):
    """Use logged primary-lane estimates, keeping their actual sample times."""
    if not flight.end_us or len(flight.ekf) < 2:
        raise ValueError("航次缺少停桨或主 EKF 记录")
    rows = flight.ekf
    origin = rows[0]["pose"]
    t = np.array([(r["source_us"] - flight.start_us) / 1e6 for r in rows])
    z = np.array([r["pose"][2] - origin[2] for r in rows])
    # First observed crossings, no extrapolation over missing samples.
    crossings = [
        next((float(moment) for moment, height in zip(t, z) if height >= level), None)
        for level in (0.1, 0.5, 0.9)
    ]
    rise = [end - crossings[0] if end is not None else None for end in crossings[1:]]
    visp = [r["source_us"] for r in flight.extnav if r["valid"]]
    return dict(
        flight.summary(),
        rise_10_to_50_cm_s=rise[0],
        rise_10_to_90_cm_s=rise[1],
        ekf_interval_ms=stats(np.diff(t) * 1000),
        visp_interval_ms=stats(np.diff(visp) / 1000),
        visp_invalid=len(flight.extnav) - len(visp),
        lane_changes=sum(e[1] == "lane" for e in flight.events),
        speed_xy_m_s=stats(math.hypot(*r["velocity"][:2]) for r in rows),
        speed_z_m_s=stats(abs(r["velocity"][2]) for r in rows),
        tilt_deg=stats(
            math.degrees(math.acos(math.cos(r["pose"][3]) * math.cos(r["pose"][4]))) for r in rows
        ),
    )


def review(reference, validation, simulation):
    """Keep fitted and held-out flights separate even when a file was renamed or copied."""
    logs, seen, rows = {}, set(), []
    for split, group in (("reference", reference), ("validation", validation), ("simulation", simulation)):
        for spec in group:
            name, _, index = spec.rpartition("#")
            if not name or not index.isdecimal() or int(index) < 1:
                raise ValueError("航次应为 file.BIN#1，编号从 1 开始")
            path = Path(name).expanduser().resolve()
            if path not in logs:
                logs[path] = read_flights(path), sha256(path)
            flights, digest = logs[path]
            number = int(index)
            if number > len(flights):
                raise ValueError(f"没有航次 {spec}")
            if (digest, number) in seen:
                raise ValueError(f"不能复用同一航次 {spec}")
            seen.add((digest, number))
            rows.append(
                dict(
                    split=split, file=path.name, sha256=digest, number=number, **describe(flights[number - 1])
                )
            )
    return {
        "scope": "closed-loop EKF estimates only",
        "sorties": rows,
        "independent_truth": False,
        "parameter_change": None,
        "improvement": None,
    }


def main():
    """Require an explicit whole-flight split and a fresh destination."""
    parser = argparse.ArgumentParser(description=__doc__)
    for label in ("reference", "validation", "simulation"):
        parser.add_argument("--" + label, required=True, nargs="+", metavar="FILE.BIN#N")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("请指定新的输出路径")
    result = review(args.reference, args.validation, args.simulation)
    write_json(args.output, result)
    for r in result["sorties"]:
        print(
            f"{r['split']} {r['file']}#{r['number']} · 10–50 cm {r['rise_10_to_50_cm_s']} s"
            f" · Vxy P95 {r['speed_xy_m_s']['p95']:.3f} m/s · 倾角 P95 {r['tilt_deg']['p95']:.2f}°"
        )


if __name__ == "__main__":
    main()
