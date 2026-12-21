"""Rebuild the private field assets from the three archived clips, offline only."""

from __future__ import annotations

import argparse
import hashlib
import json
import tempfile
from contextlib import ExitStack
from pathlib import Path

import cv2 as cv
import numpy as np

from ..camera import Renderer, load_camera
from ..scene import line_paths, load_scene, save_scene
from . import DEFAULT_FLIGHT, FlightReplay
from .evidence import gap_sheet, registration_sheet
from .mosaic import (
    BOUNDS,
    JOINTS,
    MEASURED,
    OBSERVED,
    OVERLAP,
    PPM,
    RESTORED,
    atlas,
    clean_background,
    compare_legs,
    mosaic,
    print_texture,
)
from .survey import CENTRES, markers, recipe, survey, verify_files

PLATFORM = Path(__file__).resolve().parents[1]
DESTINATION = PLATFORM / "local" / "field"


def _write(path, array):
    if not cv.imwrite(str(path), array, [cv.IMWRITE_PNG_COMPRESSION, 2]):
        raise OSError(f"写入失败 {path}")


def _scenes(folder):
    """Keep scene snapshots usable when a different output directory is chosen."""
    for name in ("field", "field-original", "field-short-gap"):
        scene = load_scene(name)
        for layer in [scene["background"], *scene["tags"]]:
            for key in ("texture", "editable_texture"):
                if key in layer:
                    layer[key] = str(folder / Path(layer[key]).name)
        save_scene(scene, folder / f"{name}.yaml")


def _check(folder):
    """Test known views with refresh calibration and a real layer deletion."""
    output = {}
    for name in ("field", "field-original", "removed"):
        source = "field-original" if name == "removed" else name
        scene = load_scene(folder / f"{source}.yaml")
        if name == "removed":
            scene.update(tags=[], lines=[])
        renderer = Renderer(scene, load_camera("refresh"))
        output[name] = []
        for tag, x in enumerate(CENTRES):
            pose = [x, 0, 1.5, 0, 0, 0]
            ids = markers(renderer.render(pose))
            if set(ids) != (set() if name == "removed" else {tag}):
                raise ValueError(f"{name} 纹理复核失败，x={x}，识别到 {list(ids)}")
            row = {"pose": pose, "ids": list(ids)}
            if ids:
                corners = renderer.annotations(pose)["tags"][0]["corners"]
                row["max_corner_error_px"] = float(np.linalg.norm(ids[tag] - corners, axis=1).max())
            output[name].append(row)
    return output


def _band_statistics(original, clean):
    """Audit fixed tape footprints and uncertain tips separately."""
    stats = []
    for a, b in ((0.157, 4.890), (5.202, 10.920)):
        rows = slice(round((BOUNDS[3] - 0.032) * PPM), round((BOUNDS[3] + 0.022) * PPM))
        cols = slice(round((a - BOUNDS[0]) * PPM), round((b - BOUNDS[0]) * PPM))
        raw = cv.cvtColor(original[rows, cols], cv.COLOR_BGR2GRAY)
        cleared = cv.cvtColor(clean[rows, cols], cv.COLOR_BGR2GRAY)
        margin = round(0.020 * PPM)
        core = slice(margin, -margin)
        stats.append(
            {
                "x_m": [a, b],
                "tip_margin_m": margin / PPM,
                "original_core_max_column_min": int(raw[:, core].min(axis=0).max()),
                "clean_core_min": int(cleared[:, core].min()),
                "clean_including_tips_min": int(cleared.min()),
            }
        )
    return stats


def _fit_residuals(checks):
    """Report how closely editable curves follow the fixed source observations."""
    first, second = line_paths(load_scene("field"))
    residuals = []
    for row in checks:
        for key in ("out_xy_m", "return_xy_m"):
            x, y = row[key]
            path = first if x < CENTRES[1] else second
            residuals.append(float(y - np.interp(x, *path.T)))
    return {
        "observations": len(residuals),
        "rms_y_m": float(np.sqrt(np.mean(np.square(residuals)))),
        "max_abs_y_m": max(map(abs, residuals)),
    }


def _build(folder, sources):
    """Keep derived photographs, provenance, registration checks and scenes together."""
    import av

    spec, survey_spec = atlas(), recipe()
    hashes = verify_files(sources, survey_spec["sources"])
    views = survey_spec["views"]
    measured, images = survey(sources, views)
    _write(folder / "terminal.png", gap_sheet(views, measured, images))
    original, coverage, panels = mosaic(sources["flight"], spec)
    clean = clean_background(original, coverage)
    checks = compare_legs(spec)
    _write(folder / "registration.png", registration_sheet(original, clean, coverage, checks))
    _write(folder / "original.png", original)
    _write(folder / "clean.png", clean)
    _write(folder / "coverage.png", coverage)
    for tag, (name, index) in enumerate(spec["print_sources"]):
        texture = print_texture(sources[name].read(index), tag)
        _write(folder / f"tag{tag}.png", texture)
    _scenes(folder)
    flight = sources["flight"]
    manifest = {
        "version": 1,
        "opencv": cv.__version__,
        "pyav": av.__version__,
        "sources_sha256": hashes,
        "manual_landmarks": survey_spec["views"],
        "atlas": spec,
        "flight": {
            "frames": len(flight),
            "duration_to_last_s": float(flight.times[-1]),
            "min_interval_s": float(np.diff(flight.times).min()),
            "max_interval_s": float(np.diff(flight.times).max()),
            "timestamps": "csv_and_mjpeg_verified" if "frames" in hashes else "stream_pts",
        },
        "bounds_m": BOUNDS,
        "interior_m": OBSERVED,
        "pixels_per_m": PPM,
        "mat_joints_m": JOINTS.tolist(),
        "panels": panels,
        "registration": measured,
        "mat_midpoints": checks,
        "editable_line_residuals": _fit_residuals(checks),
        "tag_checks": _check(folder),
        "tape_checks": _band_statistics(original, clean),
        "coverage_pixels": {
            value: int((coverage == value).sum()) for value in (0, RESTORED, OVERLAP, MEASURED)
        },
        "assets_sha256": {},
    }
    for path in sorted(folder.glob("*.png")):
        with path.open("rb") as stream:
            manifest["assets_sha256"][path.name] = hashlib.file_digest(stream, "sha256").hexdigest()
    (folder / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8"
    )
    return manifest


def main():
    """Read only the supplied clips. Publish generated files after validation."""
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--line1", type=Path, default=PLATFORM.parent / "assets/line1.mp4")
    cli.add_argument("--line2", type=Path, default=PLATFORM.parent / "assets/line2.mp4")
    cli.add_argument("--flight", type=Path, default=DEFAULT_FLIGHT)
    cli.add_argument("--frames", type=Path, help="Defaults to <flight stem>-frames.csv, else stream PTS")
    cli.add_argument("--output", type=Path, default=DESTINATION)
    args = cli.parse_args()
    target = args.output.expanduser().resolve()
    target.mkdir(parents=True, exist_ok=True)
    with ExitStack() as stack:
        sources = {
            name: stack.enter_context(
                FlightReplay(getattr(args, name), args.frames if name == "flight" else None)
            )
            for name in ("line1", "line2", "flight")
        }
        inputs = {
            file.resolve().parent for source in sources.values() for file in (source.path, source.csv_path)
        }
        if target in inputs or target == PLATFORM / "scenes":
            cli.error("请为衍生素材提供独立输出目录，与原片和场景模板分开")
        folder = Path(stack.enter_context(tempfile.TemporaryDirectory(dir=target)))
        manifest = _build(folder, sources)
        for file in folder.iterdir():
            file.replace(target / file.name)
    print(f"{target / 'manifest.json'}  {manifest['flight']['frames']} frames")
    for view in manifest["registration"]:
        print(f"{view['label']:<14} gap {view['gap_common_pitch_m']:.3f} m")


if __name__ == "__main__":
    main()
