"""Portable V2 fixtures for checking a native UE package against the same source clock."""

import argparse
import json
from collections import Counter
from pathlib import Path

from ..cameras.examples import generate_examples
from ..recording import sha256, write_json
from .bridge import _packet
from .multicam import samples


def write_pair(stem, states):
    """Serialize one pair without leaking previous offsets or re-indexing the source."""
    counts = Counter()
    with stem.with_suffix(".jsonl").open("x", encoding="utf-8") as lines, stem.with_suffix(".bin").open("xb") as data:
        for row, payload in states:
            counts.update(c["camera_id"] for c in row["captures"])
            row = dict(row, offset_bytes=data.tell())
            lines.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
            data.write(payload)
    return counts


def generate(source, output):
    """Freeze two 10-second sets, plus a lens-only trajectory and negative cases."""
    result = generate_examples(output)
    for key, expected in (("04", 300), ("04-mixed", 600)):
        folder = output / key
        for name, path in (("demo", source), ("angles", output / "source.jsonl")):
            states = samples(path, "fuyang", folder / "camera_rig.json", count=600,
                             session_id=f"sample-{name}-{key}")
            counts = write_pair(folder / name, states)
            if counts != {"down": expected, "gimbal_left": 300, "gimbal_right": 300}:
                raise ValueError(f"{key}/{name} 不满 10 秒或时基不匹配 {counts}")
    with (output / "04/demo.jsonl").open() as source_lines:
        row = json.loads(next(source_lines))
    (output / "request.bin").write_bytes(_packet("fuyang", row, b"", None))
    for key, change in (("version", {"protocol_version": 1}), ("binding", {"layout_hash": "other"}),
                        ("rig", {"rig_hash": "0" * 64}), ("mixed", {"sensor": "gimbal"})):
        write_pair(output / "invalid" / key, [(dict(row, **change), b"")])
    # These describe reply headers. A real renderer supplies each distinct JPEG.
    replies = []
    for lens in reversed(row["captures"]):
        ident = {k: row[k] for k in ("protocol_version", "rig_hash", "session_id", "frame")}
        ident.update({k: lens[k] for k in ("camera_id", "seq", "exposure_ns")})
        replies.append(dict(ident, encoding="jpeg", status="ok", width=1920,
                            height=1200 if lens["camera_id"] == "down" else 1080, payload_bytes=65536))
    write_json(output / "reply-headers.json", {"out_of_order": replies, "error": dict(
        replies[0], status="error", error="readback failed", payload_bytes=0)})
    result["files"] = {str(f.relative_to(output)): {"bytes": f.stat().st_size, "sha256": sha256(f)}
                       for f in sorted(output.rglob("*")) if f.is_file()}
    write_json(output / "manifest.json", result)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, required=True, help="原富阳 demo.jsonl，需配套 .bin")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(generate(args.replay, args.output)["rigs"])
