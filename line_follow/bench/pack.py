"""Pack verified original MJPEG packets for a disconnected, repeatable CPU workload."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

# Half-open indices into flight-frames.csv. No JPEG generation or re-encoding.
SLICES = {"line": (1360, 1490), "empty": (2980, 3110), "seams": (2830, 2960),
          "end": (2640, 2790), "return": (3460, 3630), "tag": (1790, 1940),
          "short": (880, 1010)}


def schedule(index, scene, cadence):
    """Build the packet order and interarrival times shared by replay and postprocessing."""
    groups = {"reacquire": ["end", "return"], "mixed": ["short", "line", "tag", "end",
                                                          "seams", "empty", "return"]}
    frames = [row for name in groups.get(scene, [scene]) for row in index if row[0] == name]
    if not frames:
        raise ValueError(f"No frames for {scene}")
    periods = []
    for pos, (group, _, pts, *_) in enumerate(frames):
        if cadence == "pts":
            previous = frames[pos - 1]
            period = pts - previous[2] if group == previous[0] and pos else 10
            periods.append(period * 1_000_000)
        else:
            hz = (160, 30, 125, 180)[(pos // 32) % 4] if cadence == "burst" else int(cadence)
            periods.append(round(1.e9 / hz))
    return frames, periods


def pack(source, output):
    """Validate PTS and packet identity on the development host before transfer."""
    import av

    output.mkdir(parents=True)
    index = []
    with av.open(str(source / "flight.mkv")) as stream, (
            source / "flight-frames.csv").open(encoding="utf-8-sig") as csvfile, (
            output / "packets.mjpg").open("wb") as packets:
        for number, (packet, row) in enumerate(zip(stream.demux(video=0), csv.DictReader(csvfile))):
            group = next((name for name, (lo, hi) in SLICES.items() if lo <= number < hi), None)
            if group is None:
                continue
            timestamp = round(packet.pts * packet.time_base * 1000)
            if number != int(row["frame_0based"]) or timestamp != int(row["pts_ms"]):
                raise ValueError(f"PTS mismatch at {number}")
            data = bytes(packet)
            if hashlib.sha256(data).hexdigest() != row["sha256"]:
                raise ValueError(f"SHA-256 mismatch at {number}")
            index.append([group, number, timestamp, packets.tell(), len(data)])
            packets.write(data)
    if len(index) != sum(hi - lo for lo, hi in SLICES.values()):
        raise ValueError("Incomplete material")
    (output / "index.json").write_text(json.dumps(index))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    options = parser.parse_args()
    pack(options.source, options.output)
