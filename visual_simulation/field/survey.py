"""Cross-check hand-picked landmarks on the two phone clips and both flight legs.

All tape endpoints come from manual pixel readings. OpenCV only decodes AprilTags.
"""

from __future__ import annotations

import hashlib
import math
from pathlib import Path

import cv2 as cv
import numpy as np
import yaml

TAG_SIZE = 0.15  # User-specified black border length in metres.
TILE_PITCH = 0.60  # Rounded estimate, cross-checked per view against Tag 2 below.
CENTRES = (0.0, 5.06, 13.22)  # User's approximate centre positions along +X.


def recipe():
    return yaml.safe_load(Path(__file__).with_name("landmarks.yaml").read_text(encoding="utf-8"))


def verify_files(sources, expected):
    """Reject changed source material before applying frame-specific manual landmarks."""
    import av

    paths = {key: replay.path for key, replay in sources.items()}
    flight = sources["flight"]
    if flight.csv_path.exists():
        paths["frames"] = flight.csv_path
    hashes = {}
    for name, path in paths.items():
        with path.open("rb") as stream:
            hashes[name] = hashlib.file_digest(stream, "sha256").hexdigest()
        if hashes[name] != expected[name]:
            raise ValueError(f"{path} 与标注版本不同，请重新核对关键帧和像素坐标")
    if "frames" in paths:
        with av.open(str(flight.path)) as video:
            n = 0
            for packet in video.demux(video=0):
                if packet.pts is None:
                    continue
                row = flight.metadata(n)
                if packet.pts != row["pts"] or hashlib.sha256(packet).hexdigest() != row["sha256"]:
                    raise ValueError(f"原片与 flight-frames.csv 在第 {n} 帧不符")
                n += 1
            if n != len(flight):
                raise ValueError("原片与 flight-frames.csv 的帧数不符")
    return hashes


def markers(image):
    """Return official print corners TL, TR, BR, BL, using OpenCV's 2, 3, 0, 1."""
    aruco = cv.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    create = getattr(aruco, "DetectorParameters_create", None) or aruco.DetectorParameters
    params = create()
    params.minMarkerDistanceRate = 0.02
    params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
    corners, ids, _ = aruco.detectMarkers(image, dictionary, parameters=params)
    if ids is None:
        return {}
    return {int(index[0]): points[0][[2, 3, 0, 1]] for index, points in zip(ids, corners)}


def tag_local(corners, points):
    """Project manually annotated pixels to metres in the nearby tag's plane."""
    square = np.float32([[1, 1], [1, -1], [-1, -1], [-1, 1]]) * (TAG_SIZE / 2)
    homography = cv.getPerspectiveTransform(corners, square)
    return cv.perspectiveTransform(np.float32([points]), homography)[0]


def _angle(corners, axis):
    top = corners[:2].mean(axis=0) - corners[2:].mean(axis=0)
    joint = np.array(axis[2:]) - axis[:2]
    return math.degrees(math.atan2(joint[1] * top[0] - joint[0] * top[1], joint @ top))


def measure(view, corners):
    """Estimate longitudinal stations independently within each registration view."""
    tape = view["tape"]
    start = tag_local(corners[0], tape[:1])
    stop_restart = tag_local(corners[1], tape[1:])
    stop_restart[:, 0] += CENTRES[1]
    # The last tile joint runs just below Tag 2. Scale the nearest full tile
    # with its encoded edge. Lens distortion/tilt limit this independent check.
    _, joint3, joint4 = view["floor"][-1]
    scale = TAG_SIZE / np.mean(np.linalg.norm(np.roll(corners[2], 1, axis=0) - corners[2], axis=1))
    tile_pitch = (joint3 - joint4) * scale
    to_centre = (joint4 - corners[2][:, 1].mean()) * scale
    _, joint1, joint2 = view["floor"][0]
    end_fraction = (view["terminal"][1] - joint1) / (joint1 - joint2)
    # Joint 1 -> 2 -> 3 -> 4 is three intervals. Adjacent photos overlap.
    tiles = end_fraction + 3
    gap = tiles * TILE_PITCH + to_centre
    return {
        "label": view["label"],
        "yaw_from_floor_joint_deg": [_angle(c, a) for c, a in zip(corners, view["axes"])],
        "start_stop_restart_xy_m": np.vstack((start, stop_restart)).astype(float).tolist(),
        "last_tile_pitch_m": float(tile_pitch),
        "terminal_to_joint1_tiles": end_fraction,
        "joint4_to_tag2_m": float(to_centre),
        "gap_local_scale_m": float(tiles * tile_pitch + to_centre),
        "gap_common_pitch_m": float(gap),
        "terminal_x_m": float(CENTRES[2] - gap),
    }


def survey(sources, views):
    """Decode designated frames from each source and capture the raw evidence."""
    results, images = [], []
    for view in views:
        replay = sources[view["source"]]
        frames = {}
        for i in sorted({*view["tag_frames"], *(row[0] for row in view["floor"])}):
            frame = replay.read(i)
            frames[i] = cv.rotate(frame, cv.ROTATE_180) if view["source"] == "line1" else frame
        corners = []
        for tag, index in enumerate(view["tag_frames"]):
            observed = markers(frames[index])
            if tag not in observed:
                raise ValueError(f"{view['label']} 第 {index} 帧未识别到指定 Tag {tag}")
            corners.append(observed[tag])
        result = measure(view, corners)
        result["tags"] = [
            dict(replay.metadata(index), id=tag, official_corners_px=corners[tag].tolist())
            for tag, index in enumerate(view["tag_frames"])
        ]
        results.append(result)
        images.append(frames)
    return results, images
