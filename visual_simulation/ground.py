"""Draw metric layers through a ground-to-pinhole homography.

The same surfaces and texture sampling are used for the camera and map.
Only the camera then applies lens distortion and sensor effects.
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np

from . import defects
from .scene import (
    DEFAULT_WIDTH,
    line_paths,
    load_scene,
    offset_path,
    tag_corners,
    tag_texture,
)

# Pixels behind a tilted camera's horizon are not part of the ground plane.
SKY = (45, 42, 38)
# Number of cells including the encoded black border, excluding white paper.
CELLS = {"tag16h5": 6, "tag25h9": 7, "tag36h10": 8, "tag36h11": 8}


@lru_cache(maxsize=8)
def _read_image(path, modified_ns):
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None or max(image.shape[:2]) >= 32767:
        raise ValueError(f"纹理无法读取或超过 OpenCV 重映射尺寸上限，每边需小于 32767 px，{path}")
    return image


def _texture(path):
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"场景纹理不存在 {path}，请先生成素材或选择 standard 场景")
    return _read_image(path, path.stat().st_mtime_ns)


def tag_extent(tag):
    """Paper side including the quiet zone. 'size' measures the black border."""
    cells = CELLS[tag.get("family", "tag36h11")]
    margin = (tag.get("border_cells", 0) if tag_texture(tag) else 0) or 1
    return tag["size"] * (1 + 2 * margin / cells)


def tag_image(tag):
    """Return the upright official print including a one-cell white margin."""
    family = tag.get("family", "tag36h11")
    cells = CELLS[family]
    source = tag_texture(tag)
    if source:
        marker = _texture(source)
        if tag.get("border_cells", 0):
            return marker
    else:
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_APRILTAG_" + family[3:]))
        generate = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
        # OpenCV numbers the official bottom-right as corner 0.
        gray = generate(dictionary, tag["id"], 32 * cells)
        marker = cv2.cvtColor(gray[::-1, ::-1], cv2.COLOR_GRAY2BGR)
    y, x = np.maximum(1, np.rint(np.array(marker.shape[:2]) / cells).astype(int)).tolist()
    return cv2.copyMakeBorder(marker, y, y, x, x, cv2.BORDER_CONSTANT, value=(255, 255, 255))


def clip_polygon(points, values):
    """Clip a polygon to an affine half-space with nonnegative vertex scores."""
    if np.all(values >= 0):
        return points
    clipped = []
    for i, v in enumerate(values):
        previous = values[i - 1]
        if (v >= 0) != (previous >= 0):
            ratio = previous / (previous - v)
            clipped.append(points[i - 1] + ratio * (points[i] - points[i - 1]))
        if v >= 0:
            clipped.append(points[i])
    return np.asarray(clipped)


def _project_polygon(points, matrix):
    """Clip near the optical plane before taking a perspective divide."""
    transformed = points @ matrix[:, :2].T + matrix[:, 2]
    clipped = clip_polygon(transformed, transformed[:, 2] - 1e-5)
    if len(clipped) < 3:
        return np.empty((0, 2))
    return clipped[:, :2] / clipped[:, 2, None]


def _paint(image, polygon, color):
    # Preserve subpixel joins. Bound the coordinates before converting to int32.
    if len(polygon) >= 3:
        grid = np.rint(np.clip(polygon, -1e6, 1e6) * 256).astype(np.int32)
        cv2.fillPoly(image, [grid], color, lineType=cv2.LINE_AA, shift=8)


def _paint_tape(image, polygon, color, layers=(), matrix=None):
    """Integrate narrow strips over pixel areas instead of expanding both edges."""
    if not len(polygon):
        return
    size = np.array(image.shape[:2][::-1])
    x, y = np.clip(np.floor(polygon.min(axis=0) - 1), 0, size).astype(int)
    w, h = np.clip(np.ceil(polygon.max(axis=0) + 2), 0, size).astype(int) - (x, y)
    if w <= 0 or h <= 0:
        return
    # fillPoly includes both endpoints. Contract by one subpixel to avoid
    # making even a subpixel strip look like a solid two-pixel stripe.
    factor = 8 if w * h < 100_000 else (4 if w * h < 400_000 else 2)
    mask = np.zeros((h * factor, w * factor), np.uint8)
    local = (polygon - (x, y) + 0.5) * factor - 1
    cv2.fillPoly(mask, [np.rint(np.clip(local, -1e7, 1e7)).astype(np.int32)], 255)
    cv2.erode(mask, np.ones((2, 2), np.uint8), dst=mask)
    alpha = cv2.resize(mask, (w, h), interpolation=cv2.INTER_AREA).astype(np.float32) / 255
    roi = image[y:y + h, x:x + w]
    ink = np.empty_like(roi)
    cv2.rectangle(ink, (0, 0), (w, h), color, cv2.FILLED)
    if layers:
        local = np.array([[1, 0, -x], [0, 1, -y], [0, 0, 1]]) @ matrix
        # Keep a single edge mask for the original ribbon. Rasterizing individual
        # tiles changes edge coverage at grazing angles even far from the defect.
        for texture, transform in layers:
            cv2.warpPerspective(texture, local @ transform, (w, h), dst=ink,
                                borderMode=cv2.BORDER_TRANSPARENT)
    cv2.blendLinear(roi, ink, 1 - alpha, alpha, dst=roi)


def _tape_bands(path, half):
    """Separate U-turns so opposite windings cannot cancel the same physical tape."""
    direction = np.diff(path, axis=0)
    direction /= np.linalg.norm(direction, axis=1)[:, None]
    turns = np.flatnonzero(np.sum(direction[1:] * direction[:-1], axis=1) < -0.5) + 1
    start = 0
    previous = None
    for end in [*turns, len(path) - 1]:
        section = path[start:end + 1]
        if previous is None or not np.array_equal(section, previous[::-1]):
            yield np.vstack((offset_path(section, half), offset_path(section, -half)[::-1]))
        previous = section
        start = end


def _pixel_to_plane(image, corners):
    """The four physical corners refer to pixel edges, not pixel centres."""
    height, width = image.shape[:2]
    x = (corners[1] - corners[0]) / width
    y = (corners[3] - corners[0]) / height
    return np.vstack((np.column_stack((x, y, corners[0] + 0.5 * (x + y))), [0, 0, 1]))


def _tile_to_world(width, height, corners):
    """Mitered tape ends need all four corners, with the same edge UVs as EGL and UE."""
    pixels = np.float32([[0, 0], [width, 0], [width, height], [0, height]]) - .5
    return cv2.getPerspectiveTransform(pixels, corners.astype("f4"))


def _marked_layer(texture, corners, color):
    """Limit the CPU repaint to material changes, retaining interpolation neighbours."""
    x, y, w, h = cv2.boundingRect(np.any(texture != np.uint8(color), axis=2).astype("u1"))
    if not w or not h:
        return None
    # Extend across the tape edge to colour pixels with fractional coverage.
    padded = cv2.copyMakeBorder(texture, 3, 3, 1, 1, cv2.BORDER_REPLICATE)
    crop = padded[y:y + h + 6, x:x + w + 2].copy()
    origin = np.array([[1, 0, x - 1], [0, 1, y - 3], [0, 0, 1]])
    return crop, _tile_to_world(texture.shape[1], texture.shape[0], corners) @ origin


def _print(image, texture, corners, matrix):
    """Oversample only the local paper region, retaining subpixel corner motion."""
    projected = _project_polygon(corners, matrix)
    if not len(projected):
        return
    size = np.array(image.shape[:2][::-1])
    x, y = np.clip(np.floor(projected.min(axis=0)) - 1, 0, size).astype(int)
    width, height = np.clip(np.ceil(projected.max(axis=0)) + 2, 0, size).astype(int) - (x, y)
    if width <= 0 or height <= 0:
        return
    roi = image[y:y + height, x:x + width]
    # Bound extra work for a print right underneath a low flying camera.
    factor = 3 if width * height < 200_000 else (2 if width * height < 500_000 else 1)
    dest = cv2.resize(roi, None, fx=factor, fy=factor, interpolation=cv2.INTER_NEAREST) if factor > 1 else roi
    local = np.array([[factor, 0, (0.5 - x) * factor - 0.5],
                      [0, factor, (0.5 - y) * factor - 0.5], [0, 0, 1]])
    transform = local @ matrix @ _pixel_to_plane(texture, corners)
    cv2.warpPerspective(texture, transform, dest.shape[:2][::-1], dst=dest,
                        flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT)
    if factor > 1:
        cv2.resize(dest, (width, height), dst=roi, interpolation=cv2.INTER_AREA)


class Ground:
    """Prepare static geometry and load textures once for a sequence of poses."""

    def __init__(self, scene):
        self.scene = load_scene(scene)
        self.z = self.scene["ground_z"]
        self.moving_boxes = []
        self.static_bounds = None
        fixed = []
        for box in self.scene.get("world", {}).get("boxes", []):
            if "active_s" in box or "velocity_m_s" in box:
                self.moving_boxes.append(box)
            else:
                fixed.append(box)
        if fixed:
            centers = np.asarray([b["center"] for b in fixed])
            half = np.asarray([b["size"] for b in fixed]) * 0.5
            self.static_bounds = centers - half, centers + half
        background = self.scene["background"]
        self.color = tuple(background.get("color", [221, 221, 221]))
        self.texture = None
        if background.get("texture"):
            self.texture = _texture(background["texture"])
            xmin, ymin, xmax, ymax = background["bounds"]
            corners = np.array([[xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]])
            self.texture_to_world = _pixel_to_plane(self.texture, corners)
        self.paths = line_paths(self.scene)
        self.tape = []
        self.tape_patches = []
        self._marked_tape = []
        self.tape_masks = {}
        self.tag_masks = {}
        self.print_weight = {"lines": {}, "tags": {}}
        self.papers = []
        self.covers = []
        # A documentary mosaic already contains tape and prints. Its geometry
        # is still useful for evaluation, without painting a second copy.
        baked = background.get("baked", False)
        if baked and any(defects.active(obj) for obj in (*self.scene["lines"], *self.scene["tags"])):
            raise ValueError("底图已包含实物标记，需先提供 editable_texture 才能独立设置缺陷")
        if not baked:
            for index, (line, path) in enumerate(zip(self.scene["lines"], self.paths)):
                half = line.get("width", DEFAULT_WIDTH) / 2
                color = tuple(line.get("color", [12, 12, 12]))
                if defects.active(line):
                    masks, retained, layers = [], 0., []
                    for texture, corners, weight, cuts in defects.tape_patches(line, path, 2 * half, self._underlay):
                        self.tape_patches.append((texture, corners))
                        if layer := _marked_layer(texture, corners, color):
                            layers.append(layer)
                        retained += weight
                        masks.extend(cuts)
                    for band in _tape_bands(path, half):
                        self._marked_tape.append((band, color, layers))
                    self.tape_masks[index] = masks
                    self.print_weight["lines"][index] = retained
                    continue
                for band in _tape_bands(path, half):
                    self.tape.append((band, color))
        self.paper_bounds = []
        for index, tag in enumerate(self.scene["tags"]):
            paper = tag_corners(dict(tag, size=tag_extent(tag)))[:, :2]
            self.paper_bounds.append(paper)
            if not baked:
                marker = tag_image(tag)
                if defects.active(tag):
                    marker, weight, cuts = defects.damaged_print(tag, marker, tag["size"] / tag_extent(tag))
                    self.print_weight["tags"][index] = weight
                    square = tag_corners(tag)[:, :2]
                    self.tag_masks[index] = [(defects.rectangle(square, rect), None) for rect in cuts]
                self.papers.append((marker, paper, tag.get("z", self.z)))
            ratio = tag.get("occlusion", 0)
            if ratio:
                tl, tr, br, bl = paper
                cover = np.array([tr + ratio * (tl - tr), tr, br, br + ratio * (bl - br)])
                self.covers.append((cover, (236, 236, 236)))
        for obj in self.scene["occluders"]:
            self.covers.append((np.array(obj["points"], dtype=float), tuple(obj.get("color", self.color))))
        # Per-mark bounds let the label projector reject entire neighbouring
        # aisles before constructing object silhouettes. Geometry is immutable.
        marks = [*self.paths, *self.paper_bounds]
        self.mark_lo = np.array([p.min(axis=0) for p in marks]).reshape(-1, 2)
        self.mark_hi = np.array([p.max(axis=0) for p in marks]).reshape(-1, 2)
        self.raised_prints = any(tag.get("z", self.z) != self.z for tag in self.scene["tags"])

    def _underlay(self, corners, width, height):
        """Worn tape exposes the floor sampled at that location, not a camera overlay."""
        if self.texture is None:
            return np.full((height, width, 3), self.color, np.uint8)
        transform = np.linalg.solve(self.texture_to_world, _tile_to_world(width, height, corners))
        return cv2.warpPerspective(self.texture, transform, (width, height),
                                   flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderValue=self.color)

    def nearby_boxes(self, lower, upper, t):
        """Cull distant static plant bays before projecting their silhouettes."""
        from .geometry import boxes_at

        if self.static_bounds is not None:
            lo, hi = self.static_bounds
            for i in np.flatnonzero(np.all((lo <= upper) & (hi >= lower), axis=1)):
                yield lo[i], hi[i]
        for box in boxes_at(self.moving_boxes, t):
            half = np.asarray(box["size"]) * 0.5
            lo, hi = box["center"] - half, box["center"] + half
            if np.all((lo <= upper) & (hi >= lower)):
                yield lo, hi

    def draw(self, matrix, width, height, vertical=None):
        """Draw the rectified view, allowing parallel planes for raised prints."""
        if self.texture is not None:
            frame = cv2.warpPerspective(self.texture, matrix @ self.texture_to_world,
                                        (width, height), borderValue=self.color)
        else:
            frame = np.empty((height, width, 3), np.uint8)
            cv2.rectangle(frame, (0, 0), (width, height), self.color, cv2.FILLED)
        for polygon, color in self.tape:
            _paint_tape(frame, _project_polygon(polygon, matrix), color)
        for polygon, color, layers in self._marked_tape:
            _paint_tape(frame, _project_polygon(polygon, matrix), color, layers, matrix)
        for marker, paper, z in self.papers:
            plane = matrix
            if vertical is not None and z != self.z:
                plane = matrix.copy()
                plane[:, 2] += vertical * (z - self.z)
            _print(frame, marker, paper, plane)
        for polygon, color in self.covers:
            _paint(frame, _project_polygon(polygon, matrix), color)
        if vertical is not None:
            inverse_depth = np.linalg.inv(matrix)[2]
            border = np.array([[-1, -1], [width, -1], [width, height], [-1, height]])
            sky = clip_polygon(border, -border @ inverse_depth[:2] - inverse_depth[2])
            _paint(frame, sky, SKY)
        return frame

    def map_image(self, bounds, width, height):
        """Map top left is (xmin, ymax), with +X right and +Y up."""
        xmin, ymin, xmax, ymax = bounds
        if xmin >= xmax or ymin >= ymax or min(width, height) <= 0:
            raise ValueError("地图范围及尺寸须为正")
        sx, sy = width / (xmax - xmin), height / (ymax - ymin)
        matrix = np.array([[sx, 0, -sx * xmin - 0.5], [0, -sy, sy * ymax - 0.5], [0, 0, 1]])
        return self.draw(matrix, width, height)


def map_image(scene, bounds, width, height):
    """Generate a map without constructing a camera or a distortion lookup."""
    return Ground(scene).map_image(bounds, width, height)
