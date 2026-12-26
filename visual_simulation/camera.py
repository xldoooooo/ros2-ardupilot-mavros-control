"""Six-degree-of-freedom downward camera and geometric labels.

Pose is [x, y, z, roll, pitch, yaw] in metres and radians, ENU <- FCU FLU.
Images are BGR in the chosen sensor or rectified grid.
"""

from __future__ import annotations

import copy
import math
import time
from concurrent.futures import ThreadPoolExecutor
from functools import lru_cache
from itertools import pairwise
from pathlib import Path

import cv2
import numpy as np
import yaml

from .ground import SKY, Ground, clip_polygon, map_image, tag_extent, tag_image
from .scene import DEFAULT_WIDTH, tag_corners

__all__ = [
    "Projection",
    "Renderer",
    "camera_transform",
    "image_camera",
    "load_camera",
    "map_image",
    "scene_camera",
    "tag_extent",
    "tag_image",
    "validate_effects",
]

CAMERAS = Path(__file__).with_name("cameras")
# The final fixed-point OpenCV maps have 1/32 px quantization. Interpolate the
# smooth inverse lens on a 4 px grid to avoid millions of iterative solves.
LENS_STRIDE = 4
# Bound the visualized frustum when a ray grazes the horizon.
MAX_FOOTPRINT_DEPTH = 1000.0
# The fixed stripe count is part of the noise model. NumPy's normal generator
# releases the GIL. Four independent streams avoid changing OpenCV's global RNG.
NOISE_STRIPES = 4


def load_camera(name_or_path="refresh") -> dict:
    """Validate a pinhole calibration with OpenCV Brown–Conrady distortion."""
    if isinstance(name_or_path, dict):
        profile = copy.deepcopy(name_or_path)
    else:
        path = Path(name_or_path).expanduser()
        if not path.exists() and path.name == str(path) and not path.suffix:
            path = CAMERAS / f"{path}.yaml"
        profile = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(profile, dict):
        raise TypeError("相机档案须为对象")
    profile.setdefault("name", "custom")
    for key in ("width", "height"):
        value = profile.get(key)
        if not isinstance(value, int) or not 1 <= value < 32767:
            raise ValueError(f"相机 {key} 须为 1～32766 的整数")
    k = np.asarray(profile.get("K"), dtype=float)
    d = np.asarray(profile.get("D", [0.0] * 5), dtype=float)
    mount = np.asarray(profile.get("T_fcu_camera"), dtype=float)
    if (k.shape != (3, 3) or not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
            or not np.allclose(k[2], [0, 0, 1]) or k[0, 1] != 0 or k[1, 0] != 0):
        raise ValueError("K 应为无斜切、焦距为正的 3×3 相机内参")
    if d.shape not in ((4,), (5,), (8,)) or not np.isfinite(d).all():
        raise ValueError("D 应为 4、5 或 8 个 OpenCV 畸变系数")
    rotation = mount[:3, :3] if mount.shape == (4, 4) else None
    if (rotation is None or not np.isfinite(mount).all() or not np.allclose(mount[3], [0, 0, 0, 1])
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1)):
        raise ValueError("T_fcu_camera 应为相机光学系到 FCU 的 4×4 刚体变换")
    profile.update(K=k.tolist(), D=d.tolist(), T_fcu_camera=mount.tolist())
    return profile


def scene_camera(scene, camera):
    """Override only the physical mount. Keep the algorithm's calibration independent."""
    lens = load_camera(camera)
    down = scene.get("world", {}).get("cameras", {}).get("down")
    if down:
        # Zero angles point forward. Optical right, down, forward are -Y, -Z, X in FLU.
        optical = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1]])
        rotation, offset = camera_transform([*down["offset"], *np.radians(down["rpy_deg"])], optical)
        mount = np.eye(4)
        mount[:3, :3], mount[:3, 3] = rotation, offset
        lens["T_fcu_camera"] = mount.tolist()
    return lens


def image_camera(lens, video):
    """Render directly on the output grid, retaining K, resolution and mount.

    Scale the physical distortion field by its largest ideal-corner displacement.
    """
    camera = load_camera(lens)
    camera["rectified"] = video["rectify"]
    if not camera["rectified"]:
        return camera
    k, d = np.array(camera["K"]), np.array(camera["D"])
    w, h = camera["width"] - 1, camera["height"] - 1
    corners = np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=float)
    rays = np.column_stack((corners, np.ones(4))) @ np.linalg.inv(k).T
    projected = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), k, d)[0].reshape(-1, 2)
    shift = float(np.linalg.norm(projected - corners, axis=1).max())
    if not math.isfinite(shift):
        raise ValueError("镜头在图像角点的畸变无效")
    # An ideal lens stays ideal. A correction cannot amplify the input distortion.
    scale = min(1., video["residual_px"] / shift) if d.any() and shift > 0 else 0.
    residual = d * scale
    if len(d) == 8 and scale:
        # OpenCV's rational model has radial numerator N and denominator Q.
        # Keep Q fixed and use Q + scale * (N - Q) for the new numerator.
        residual[[0, 1, 4]] += (1. - scale) * d[5:]
        residual[5:] = d[5:]
    camera.update(D=residual.tolist(), residual_px=scale * shift)
    return camera


def camera_transform(pose, mount):
    """Compose ENU <- FCU <- optical, rotating the physical offset exactly once."""
    if np.shape(pose) != (6,) or not np.isfinite(pose).all():
        raise ValueError("位姿需要有限的 [x, y, z, roll, pitch, yaw]，角度用弧度")
    sr, sp, sy = np.sin(pose[3:])
    cr, cp, cy = np.cos(pose[3:])
    rotation = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                         [-sp, cp * sr, cp * cr]])
    mount = np.asarray(mount)
    return rotation @ mount[:3, :3], pose[:3] + rotation @ mount[:3, 3]


def _inverse_lens(pixels, k, d):
    return cv2.undistortPointsIter(
        np.ascontiguousarray(pixels, dtype=np.float64).reshape(-1, 2), k, d, None, k,
        (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 25, 1e-8),
    ).reshape(-1, 2)


@lru_cache(maxsize=4)
def _lens(width, height, intrinsics, distortion):
    """Return an overscanned pinhole grid and raw-pixel -> pinhole maps."""
    k = np.array(intrinsics).reshape(3, 3)
    d = np.array(distortion)
    if not d.any():
        return k, width, height, None
    step = LENS_STRIDE
    points = np.mgrid[0:height + step:step, 0:width + step:step][::-1].transpose(1, 2, 0)
    uv = _inverse_lens(points, k, d).reshape(points.shape)
    if not np.isfinite(uv).all() or np.max(np.abs(uv)) > 32760:
        raise ValueError("相机畸变在图像边缘不可逆，请核对分辨率和系数")
    minimum = np.floor(uv.min(axis=(0, 1))) - 1
    w, h = np.ceil(uv.max(axis=(0, 1)) - minimum).astype(int) + 2
    if max(w, h) >= 32767:
        raise ValueError("去畸变视场超过 OpenCV 重映射尺寸上限")
    k[:2, 2] -= minimum
    raw_x = np.tile(np.arange(width, dtype=np.float32) / step, (height, 1))
    raw_y = np.repeat(np.arange(height, dtype=np.float32)[:, None] / step, width, axis=1)
    full = cv2.remap((uv - minimum).astype(np.float32), raw_x, raw_y, cv2.INTER_LINEAR)
    return k, int(w), int(h), cv2.convertMaps(full, None, cv2.CV_16SC2)


class Projection:
    """One frozen capture pose, used for both rasterization and evaluation."""

    def __init__(self, pose, camera, ground_z):
        self.width, self.height = camera["width"], camera["height"]
        self.k = np.array(camera["K"], dtype=float)
        self.d = np.array(camera["D"], dtype=float)
        self.rotation, self.center = camera_transform(pose, camera["T_fcu_camera"])
        self.ground_z = ground_z
        self.height_agl = self.center[2] - ground_z
        self.valid = self.height_agl > 1e-6

    def project(self, points):
        """Return image pixel coordinates, using NaN for points behind the lens."""
        local = (np.asarray(points, dtype=float).reshape(-1, 3) - self.center) @ self.rotation
        pixels = cv2.projectPoints(local, np.zeros(3), np.zeros(3), self.k, self.d)[0].reshape(-1, 2)
        pixels[local[:, 2] <= 0] = np.nan
        return pixels

    def footprint(self):
        """Intersect the undistorted sensor perimeter with the ground plane."""
        if not self.valid:
            return np.empty((0, 2)), False
        corners = np.array([[0, 0], [self.width, 0], [self.width, self.height], [0, self.height]]) - 0.5
        if self.d.any():
            # Edge rays curve under distortion. Four corners alone overstate area.
            perimeter = np.vstack([np.linspace(a, b, 32, endpoint=False)
                                    for a, b in zip(corners, np.roll(corners, -1, axis=0))])
            rectified = _inverse_lens(perimeter, self.k, self.d)
        else:
            rectified = corners
        rays = np.column_stack((rectified, np.ones(len(rectified)))) @ np.linalg.inv(self.k).T @ self.rotation.T
        distances = -rays[:, 2] - self.height_agl / MAX_FOOTPRINT_DEPTH
        visible = clip_polygon(rays, distances)
        if not len(visible):
            return np.empty((0, 2)), True
        points = self.center[:2] - self.height_agl * visible[:, :2] / visible[:, 2, None]
        return points, bool(np.any(distances < 0))

    def frame(self, ground):
        """Draw in a pinhole overscan region and sample once into output pixels."""
        if not self.valid:
            return np.full((self.height, self.width, 3), SKY, dtype=np.uint8)
        k, w, h, maps = _lens(self.width, self.height, tuple(self.k.flat), tuple(self.d))
        projection = k @ self.rotation.T
        matrix = np.column_stack((projection[:, :2],
                                  projection @ ([0, 0, self.ground_z] - self.center)))
        rectified = ground.draw(matrix, w, h, vertical=projection[:, 2])
        if maps is None:
            return rectified
        return cv2.remap(rectified, *maps, cv2.INTER_LINEAR)


def _cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def _visible_runs(path, footprint, masks):
    """Split the metric centreline at field and occlusion boundaries."""
    polygons = [footprint, *masks]
    contours = [p.astype(np.float32) for p in polygons]
    origins = np.vstack(polygons)
    edges = np.vstack([np.roll(p, -1, axis=0) - p for p in polygons])
    current = []
    for start, end in pairwise(path):
        vector = end - start
        denom = _cross(vector, edges)
        with np.errstate(divide="ignore", invalid="ignore"):
            t = _cross(origins - start, edges) / denom
            u = _cross(origins - start, vector) / denom
        splits = np.unique(np.r_[0, t[(t > 0) & (t < 1) & (u >= 0) & (u <= 1)], 1])
        for a, b in pairwise(splits):
            middle = tuple(start + 0.5 * (a + b) * vector)
            inside = cv2.pointPolygonTest(contours[0], middle, False) >= 0
            occluded = any(cv2.pointPolygonTest(c, middle, False) >= 0 for c in contours[1:])
            if inside and not occluded:
                if not current:
                    current.append(start + a * vector)
                current.append(start + b * vector)
            elif current:
                yield np.array(current)
                current = []
    if current:
        yield np.array(current)


def _tag_occlusion(corners, covers):
    """Measure the union of opaque covers on the encoded square, without detection."""
    if not covers:
        return 0.0
    # Use a print-local raster so overlap is counted once and is independent
    # of distance to the sensor. One cell along a side is 1/256 of the code.
    side = 256
    basis = np.vstack((corners[1] - corners[0], corners[3] - corners[0]))
    to_grid = np.linalg.inv(basis) * side
    mask = np.zeros((side, side), np.uint8)
    for cover, color in covers:
        polygon = (cover - corners[0]) @ to_grid - 0.5
        if color is None:
            # Baked cuts are axis-aligned on the encoded square. fillPoly would
            # include the last texel edge, adding one spurious row and column.
            (x, y), (end_x, end_y) = np.rint(polygon[[0, 2]] + .5).astype(int)
            mask[y:end_y, x:end_x] = 1
            continue
        cv2.fillPoly(mask, [np.rint(polygon).astype(np.int32)], 1)
    return cv2.countNonZero(mask) / mask.size


def _tag_labels(projection, ground, footprint):
    """Keep only real in-sensor corners when a print is partially in view."""
    tags = []
    for index, tag in enumerate(ground.scene["tags"]):
        corners = tag_corners(dict(tag, z=tag.get("z", ground.z)))
        # A radial polynomial can fold distant points back into the image.
        # Test intersection with the sensor's inverse rays in world space first.
        scale = (projection.center[2] - corners[0, 2]) / projection.height_agl
        if scale <= 0:
            continue
        field = projection.center[:2] + (footprint - projection.center[:2]) * scale
        xy = corners[:, :2]
        if (xy.max(axis=0) < field.min(axis=0)).any() or (xy.min(axis=0) > field.max(axis=0)).any():
            continue
        contour = field.astype(np.float32)
        inside = np.array([cv2.pointPolygonTest(contour, tuple(point), False) >= 0 for point in xy])
        if (not inside.any() and cv2.pointPolygonTest(xy.astype(np.float32), tuple(field[0]), False) < 0
                and next(_visible_runs(np.vstack((xy, xy[0])), field, []), None) is None):
            continue
        pixels = projection.project(corners)
        extent = np.array([projection.width, projection.height])
        inside &= ((pixels >= -0.5) & (pixels < extent - 0.5)).all(axis=1)
        covers = ground.covers + ground.tag_masks.get(index, [])
        occlusion = _tag_occlusion(xy, covers)
        label = {"id": tag["id"], "corners": [], "axes": [], "in_frame": bool(inside.all()),
                 "occlusion": occlusion, "visible": occlusion < 1.0}
        if index in ground.print_weight["tags"]:
            label["print_weight"] = ground.print_weight["tags"][index]
        tags.append(label)
        if not inside.all():
            # Never connect clipped corners into a false quadrilateral. Keep
            # their official indices even when the first corner is missing.
            label["visible_corners"] = [
                {"index": i, "pixel": pixels[i].tolist()} for i, ok in enumerate(inside)
                if ok and not any(cv2.pointPolygonTest(poly.astype(np.float32), tuple(xy[i]), False) >= 0
                                  for poly, _ in covers)
            ]
            continue
        center = corners.mean(axis=0)
        x = (corners[0] + corners[1]) / 2
        y = (corners[0] + corners[-1]) / 2
        z = center + np.array([0, 0, tag["size"] / 2])
        axes = projection.project([center, x, y, z])
        label["corners"] = pixels.tolist()
        if np.isfinite(axes).all():
            label["axes"] = axes.tolist()
    return tags


def _line_labels(projection, ground, footprint):
    labels = []
    masks = ground.paper_bounds + [polygon for polygon, _ in ground.covers]
    lower, upper = footprint.min(axis=0), footprint.max(axis=0)
    n = len(ground.paths)
    visible = np.all((ground.mark_lo[:n] <= upper) & (ground.mark_hi[:n] >= lower), axis=1)
    for index in np.flatnonzero(visible).tolist():
        path = ground.paths[index]
        width = ground.scene["lines"][index].get("width", DEFAULT_WIDTH)
        for points in _visible_runs(path, footprint, masks + ground.tape_masks.get(index, [])):
            xyz = np.column_stack((points, np.full(len(points), ground.z)))
            pixels = projection.project(xyz)
            if projection.d.any():
                # Limit the chord length of a curved raw-image edge without
                # oversampling every short piece of an already curved strip.
                lengths = np.linalg.norm(np.diff(pixels, axis=0), axis=1)
                counts = np.maximum(1, np.ceil(lengths / 48).astype(int))
                if counts.max() > 1:
                    dense = [np.linspace(a, b, n, endpoint=False)
                             for (a, b), n in zip(pairwise(xyz), counts, strict=True)]
                    xyz = np.vstack([*dense, xyz[-1]])
                    pixels = projection.project(xyz)
                    points = xyz[:, :2]
            labels.append({"index": index, "width": width, "points": points.tolist(),
                           "pixels": pixels.tolist(),
                           "length_m": float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())})
            if index in ground.print_weight["lines"]:
                labels[-1]["print_weight"] = ground.print_weight["lines"][index]
    return labels


def validate_effects(options):
    """Check the sensor model at configuration time and at standalone renders."""
    if not isinstance(options, dict):
        raise TypeError("video.effects 须为对象")
    for key, value in options.items():
        if key not in ("brightness", "noise_std", "blur_px", "blur_deg", "jpeg_quality"):
            raise ValueError(f"未知相机效果 {key}")
        if not isinstance(value, (float, int)) or isinstance(value, bool) or not math.isfinite(value):
            raise ValueError(f"相机效果 {key} 须为有限数")
        if key != "blur_deg" and value < 0:
            raise ValueError(f"相机效果 {key} 不能为负")
        if key == "jpeg_quality" and (not float(value).is_integer() or value > 100):
            raise ValueError("JPEG 质量须为整数 1～100，0 表示关闭")


def _noise(shape, seed):
    """Fill disjoint rows with a defined sequence independent of worker order."""
    noise = np.empty(shape, np.float32)

    def fill(item):
        index, rows = item
        generator = np.random.default_rng([seed, index])
        generator.standard_normal(rows.shape, dtype=np.float32, out=rows)

    with ThreadPoolExecutor(NOISE_STRIPES, thread_name_prefix="sensor-noise") as pool:
        list(pool.map(fill, enumerate(np.array_split(noise, NOISE_STRIPES))))
    return noise


def _effects(frame, options, seed):
    validate_effects(options)
    brightness = options.get("brightness", 1.0)
    noise = options.get("noise_std", 0)
    blur = options.get("blur_px", 0)
    if brightness != 1:
        frame = cv2.convertScaleAbs(frame, alpha=brightness)
    if blur > 0:
        angle = math.radians(options.get("blur_deg", 0))
        if blur > math.hypot(*frame.shape[:2]):
            raise ValueError("模糊长度超过整帧对角线")
        radius = math.ceil(blur / 2)
        kernel = np.zeros((2 * radius + 1, 2 * radius + 1), np.float32)
        delta = np.rint(blur / 2 * np.array([math.cos(angle), math.sin(angle)])).astype(int)
        cv2.line(kernel, tuple(radius - delta), tuple(radius + delta), 1.0)
        frame = cv2.filter2D(frame, -1, kernel / kernel.sum())
    if noise > 0:
        perturbation = _noise(frame.shape, seed)
        frame = cv2.addWeighted(frame, 1, perturbation, noise, 0, dtype=cv2.CV_8U)
    return frame


def _encode(frame, quality):
    ok, data = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise RuntimeError("JPEG 编码失败")
    return data


def _with_obstacles(ground, projection, t, footprint=None, *, labels_only=False):
    """Project opaque box silhouettes onto the ground, before lens distortion.

    A flat colour proxy models occlusion, independent of the desktop GLB materials.
    """
    boxes = ground.scene.get("world", {}).get("boxes")
    if not boxes or not projection.valid:
        return ground
    if footprint is None:
        footprint, _ = projection.footprint()
    if len(footprint) < 3:
        return ground
    eye = projection.center
    hull = np.vstack((eye[:2], footprint))
    lower, upper = hull.min(axis=0), hull.max(axis=0)
    near, far = lower, upper
    if labels_only:
        # A box can only occlude an annotation on rays between the eye and a
        # visible print. Distant parallel aisles otherwise span every rack.
        relevant = np.all((ground.mark_lo <= upper) & (ground.mark_hi >= lower), axis=1)
        if ground.raised_prints:
            relevant[len(ground.paths):] = True
        if not relevant.any():
            return ground
        near = np.maximum(lower, np.minimum(eye[:2], ground.mark_lo[relevant].min(axis=0)))
        far = np.minimum(upper, np.maximum(eye[:2], ground.mark_hi[relevant].max(axis=0)))
    covers = []
    for lo, hi in ground.nearby_boxes(np.r_[near, ground.z], np.r_[far, eye[2]], t):
        if lo[2] >= eye[2] or hi[2] <= ground.z:
            continue
        xy = np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]])
        # Only rays between the print plane and the camera can hide the floor.
        height = projection.height_agl
        z = np.array([max(lo[2], ground.z), min(hi[2], eye[2] - height * 1e-5)])
        scale = height / (eye[2] - z)
        projected = eye[:2] + (xy - eye[:2]) * scale[:, None, None]
        polygon = cv2.convexHull(projected.reshape(-1, 2).astype(np.float32)).reshape(-1, 2).astype(float)
        for axis in range(2):
            for sign, edge in ((1, lower[axis]), (-1, upper[axis])):
                if len(polygon) >= 3:
                    polygon = clip_polygon(polygon, sign * (polygon[:, axis] - edge))
        if len(polygon) >= 3:
            covers.append((polygon, (97, 111, 130)))
    if not covers:
        return ground
    layer = copy.copy(ground)
    layer.covers = ground.covers + covers
    return layer


class Renderer:
    """Use the physical calibration and the true pose only, never a corrected pose."""

    def __init__(self, scene, camera):
        self.ground = Ground(scene)
        self.scene = self.ground.scene
        self.camera = load_camera(camera)

    def _image(self, pose, t):
        projection = Projection(pose, self.camera, self.ground.z)
        return projection.frame(_with_obstacles(self.ground, projection, t))

    def prepare(self):
        """Build the immutable distortion map before the real-time stream starts."""
        camera = self.camera
        _lens(camera["width"], camera["height"], tuple(np.ravel(camera["K"])), tuple(camera["D"]))

    def render(self, pose, *, effects=None, seed=0, t=0.0):
        """Return a uint8 BGR frame, including one JPEG round trip if requested."""
        frame = self._image(pose, t)
        if effects is not None:
            frame = _effects(frame, effects, seed)
            if effects.get("jpeg_quality", 0):
                return cv2.imdecode(_encode(frame, effects["jpeg_quality"]), cv2.IMREAD_COLOR)
        return frame

    def jpeg(self, pose, *, effects=None, seed=0, t=0.0, timing=None, frame=None) -> bytes:
        """Encode once for the production MJPEG handoff without a decode/re-encode."""
        start = time.perf_counter()
        if frame is None:
            frame = self._image(pose, t)
        options = {} if effects is None else effects
        image = _effects(frame, options, seed)
        generated = time.perf_counter()
        data = _encode(image, options.get("jpeg_quality") or 95).tobytes()
        if timing is not None:
            timing.update(image_s=generated - start, jpeg_s=time.perf_counter() - generated)
        return data

    def map_image(self, bounds, width, height):
        """Project the same layers into a top-down map."""
        return self.ground.map_image(bounds, width, height)

    def annotations(self, pose, *, t=0.0):
        """Return geometric labels independent of blur, compression and detection."""
        projection = Projection(pose, self.camera, self.ground.z)
        footprint, clipped = projection.footprint()
        valid = len(footprint) >= 3
        ground = _with_obstacles(self.ground, projection, t, footprint, labels_only=True)
        return {"valid": valid, "footprint": footprint.tolist(), "footprint_clipped": clipped,
                "tags": _tag_labels(projection, ground, footprint) if valid else [],
                "lines": _line_labels(projection, ground, footprint) if valid else []}
