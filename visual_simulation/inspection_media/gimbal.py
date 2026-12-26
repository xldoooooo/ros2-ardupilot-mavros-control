"""CPU projection of the warehouse boxes and numbered inspection plates.

This pinhole camera is independent of the downward sensor and algorithm map.
Its FLU mounting rotation and translation are applied once at exposure time.
"""

import math

import cv2
import numpy as np

from ..camera import camera_transform
from ..geometry import boxes_at

WIDTH, HEIGHT = 1920, 1080  # Physical gimbal pixels, independent of Qt.
FPS = 30                    # Sampled on the SITL source clock.
_NEAR = 0.01                # Clip faces crossing the optical centre (m).
_GLARE = 235                # Saturated number panels keep their perimeter above this level.


def _plate(number):
    """Make a physical printed label. All readable text moves with the surface."""
    board = np.full((300, 350, 3), (230, 240, 246), np.uint8)
    cv2.rectangle(board, (5, 5), (345, 295), (64, 46, 35), 12)
    cv2.rectangle(board, (11, 11), (338, 84), (142, 84, 21), -1)
    cv2.putText(board, 'INSPECTION', (28, 62), cv2.FONT_HERSHEY_DUPLEX, 1.4,
                (245, 251, 255), 2, cv2.LINE_AA)
    text = str(number).zfill(2)
    font = cv2.FONT_HERSHEY_DUPLEX
    scale = min(5, 13 / len(text))
    length = cv2.getTextSize(text, font, scale, 9)[0][0]
    cv2.putText(board, text, ((350 - length) // 2, 224), font, scale, (60, 51, 39), 9, cv2.LINE_AA)
    for i in range(10):
        color = (16, 117, 235) if str(i) == text[-1] else (89, 77, 68)
        cv2.rectangle(board, (30 + i * 30, 249), (50 + i * 30, 270), color, -1)
    return board


def _face(center, size, normal, sign):
    """Return four corners of an axis-aligned box face."""
    u, v = [axis for axis in range(3) if axis != normal]
    corners = np.tile(center, (4, 1))
    corners[:, normal] += sign * size[normal] / 2
    corners[:, u] += np.array([-1, 1, 1, -1]) * size[u] / 2
    corners[:, v] += np.array([1, 1, -1, -1]) * size[v] / 2
    return corners


def _near_clip(poly):
    """Clip in camera space so a rear corner cannot flip across the image."""
    if min(poly[:, 2]) >= _NEAR:
        return poly
    result = []
    for a, b in zip(np.roll(poly, 1, axis=0), poly):
        if (a[2] < _NEAR) != (b[2] < _NEAR):
            result.append(a + (b-a) * ((_NEAR-a[2]) / (b[2]-a[2])))
        if b[2] >= _NEAR:
            result.append(b)
    return np.asarray(result)


def _rack_details(box):
    """Add beams and cartons on the two long faces, inside the rack footprint."""
    x, y, z = box['center']
    w, d, h = box['size']
    if w < 1:
        return
    left, bottom = x-w/2, z-h/2
    for side in (-1, 1):
        front = y + d/2 * side
        for level in range(math.ceil(h / 0.5)):
            floor = bottom + level * 0.5
            if floor + 0.47 > bottom + h:
                break
            yield [x, front, floor + 0.03], [w, 0, 0.06], (37, 110, 210)
            for column in range(int(w / 0.72)):
                cx = left + (column + 0.5) * 0.72
                tint = (column * 13 + level * 29) % 35
                yield [cx, front, floor + 0.265], [0.68, 0, 0.395], (91+tint, 132+tint, 165+tint)
                yield [cx, front, floor + 0.265], [0.06, 0, 0.395], (133, 177, 207)
        for column in range(int(w / 2.16)+1):
            yield [left + column*2.16, front, z], [0.08, 0, h], (128, 85, 32)


class Gimbal:
    """Render the declared metric world as seen from an actual exposure pose."""

    def __init__(self, world):
        if not world.get("targets"):
            raise ValueError("云台巡检需要独立的三维目标")
        mount = world["cameras"]["gimbal"]
        yaw_pose = [*mount["offset"], *np.radians(mount["rpy_deg"])]
        axes, offset = camera_transform(yaw_pose, np.eye(4))
        self.mount = np.eye(4)
        # Optical right/down/forward expressed in FLU.
        self.mount[:3, :3] = axes @ np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
        self.mount[:3, 3] = offset
        f = WIDTH / (2 * math.tan(math.radians(mount["hfov_deg"]) / 2))
        self.k = np.array([[f, 0, WIDTH/2], [0, f, HEIGHT/2], [0, 0, 1]])
        self.faces, self.layers, self.dynamic = [], [], []
        signs = []
        for box in world["boxes"]:
            start = len(self.faces)
            center = np.array(box["center"], dtype=float)
            size = np.array(box["size"])
            for axis in range(3):
                for sign in (-1, 1):
                    self.faces.append(_face(center, size, axis, sign))
                    signs.append(sign)
                    self.layers.append(((88+axis*12, 80+axis*12, 70+axis*12), None, None))
            if box.get("kind") == "rack":
                for xyz, extent, color in _rack_details(box):
                    self.faces.append(_face(xyz, extent, 1, 1))
                    signs.append(1 if xyz[1] > center[1] else -1)
                    self.layers.append((color, None, None))
            if "active_s" in box or "velocity_m_s" in box:
                self.dynamic.append((box, slice(start, len(self.faces))))
        for target in world["targets"]:
            self.faces.append(_face(np.array(target["center"], float), target["size"], 1, -1))
            self.layers.append(((50, 60, 70), _plate(target["id"]), target["id"]))
            signs.append(-1)
        self.faces = np.array(self.faces)
        self.signs = np.array(signs)
        self.axes = np.ptp(self.faces, axis=1).argmin(axis=1)
        self.positions = self.faces[np.arange(len(self.faces)), 0, self.axes]

    def intrinsics(self):
        """A rectilinear synthetic lens, never the stored field calibration."""
        return {'image_width': WIDTH, 'image_height': HEIGHT, 'distortion_model': "plumb_bob",
                    'camera_matrix': {"data": self.k.ravel().tolist()},
                    'distortion_coefficients': {"data": [0.0] * 5}}

    def render(self, pose, t=0.0):
        """Project geometry and return BGR plus target centres visible after occlusion."""
        rotation, origin = camera_transform(pose, self.mount)
        relative = self.faces - origin
        distances = self.positions - origin[self.axes]
        for box, section in self.dynamic:
            current = boxes_at([box], t)
            if current:
                change = np.subtract(current[0]["center"], box["center"])
                relative[section] += change
                distances[section] += change[self.axes[section]]
            else:
                distances[section] = 0  # Discard every face of an inactive obstacle.
        faces = relative @ rotation @ self.k.T
        x, y, depth = faces.transpose(2, 0, 1)
        visible = ((depth >= _NEAR).any(1) & (x >= 0).any(1) & (y >= 0).any(1)
                   & (x < WIDTH*depth).any(1) & (y < HEIGHT*depth).any(1))
        visible &= self.signs * distances < 0
        order = np.flatnonzero(visible)
        # Stable coplanar order keeps printed rack details on their backing face.
        # For long racks the projected *mean* depth depends on FCU yaw and
        # can incorrectly move the backing ahead of its printed plates.
        distance = np.abs(distances[order])
        order = order[np.argsort(-distance, kind="stable")]
        frame = np.full((HEIGHT, WIDTH, 3), 201, np.uint8)
        targets = {}
        for i in order:
            face = _near_clip(faces[i])
            if len(face) < 3:
                continue
            xy = np.asarray(face[:, :2] / face[:, 2:], np.float32)
            polygon = np.rint(xy).astype(np.int32)
            # A nearer opaque polygon hides the centre even if a plate edge remains.
            for key, point in tuple(targets.items()):
                if cv2.pointPolygonTest(polygon, point, False) >= 0:
                    del targets[key]
            color, texture, number = self.layers[i]
            if texture is None or min(depth[i]) < _NEAR:
                cv2.fillConvexPoly(frame, polygon, color, lineType=cv2.LINE_AA)
                continue
            src = np.float32([[0, 0], [349, 0], [349, 299], [0, 299]])
            x0, y0 = np.maximum(0, polygon.min(axis=0))
            x1, y1 = np.minimum((WIDTH, HEIGHT), polygon.max(axis=0)+1)
            if x1 <= x0 or y1 <= y0:
                continue
            transform = cv2.getPerspectiveTransform(src, np.float32(xy - [x0, y0]))
            cv2.warpPerspective(texture, transform, (int(x1-x0), int(y1-y0)), dst=frame[y0:y1, x0:x1],
                                borderMode=cv2.BORDER_TRANSPARENT)
            a, b, c = face.mean(axis=0)
            if 0 <= a < WIDTH*c and 0 <= b < HEIGHT*c:
                targets[number] = (float(a/c), float(b/c))
        return frame, targets


def panel_masks(gray, *, measure=False):
    """Separate white print from the blue header under both dim and bright LEDs."""
    split, global_mask = cv2.threshold(gray, 0, 255, cv2.THRESH_OTSU)
    # In a dark aisle, Otsu can merge the banner with the paper while the
    # highlight mask loses the paper entirely. Try the intervening light band.
    base = int(split) + 1
    middle = (base + _GLARE) // 2
    # For a known visible panel a stray bright header pixel can bias its box.
    levels = (middle, base, _GLARE) if measure else (base, _GLARE, middle)
    for level in dict.fromkeys(levels):
        yield global_mask if level == base else cv2.inRange(gray, level, 255)


class PlateReader:
    """Read physical number panels from the actual camera pixels, without target poses."""

    def __init__(self, targets):
        # White number panel inside each physical print, excluding the blue banner.
        self.templates = {item["id"]: cv2.resize(cv2.cvtColor(_plate(item["id"])[84:283, 12:338],
                                                              cv2.COLOR_BGR2GRAY), (50, 31))
                          for item in targets}
        if self.templates:
            self._ids = tuple(self.templates)
            bank = np.array(list(self.templates.values()), dtype=np.float32).reshape(len(self._ids), -1)
            bank -= bank.mean(axis=1, keepdims=True)
            self._unit = bank / np.linalg.norm(bank, axis=1, keepdims=True)

    def detect(self, jpeg):
        """Use a half-resolution decode at checkpoints so three-digit panels stay legible."""
        gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_2)
        if gray is None:
            raise ValueError("抓拍原片不可解码")
        return self.visible(gray, scale=2)

    def visible(self, gray, scale=4):
        """Score actual printed digits in the image, without projected target truth."""
        if not self.templates:
            return {}
        for mask in panel_masks(gray):
            if found := self._plates(gray, mask):
                return {number: (center * scale).tolist() for number, center in found.items()}
        return {}

    def _plates(self, gray, mask):
        """Rectify convex panels and check the actual ink against the same templates."""
        found = {}
        dst = np.float32([[0, 0], [49, 0], [49, 30], [0, 30]])
        for contour in cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[0]:
            if cv2.contourArea(contour) < 50 * 31 / 4:
                continue  # Less than half of the reference's linear resolution.
            quad = cv2.approxPolyDP(contour, cv2.arcLength(contour, True) * 0.025, True).reshape(-1, 2)
            if len(quad) != 4 or not cv2.isContourConvex(quad):
                continue
            center = quad.mean(axis=0)
            x, y = (quad - center).T
            pixels = np.float32(quad[np.argsort(np.arctan2(y, x))])
            patch = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(pixels, dst), (50, 31))
            # Every candidate has the same patch norm. Rank all centred templates
            # in one pass, then apply the original OpenCV test to the winner.
            ink = patch.ravel().astype(np.float32)
            ink -= ink.mean()
            best = self._ids[np.argmax(np.einsum("ij,j->i", self._unit, ink))]
            score = cv2.matchTemplate(patch, self.templates[best], cv2.TM_CCOEFF_NORMED)[0, 0]
            # The ten baseline prints scored 0.65..0.90, unrelated quads at most 0.03.
            if score > 0.5:
                found[best] = center
        return found
