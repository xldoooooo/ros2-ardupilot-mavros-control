"""Per-instance projection and optical transfer before noise or JPEG encoding.

All rays use the final optical-to-ENU pose. The aperture model is a thin-lens
depth approximation, not a calibration of the body, lens or greenhouse lamps.
"""

import cv2
import numpy as np

from ..camera import _lens

# OpenGL clipping distances in metres. The depth reconstruction uses the same pair.
NEAR, FAR = .01, 150.
DEFAULT_EXPOSURE_US = 8333.333  # Reference exposure of the original factory renderer.
FILM_WIDTH_M = .0064  # Assumed active width only for the optional defocus approximation.


def clip_matrix(axes, center, k, width, height):
    """Map ENU metres to the GL clip volume with OpenCV pixel-centre convention."""
    view = np.eye(4)
    view[:3, :3] = axes.T
    view[:3, 3] = -axes.T @ center
    clip = np.array([
        [2*k[0, 0]/width, 0, (2*k[0, 2]+1)/width-1, 0],
        [0, 2*k[1, 1]/height, (2*k[1, 2]+1)/height-1, 0],
        [0, 0, (FAR+NEAR)/(FAR-NEAR), -2*NEAR*FAR/(FAR-NEAR)],
        [0, 0, 1, 0],
    ])
    return clip @ view


def _response(camera):
    """Approximate exposure and chromatic adaptation in linear light, relative to D65."""
    # Three effective BGR wavelengths. The fixed spectral terms cancel in the ratio.
    c2 = .01438777  # Second radiation constant, m K.
    wave = np.array([460., 550., 610.]) * 1e-9
    base_ev = -7.9 if camera["profile_id"] == "refresh" else -8.65
    with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
        wb = np.expm1(c2 / (wave * camera["white_balance_k"])) / np.expm1(c2 / (wave * 6500))
        exposure = camera["exposure_us"] / DEFAULT_EXPOSURE_US * np.exp2(camera.get("reference_ev", base_ev) - base_ev)
        gain = exposure * camera["gain"] * wb / wb[1]
    if not np.isfinite(gain).all() or not np.all(gain > 0):
        raise ValueError(f"{camera['camera_id']} 的曝光或色温超出模型范围")
    if np.all(gain == 1):
        return None
    values = np.arange(256)[:, None, None] * gain ** (1 / 2.2)
    return np.clip(np.rint(values), 0, 255).astype(np.uint8)


class Lens:
    """An immutable output grid and its overscanned source, shared across frames."""

    def __init__(self, camera):
        self.width, self.height = camera["width"], camera["height"]
        self.k = np.asarray(camera["K"], dtype=float)
        self.d = np.asarray(camera["D"], dtype=float)
        if camera["output_mode"] == "rectified" and self.d.any():
            raise ValueError(f"{camera['camera_id']} 校正输出的有效 D 必须为零")
        # Reuse the calibrated OpenCV inverse lens. Widen the source frustum instead of
        # clamping raw corner rays to the edges of an undersized rectified frame.
        self.source_k, self.w, self.h, self.maps = _lens(
            self.width, self.height, tuple(self.k.flat), tuple(self.d)
        )
        self.response = _response(camera)
        self.aperture = camera["aperture"]
        self.focus = camera["focus_m"]
        active_width = camera["sensor_width_mm"] * .001 if "sensor_width_mm" in camera else FILM_WIDTH_M
        self.focal = self.k[0, 0] * active_width / self.width
        if self.aperture and self.focus <= self.focal:
            raise ValueError(f"{camera['camera_id']} 对焦距离须大于薄透镜焦距")

    def transfer(self, image, depth=None):
        """Apply optional defocus, a single distortion pass and the sensor response."""
        if self.aperture:
            image = self._defocus(image, depth)
        if self.maps:
            image = cv2.remap(image, *self.maps, cv2.INTER_LINEAR)
        if self.response is not None:
            image = cv2.LUT(image, self.response)
        return image

    def _defocus(self, image, depth):
        """Approximate the circle of confusion from raster depth, before lens distortion."""
        inv_z = 1 / NEAR + depth * (1 / FAR - 1 / NEAR)
        diameter = self.k[0, 0] * self.focal / (self.aperture * (self.focus - self.focal))
        # A uniform disc of diameter d has one-axis standard deviation d/4.
        sigma = abs(1 - self.focus * inv_z) * (diameter / 4)
        result = image.copy()
        # Select a blur level per pixel. The finite pyramid caps extreme macro defocus.
        for level in (1, 2, 4, 8, 16):
            mask = sigma >= level * .75
            if not np.any(mask):
                break
            blurred = cv2.GaussianBlur(image, (0, 0), level)
            cv2.copyTo(blurred, mask.view(np.uint8), result)
        return result
