"""FCU-centred geometry for the SITL truth adapter and independent scoring.

Poses are [east, north, up, roll, pitch, yaw] in m and rad. Rotations
map FLU into ENU. ROS quaternions use x,y,z,w, ArduPilot uses w,x,y,z.
"""

from math import asin, atan2, cos, hypot, pi, sin

import numpy as np


def wrap(angle):
    """Signed shortest angular difference (also works on numpy arrays)."""
    return (angle + pi) % (2 * pi) - pi


def mount_transform(pose, mount):
    """Compose ENU <- FCU <- mount once for sensor projection and physical clearance."""
    if np.shape(pose) != (6,) or not np.isfinite(pose).all():
        raise ValueError("位姿需要有限的 [x, y, z, roll, pitch, yaw]，角度用弧度")
    sr, sp, sy = np.sin(pose[3:])
    cr, cp, cy = np.cos(pose[3:])
    rotation = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                         [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                         [-sp, cp * sr, cp * cr]])
    mount = np.asarray(mount)
    return rotation @ mount[:3, :3], pose[:3] + rotation @ mount[:3, 3]


def rpy(x, y, z, w):
    """Intrinsic ZYX angles from a quaternion, allowing for JSON rounding."""
    norm = hypot(x, y, z, w)
    if not 0.999 < norm < 1.001:
        raise ValueError("invalid unit quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return [
        atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))),
        atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    ]


def quaternion(roll, pitch, yaw):
    """FLU to ENU, returned as ROS x,y,z,w."""
    cr, cp, cy = cos(roll / 2), cos(pitch / 2), cos(yaw / 2)
    sr, sp, sy = sin(roll / 2), sin(pitch / 2), sin(yaw / 2)
    return [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]


def fcu_velocity(pose, velocity):
    """Project a world velocity onto the FCU forward, left and up axes."""
    roll, pitch, yaw = pose[3:6]
    cr, cp, cy = cos(roll), cos(pitch), cos(yaw)
    sr, sp, sy = sin(roll), sin(pitch), sin(yaw)
    vx, vy, vz = velocity
    x, y = cy * vx + sy * vy, -sy * vx + cy * vy
    x, z = cp * x - sp * vz, sp * x + cp * vz
    return [x, cr * y + sr * z, -sr * y + cr * z]


def from_sitl(packet, origin=(0.0, 0.0, 0.0)):
    """Convert native JSON FDM home-relative NED/FRD without any EKF data."""
    north, east, down = packet["position"]
    vn, ve, vd = packet["velocity"]
    wx, wy, wz = packet["imu"]["gyro"]
    w, x, y, z = packet["quaternion"]
    roll, pitch, heading = rpy(x, y, z, w)
    return (
        [origin[0] + east, origin[1] + north, origin[2] - down, roll, -pitch, wrap(pi / 2 - heading)],
        [ve, vn, -vd],
        [wx, -wy, -wz],
    )


def rotate_xy(point, yaw):
    """Rotate a point or a free vector, without translation."""
    x, y = point[:2]
    c, s = cos(yaw), sin(yaw)
    return [c * x - s * y, s * x + c * y]


def extnav_pose(raw, offset, correction=None):
    """Expected final pose for scoring. An active identity is a valid correction."""
    x, y, z, roll, pitch, yaw = raw
    if correction is None:
        return [x + offset[0], y + offset[1], z + offset[2], roll, pitch, yaw]
    tx, ty, angle = correction
    u, v = rotate_xy(raw, angle)
    return [u + tx, v + ty, z + offset[2], roll, pitch, wrap(yaw + angle)]


def true_correction(bias, offset):
    """Inverse of raw = R(bias.yaw) * truth + bias.xy - offset.xy."""
    dx, dy, yaw = bias
    return [*rotate_xy([offset[0] - dx, offset[1] - dy], -yaw), -yaw]


def leg_progress(points, index, position):
    """Project a reference onto its directed leg, including the return flight."""
    if not 0 <= index < len(points):
        return None
    if index == 0:
        return 1.0
    a, b = points[index - 1 : index + 1]
    v = np.array([b[k] - a[k] for k in ("x", "y", "z")])
    d = v @ v
    if d == 0:
        return 1.0
    rel = np.array(position[:3]) - [a[k] for k in ("x", "y", "z")]
    return min(1.0, max(0.0, float((rel @ v) / d)))
