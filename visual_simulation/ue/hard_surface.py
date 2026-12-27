"""Indexed hard-surface primitives for the UE presentation meshes.
Work in right-handed model space. Atlas coordinates include the GLB gutter.
"""

from functools import lru_cache

import numpy as np

from ..factory.textures import crop_palette

_TILES = {tile: np.array((i % 8, i // 8)) + .025 for i, tile in enumerate(crop_palette())}
_METALS = {"metal", "wire", "fan", "steel"}
# Local U and V axes for each pair of faces, preserving outward winding.
_X, _Y, _Z = np.eye(3)
_BOX_N = np.array([_X, -_X, _Y, -_Y, _Z, -_Z])
_BOX_U = np.array([_Y, -_Y, -_X, _X, _X, _X])
_BOX_V = np.array([_Z, _Z, _Z, _Z, _Y, -_Y])
_SQUARE = np.array([[0, 1], [1, 1], [1, 0], [0, 0]])
_BOX = (_BOX_N[:, None] + _BOX_U[:, None] * (2 * _SQUARE[:, :1] - 1)
        + _BOX_V[:, None] * (1 - 2 * _SQUARE[:, 1:])) * .5
_QUAD = np.array([0, 1, 2, 0, 2, 3], dtype="u4")
_BOX_INDICES = (_QUAD + np.arange(6, dtype="u4")[:, None] * 4).ravel()


def _unit(a):
    return a / np.linalg.norm(a, axis=-1, keepdims=True)


@lru_cache(maxsize=128)
def _grid(m, n):
    """Index quads on sweeps that include both vertices of the UV seam."""
    corner = np.arange(m * n, dtype="u4").reshape(m, n)[:-1, :-1].reshape(-1, 1)
    return (corner + np.array([0, n, n + 1, 0, n + 1, 1], "u4")).ravel()


class Mesh:
    """Collect untangled UV islands in the same 14-float layout as the GLB Rig."""

    def __init__(self, *, formed=False):
        self.vertices = []
        self.indices = []
        self.count = 0
        # Only rigid, full-hall fixtures may repurpose the deformation lever in UV2.
        self.formed = formed

    def add(self, xyz, normal, uv, tile, indices, *, kind=None, group=0, uv1=None, form=None):
        """Append local points with [0, 1] tile UVs. UV1.x identifies a rigid emitter circuit."""
        xyz = np.asarray(xyz)
        vertices = np.zeros((xyz.size // 3, 14), dtype="f4")
        vertices[:, :3] = xyz.reshape(-1, 3)
        vertices[:, 3:6] = np.broadcast_to(normal, xyz.shape).reshape(-1, 3)
        local_uv = np.broadcast_to(uv, (*xyz.shape[:-1], 2)).reshape(-1, 2)
        vertices[:, 6:8] = (_TILES[tile] + .95 * local_uv) / 8
        vertices[:, 8] = group
        if uv1 is not None:
            vertices[:, 8:10] = np.broadcast_to(uv1, (*xyz.shape[:-1], 2)).reshape(-1, 2)
        if self.formed and form is not None:
            vertices[:, 10:12] = np.broadcast_to(form, (*xyz.shape[:-1], 2)).reshape(-1, 2)
        vertices[:, 13] = (tile in _METALS) if kind is None else kind
        self.vertices.append(vertices)
        self.indices.append(np.asarray(indices, "u4").ravel() + self.count)
        self.count += len(vertices)

    def box(self, center, size, tile, *, kind=None):
        """Extrude six hard, separately mapped faces."""
        self.add(center + _BOX * size, _BOX_N[:, None], _SQUARE, tile, _BOX_INDICES, kind=kind)

    def quad(self, corners, tile, *, kind=None, group=0, uv=_SQUARE, form=None):
        """Append one or several quads, counter-clockwise from the lower left."""
        p = np.asarray(corners).reshape(-1, 4, 3)
        n = _unit(np.cross(p[:, 1] - p[:, 0], p[:, 3] - p[:, 0]))
        indices = _QUAD + np.arange(len(p), dtype="u4")[:, None] * 4
        self.add(p, n[:, None], uv, tile, indices, kind=kind, group=group, form=form)

    def tube(self, points, radius, tile, n=8, *, caps=True, kind=None):
        """Sweep one continuous round jacket with arc-length UVs and optional closed ends."""
        p = np.asarray(points, dtype=float)
        delta = np.diff(p, axis=0)
        lengths = np.r_[0, np.cumsum(np.linalg.norm(delta, axis=1))]
        axis = _unit(delta)
        axis = _unit(np.vstack((axis[0], axis[:-1] + axis[1:], axis[-1])))
        if np.array_equal(p[0], p[-1]):
            axis[0] = axis[-1] = _unit(axis[0] + axis[-1])
        reference = np.eye(3)[np.abs(axis).max(axis=0).argmin()]
        u = _unit(np.cross(axis, reference))
        v = np.cross(u, axis)
        angle = np.linspace(0, 2 * np.pi, n + 1)[None, :, None]
        normal = np.cos(angle) * u[:, None] + np.sin(angle) * v[:, None]
        xyz = p[:, None, :] + radius * normal
        uv = np.empty((*xyz.shape[:2], 2))
        uv[..., 0] = (lengths / lengths[-1])[:, None]
        uv[..., 1] = angle[..., 0] / (2 * np.pi)
        self.add(xyz, normal, uv, tile, _grid(*xyz.shape[:2]), kind=kind)
        if caps:
            fan = np.column_stack((np.zeros(n - 2, "u4"), np.arange(1, n - 1), np.arange(2, n)))
            disc = .5 + .5 * np.column_stack((np.cos(angle).ravel()[:-1], np.sin(angle).ravel()[:-1]))
            self.add(xyz[0, :-1], -axis[0], disc, tile, fan, kind=kind)
            self.add(xyz[-1, :-1], axis[-1], disc, tile, fan[:, ::-1], kind=kind)

    def finish(self):
        """Return little-endian contiguous Rig buffers."""
        return np.concatenate(self.vertices), np.concatenate(self.indices)
