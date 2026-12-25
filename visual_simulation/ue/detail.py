"""One interpolating subdivision pass on fruit skins and their five sepals.

This changes presentation meshes only. Original vertices, UV seams, pivots
and organ indices are kept for replay, while the physics rig stays untouched.
"""

import numpy as np

from ..factory.rig import SURFACES


def _midpoints(vertices, triangles, roots, axes):
    """Share a curved midpoint across adjoining triangles, respecting UV splits."""
    pairs = np.stack((triangles, np.roll(triangles, -1, axis=1)), axis=-1).reshape(-1, 2)
    _, first, inverse, counts = np.unique(
        np.sort(pairs, axis=1), axis=0, return_index=True, return_inverse=True, return_counts=True
    )
    # Use directed edges for the outer sepal curl. Skin interpolation is symmetric
    # so the two sides of a duplicated atlas seam stay exactly coincident.
    a, b = vertices[pairs[first]].transpose(1, 0, 2)
    mid = (a + b) * 0.5
    edge = b[:, :3] - a[:, :3]
    na, nb = a[:, 3:6], b[:, 3:6]
    # Midpoint of a cubic Bezier edge with each handle in its end tangent plane.
    mid[:, :3] += (nb * (edge * nb).sum(axis=1, keepdims=True)
                   - na * (edge * na).sum(axis=1, keepdims=True)) / 8

    sepal = mid[:, 13] == SURFACES.index("Canopy")
    margin = sepal & (counts == 1)
    rib = sepal & (counts == 2)
    normal = mid[:, 3:6]
    length = np.linalg.norm(edge, axis=1, keepdims=True)
    outside = np.cross(edge[margin], normal[margin])
    # Round the diamond edges and arch the midrib slightly above the blade.
    mid[margin, :3] += outside * 0.12
    mid[rib, :3] += normal[rib] * length[rib] * 0.04
    normal[margin] += 0.14 * outside / length[margin]
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)

    # The curved point has a different first-order twist arm from a linear midpoint.
    joint = mid[:, 8].astype(int)
    mid[:, 10:13] = np.cross(axes[joint], mid[:, :3] - roots[joint])
    return mid, (len(vertices) + inverse.reshape(-1, 3)).astype("<u4")


def fruit_meshes(hall):
    """Refine each shared prototype once. Leave stems, leaves and flowers alone."""
    meshes = list(hall.meshes)
    done = set()
    for part in hall.parts:
        if not part.count or part.mesh in done:
            continue
        done.add(part.mesh)
        vertices, indices = meshes[part.mesh]
        organs = hall.organs[part.begin:part.begin + part.count]
        fruit = np.array([o[0] == "fruit" for o in organs])
        # Only the skin and calyx are fully weighted on a fruit organ. Stem
        # triangles include at least one vertex below unit weight.
        faces = indices.reshape(-1, 3)
        attached = fruit[vertices[:, 8].astype(int)] & (vertices[:, 9] == 1)
        selected = attached[faces].all(axis=1)
        if not selected.any():
            continue
        roots = np.float32([o[1] - part.center for o in organs])
        axes = np.float32([o[2] - part.center for o in organs]) - roots
        axes /= np.maximum(np.linalg.norm(axes, axis=1, keepdims=True), 1e-8)

        triangles = faces[selected]
        points, edges = _midpoints(vertices, triangles, roots, axes)
        a, b, c = triangles.T
        ab, bc, ca = edges.T
        children = np.array([[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]])
        meshes[part.mesh] = (
            np.vstack((vertices, points)),
            np.concatenate((faces[~selected].ravel(), children.transpose(2, 0, 1).ravel())),
        )
    return meshes
