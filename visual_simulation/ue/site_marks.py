"""Build the portable marker library used by the map editor and the display scene.

Run `python -B -m visual_simulation.ue.site_marks --output <data>` after site_art.
Ship <data>/site/marks.bin alongside the slab textures. The first eight bytes are
FARMMK1 plus NUL. Next come 587 upright 8x8 tag36h11 prints from ground.tag_image
(OpenCV's AprilTag dictionary), then a PNG atlas of inspection_media.gimbal._plate
glyphs and a little-endian CRC32 of all preceding bytes. Defects are evaluated
on the editable physical object, so clean and damaged maps use the same file.
"""

import argparse
import hashlib
from pathlib import Path
import zlib

import cv2
import numpy as np

from visual_simulation.ground import tag_image
from visual_simulation.inspection_media.gimbal import _plate
from visual_simulation.scene import TAG_FAMILIES


MAGIC = b"FARMMK1\0"
TAG_COUNT = TAG_FAMILIES["tag36h11"]
TILE_WIDTH = 384
TILE_HEIGHT = 320


def _marker_cells():
    """One byte per row, high bit at the left. Omit the one-cell white margin."""
    cells = np.empty((TAG_COUNT, 8, 8), dtype=np.uint8)
    for index in range(TAG_COUNT):
        # Use the same 180-degree orientation correction as the physics renderer.
        image = tag_image({"family": "tag36h11", "id": index})
        cells[index] = image[48:288:32, 48:288:32, 0]
        control = np.pad(cells[index], 1, constant_values=255)
        if not np.array_equal(np.repeat(np.repeat(control, 32, axis=0), 32, axis=1), image[:, :, 0]):
            raise ValueError(f"tag36h11 {index} differs from the project print")
    return np.packbits(cells, axis=-1, bitorder="big").tobytes()


def _plate_atlas():
    """Ten repeated-digit prints per number length. UE selects strips per digit."""
    atlas = np.empty((4 * TILE_HEIGHT, 10 * TILE_WIDTH, 3), dtype=np.uint8)
    for length in range(2, 6):
        for digit in range(10):
            image = _plate(str(digit) * length)
            x = digit * TILE_WIDTH
            y = (length - 2) * TILE_HEIGHT
            # Repeat the frame into an atlas gutter so oblique mips cannot sample a neighbour.
            atlas[y:y+TILE_HEIGHT, x:x+TILE_WIDTH] = cv2.copyMakeBorder(
                image, 10, 10, 17, 17, cv2.BORDER_REPLICATE)
    ok, png = cv2.imencode(".png", atlas, [cv2.IMWRITE_PNG_COMPRESSION, 6])
    if not ok:
        raise ValueError("Could not encode plate atlas")
    return png.tobytes()


def export(output: Path):
    """Deliver only this generated dictionary. Never replace a published library."""
    path = output / "site" / "marks.bin"
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = MAGIC + _marker_cells() + _plate_atlas()
    binary = payload + zlib.crc32(payload).to_bytes(4, "little")
    with path.open("xb") as stream:
        stream.write(binary)
    return path, hashlib.sha256(binary).hexdigest()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path, help="UE data root")
    path, sha256 = export(parser.parse_args().output)
    print(f"{sha256}  {path}")
