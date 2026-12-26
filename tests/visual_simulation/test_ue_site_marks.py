"""Independently decode the reusable prints shipped to the UE display scene."""

import hashlib
import zlib

import cv2
import numpy as np
import pytest

from visual_simulation.ground import tag_image
from visual_simulation.inspection_media.gimbal import _plate
from visual_simulation.ue.site_marks import export


@pytest.fixture(scope="module")
def library(tmp_path_factory):
    root = tmp_path_factory.mktemp("marks")
    path, digest = export(root)
    assert path == root / "site" / "marks.bin"
    data = path.read_bytes()
    assert hashlib.sha256(data).hexdigest() == digest
    assert data[:8] == b"FARMMK1\0"
    assert zlib.crc32(data[:-4]) == int.from_bytes(data[-4:], "little")
    with pytest.raises(FileExistsError):
        export(root)
    assert path.read_bytes() == data
    return data[8:-4]


def test_all_tag_cells_decode_with_physical_corner_order(library):
    """The upper left of a physical print is the detector's corner number two."""
    cells = np.unpackbits(np.frombuffer(library[:587 * 8], np.uint8), bitorder="big").reshape(587, 8, 8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    detector = getattr(cv2.aruco, "ArucoDetector", None)
    if detector:
        detect = detector(dictionary).detectMarkers
    else:
        # These prints are already binary. OpenCV 4.6 can return an extra inset
        # contour for the same code if it combines several threshold windows.
        params = cv2.aruco.DetectorParameters_create()
        params.adaptiveThreshWinSizeMax = params.adaptiveThreshWinSizeMin

        def detect(image):
            return cv2.aruco.detectMarkers(image, dictionary, parameters=params)

    for number, mark in enumerate(cells):
        paper = np.pad(mark, 1, constant_values=1).repeat(32, axis=0).repeat(32, axis=1) * 255
        expected = tag_image({"family": "tag36h11", "id": number})
        np.testing.assert_array_equal(cv2.cvtColor(paper, cv2.COLOR_GRAY2BGR), expected)
        corners, ids, _ = detect(paper)
        np.testing.assert_array_equal(ids, [[number]])
        np.testing.assert_allclose(corners[0][0], [[287, 287], [32, 287], [32, 32], [287, 32]], atol=.1)


def test_inspection_signs_reassembled_from_the_glyph_atlas(library):
    """Preserve the letter spacing, antialiasing and bottom indicator at each digit count."""
    atlas = cv2.imdecode(np.frombuffer(library[587 * 8:], np.uint8), cv2.IMREAD_COLOR)
    assert atlas.shape == (1280, 3840, 3)
    # The same boundaries are used by DisplayPlates at runtime.
    cuts = ((0, 170, 350), (0, 127, 213, 350), (0, 107, 172, 237, 350), (0, 94, 146, 198, 250, 350))
    for number in [*range(1, 121), 586, 999, 1000, 1092, 8347, 9999, 10000, 82056, 99999]:
        tag = f"{number:02}"
        row = len(tag) - 2
        y = 320 * row + 10
        image = np.empty((300, 350, 3), np.uint8)
        for i, digit in enumerate(tag):
            x = 384 * int(digit) + 17
            left, right = cuts[row][i:i + 2]
            image[:249, left:right] = atlas[y:y + 249, x + left:x + right]
        x = 384 * (number % 10) + 17
        image[249:] = atlas[y + 249:y + 300, x:x + 350]
        np.testing.assert_array_equal(image, _plate(number))
