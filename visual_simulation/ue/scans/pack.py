"""Rebuild the aligned texture strips from CC0 maps and public-domain zinc detail.

Optional maintenance tool. The exporter reads only the packed images.
"""

import argparse
from pathlib import Path
from zipfile import ZipFile

import cv2
import numpy as np

# Leaf edges and hand-marked central veins in the original 2K masks. There
# is no assumption that the left and right halves are equally wide.
BLADES = (
    ("024", 95, 594, 42, 621, (345, 347, 351, 350, 351, 353, 352, 352, 352, 354, 357)),
    ("024", 1474, 1945, 49, 611, (1705, 1710, 1702, 1702, 1697, 1696, 1699, 1700, 1701, 1700, 1696)),
    ("024", 799, 1250, 37, 597, (1022, 1020, 1018, 1017, 1015, 1018, 1020, 1023, 1024, 1024, 1024)),
    ("024", 108, 572, 740, 1284, (355, 356, 351, 352, 355, 353, 352, 349, 343, 339, 336)),
    ("022", 212, 582, 100, 774, (368, 369, 373, 376, 375, 373, 370, 368, 366, 361, 360)),
)
SIDE = 512  # The same sampling density as a UE atlas slot, before its gutters.


def _blade(folder, name, left, right, top, bottom, spine):
    """Resample each half of a leaf from midrib to margin, excluding the petiole."""
    stem = f"LeafSet{name}_2K-JPG"
    with ZipFile(folder / f"{stem}.zip") as archive:
        def read(layer, flag=cv2.IMREAD_GRAYSCALE):
            stream = archive.read(f"{stem}_{layer}.jpg")
            return cv2.imdecode(np.frombuffer(stream, "u1"), flag)[top:bottom, left:right]

        mask = read("Opacity") > 127
        if not mask.any(axis=1).all():
            raise ValueError("Leaf selection crosses a gap")
        low = mask.argmax(axis=1) + 3
        high = mask.shape[1] - 4 - mask[:, ::-1].argmax(axis=1)
        row = np.linspace(0, len(low) - 1, SIDE, dtype="f4")
        center = np.interp(row, np.linspace(0, len(low) - 1, len(spine)), spine) - left
        dx = np.linspace(-1, 1, SIDE)
        lo = np.interp(row, np.arange(len(low)), low)
        hi = np.interp(row, np.arange(len(low)), high)
        pos = center[:, None] + np.where(dx < 0, (center - lo)[:, None], (hi - center)[:, None]) * dx

        def project(layer, flag=cv2.IMREAD_GRAYSCALE):
            return cv2.remap(read(layer, flag), pos.astype("f4"), np.broadcast_to(row[:, None], pos.shape),
                             cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)

        return (project("Color", cv2.IMREAD_COLOR), project("Displacement"), project("Roughness"))


def _patch(folder, name, x, y, side):
    """Crop at the size of a single pot or equipment panel."""
    def read(layer, flag=cv2.IMREAD_GRAYSCALE):
        data = cv2.imread(str(folder / f"{name}_{layer}_4k.jpg"), flag)
        return cv2.resize(data[y:y + side, x:x + side], (SIDE, SIDE), interpolation=cv2.INTER_AREA)

    return read("diff", cv2.IMREAD_COLOR), read("disp"), read("rough")


def _coir(folder):
    """Preserve the 312.5 mm substrate scale of the original soil swatch."""
    stem = "Ground048_2K-JPG"
    with ZipFile(folder / f"{stem}.zip") as archive:
        def read(layer, flag=cv2.IMREAD_GRAYSCALE):
            stream = archive.read(f"{stem}_{layer}.jpg")
            data = cv2.imdecode(np.frombuffer(stream, "u1"), flag)[719:1176, 692:1149]
            return cv2.resize(data, (SIDE, SIDE), interpolation=cv2.INTER_CUBIC)

        return read("Color", cv2.IMREAD_COLOR), read("Displacement"), read("Roughness")


def _equipment(folder):
    """Separate the zinc and polymer finishes from the relief of the scanned objects."""
    def channel(name, layer, resolution):
        return cv2.imread(str(folder / f"{name}_{layer}_{resolution}.jpg"), cv2.IMREAD_GRAYSCALE)

    def residual(patch, scale, axis):
        block = patch.astype("f4")
        return scale * (block - block.mean(axis=axis, keepdims=True))

    def encode(tone, rough, height, width):
        # Encode signed deviations about 128. Keep the steel and PVC colours independent.
        data = np.clip(np.dstack((tone, rough, height)) + 128, 0, 255).astype("u1")
        return cv2.resize(data, (width, SIDE // 2), interpolation=cv2.INTER_AREA)

    # The photograph is used only for crystal boundaries. Exclude tie holes,
    # reject glare, and never copy a photographic highlight into base colour.
    photo = cv2.imread(str(folder / "Galvanized_surface.jpg"), cv2.IMREAD_GRAYSCALE)[239:417, 93:812]
    crystal = cv2.bilateralFilter(np.minimum(photo, 135), 11, 13, 5).astype("f4")
    boundary = np.minimum(np.hypot(*np.gradient(crystal)), 12)
    steel = [channel("corrugated_iron_02", layer, "8k") for layer in ("diff", "rough", "disp")]
    samples = []
    # Sample the zinc slightly wider than the target to match the finer
    # spangles on the rack. The painted channel uses its measured width.
    for i, (x, y, w, h) in enumerate(((1096, 4030, 324, 404), (1096, 4552, 324, 404),
                                      (834, 4024, 324, 404), (6710, 5614, 668, 303))):
        # Subtract the vertical profile of the roof sheet, including the corrugation.
        tone, rough, height = [residual(im[y:y + h, x:x + w], gain, 0)
                               for im, gain in zip(steel, (11, 2.1, 12), strict=True)]
        if i < 3:
            # The source's ~5 mm grains measure about 40 px in this part of the plate.
            u, v = np.meshgrid(np.arange(w, dtype="f4"), np.arange(h, dtype="f4"))
            edge = cv2.remap(boundary, 2.64 * u + 113 * i + 0.37 * v, 2.64 * v - 0.33 * u,
                             cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT_101)
            rough += 3 * edge
            height -= 2 * edge
        samples.append(encode(tone, rough, height, SIDE // 2))
    zinc = np.vstack((np.hstack(samples[:2]), np.hstack(samples[2:])))
    # Two 240 × 85 mm areas between the horizontal stiffeners on the tank.
    plastic = [channel("weathered_pvc_tank", layer, "2k") for layer in ("diff", "rough", "disp")]
    pvc = []
    for x, y in ((100, 1120), (290, 275)):
        channels = [residual(im[y:y + 177, x:x + 499], gain, 1)
                    for im, gain in zip(plastic, (9, 14, 4), strict=True)]
        pvc.append(encode(*channels, SIDE))
    return np.vstack((zinc, *pvc))


def pack(folder, output):
    """Align atlas channels and resample the floor to 336 pixels per metre."""
    surfaces = [_blade(folder, *args) for args in BLADES]
    surfaces += [_patch(folder, "farm_soil", 1220, 1260, 640),
                 _patch(folder, "rusty_metal_02", 3080, 1410, 512),
                 _coir(folder), _patch(folder, "wood_chips", 1260, 1180, 492)]
    rgb, height, rough = (np.vstack(layers) for layers in zip(*surfaces, strict=True))
    output.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(output / "color.jpg"), rgb, [cv2.IMWRITE_JPEG_QUALITY, 97]):
        raise OSError(output)
    if not cv2.imwrite(str(output / "physical.png"), np.hstack((height, rough))):
        raise OSError(output)
    if not cv2.imwrite(str(output / "equipment.png"), _equipment(folder)):
        raise OSError(output)
    # Integrate 4K detail over each 3 mm footprint. Preserve the scatter from
    # unresolved fine grain as roughness, without increasing the runtime atlas.
    def sample(channel):
        path = folder / f"smooth_concrete_floor_{channel}_4k.jpg"
        return cv2.imread(str(path), cv2.IMREAD_GRAYSCALE).astype("f4")

    def reduce_map(image):
        return cv2.resize(image, (672, 672), interpolation=cv2.INTER_AREA)

    signal = sample("diff")
    tone = reduce_map(signal)
    grain = np.sqrt(np.maximum(reduce_map(signal**2) - tone**2, 0))
    rough = reduce_map(sample("rough")) + 1.2 * (grain - grain.mean())
    epoxy = np.dstack((reduce_map(sample("disp")), rough, tone))
    epoxy = np.clip(np.rint(epoxy), 0, 255).astype("u1")
    if not cv2.imwrite(str(output / "epoxy.png"), epoxy):
        raise OSError(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("originals", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    pack(args.originals, args.output)
