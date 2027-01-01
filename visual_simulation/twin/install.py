"""Install a trusted Linux observer package or export fresh local observer data.
Run only on the development desktop. Do not replace an existing package or dataset.
"""

import argparse
import tarfile
import tempfile
from pathlib import Path

from ..recording import sha256
from ..ue.StrawberrySim.Source.storage_guard import reserve
from .assets import HOME, PROGRAM, package

# Includes native geometry, texture layers, possible GLB generation and independent bodies.
EXPORT_BYTES = 1_200_000_000


def install(path, expected):
    """Verify an uncompressed project Linux.tar and publish only a complete runnable tree."""
    dest = HOME / "Linux"
    if dest.exists() or dest.is_symlink():
        raise FileExistsError(f"已安装，请先核对并移出旧包 {dest}")
    if sha256(path) != expected.lower():
        raise ValueError("Linux.tar SHA-256 与构建端不符")
    size = path.stat().st_size
    with reserve([(dest, size + 64 * 2**20)]), tarfile.open(path, "r:") as archive:
        if sum(m.size for m in archive) > size or any(
            not (m.isfile() or m.isdir()) or Path(m.name).parts[:1] != ("Linux",)
            or ".." in Path(m.name).parts for m in archive
        ):
            raise ValueError("仅支持本工程 Linux.tar 的普通目录和文件")
        HOME.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=HOME) as tmp:
            archive.extractall(tmp, filter="data")
            _, info = package(Path(tmp) / PROGRAM)
            (Path(tmp) / "Linux").rename(dest)
    return info


def export_data(layout=None):
    """Give each frozen layout its own directory, independent of research light bakes."""
    from ..layout import layout_hash, load_layout
    from ..ue.export import export, export_airframes

    frozen = load_layout(layout) if layout else None
    dest = HOME / "data" / (layout_hash(frozen) if frozen else "legacy")
    if dest.exists() or dest.is_symlink():
        raise FileExistsError(f"已有同名数据，请先核对 {dest}")
    with reserve([(dest, EXPORT_BYTES)]):
        dest.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
            root = Path(tmp) / "data"
            if frozen:
                export(None, root, layout=frozen)
            else:
                for site in ("fuyang", "jiande"):
                    export(site, root)
                export_airframes(root)
            root.rename(dest)
    return dest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="本项目 Linux Shipping 的 Linux.tar")
    parser.add_argument("--sha256", help="构建端确认的 Linux.tar 摘要")
    parser.add_argument("--base", action="store_true", help="生成两地单廊与机体")
    parser.add_argument("--layout", type=Path, action="append", default=[], help="另导出匹配的原生布局，可重复")
    args = parser.parse_args()
    if bool(args.archive) != bool(args.sha256) or not (args.archive or args.base or args.layout):
        parser.error("请指定 --archive 和 --sha256，或 --base、--layout")
    if args.archive:
        print(install(args.archive, args.sha256))
    if args.base:
        print(export_data())
    for layout in args.layout:
        print(export_data(layout))


if __name__ == "__main__":
    main()
