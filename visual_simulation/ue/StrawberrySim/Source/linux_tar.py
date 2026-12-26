"""Archive a cross-compiled Linux build with runnable launchers on POSIX hosts."""

from pathlib import Path
import sys
import tarfile


def archive(folder: Path, output: Path) -> None:
    """Windows tar treats executables as data. Assign the owner and group execute bits."""
    binaries = "Linux/StrawberrySim/Binaries/Linux/"
    products = [binaries + name for name in ("StrawberrySim", "StrawberrySim-Linux-Shipping")
                if (folder / binaries / name).is_file()]
    if len(products) != 1:
        raise ValueError("Expected exactly one staged StrawberrySim executable")
    required = {"Linux/StrawberrySim.sh", products[0]}
    for name in required:
        if not (folder / name).is_file():
            raise FileNotFoundError(name)

    def set_mode(info):
        name = info.name.removeprefix("./")
        if not (info.isfile() or info.isdir()):
            raise ValueError(f"Unexpected entry in staged build {name}")
        info.mode = 0o755 if info.isdir() or name in required or name.endswith(".sh") else 0o644
        return info

    with tarfile.open(output, "x") as tar:
        tar.add(folder / "Linux", arcname="Linux", filter=set_mode)
    with tarfile.open(output, "r") as tar:
        if any(not tar.getmember(name).mode & 0o100 for name in required):
            raise RuntimeError("Missing execute permission")


if __name__ == "__main__":
    archive(Path(sys.argv[1]), Path(sys.argv[2]))
