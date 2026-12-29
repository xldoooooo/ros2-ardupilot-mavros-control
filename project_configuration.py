"""Resolve repository-owned aircraft parameters for source and installed entry points."""

from pathlib import Path
import re


# The selector is host-local; simulation is the default for an unconfigured ground host.
SELECTOR_NAME = "aircraft.local.env"


def project_root(start=None) -> Path:
    """Find the checkout containing this helper or a source/installed launch file."""
    location = Path(start or __file__).resolve()
    for parent in (location, *location.parents):
        if (parent / "project_configuration.py").is_file():
            return parent
    raise FileNotFoundError(f"Project configuration root not found from {location}")


def config_dir(root=None) -> Path:
    """Return the selected aircraft directory without applying fallback parameter layers."""
    base = Path(root).resolve() if root else project_root()
    selector = base / "config" / SELECTOR_NAME
    aircraft = "simulation"
    if selector.exists() or selector.is_symlink():
        if not selector.is_file():
            raise ValueError(f"Unreadable AIRCRAFT_ID selector: {selector}")
        # Match the launchers and direct Odin binaries without evaluating shell code.
        lines = [line.partition("#")[0].strip() for line in selector.read_text().splitlines()]
        assignment = "\n".join(filter(None, lines))
        match = re.fullmatch(r"""(?:export[ \t]+)?AIRCRAFT_ID[ \t]*=[ \t]*(["']?)([A-Za-z0-9_-]+)\1""",
                             assignment)
        if not match:
            raise ValueError(f"Expected one valid AIRCRAFT_ID assignment in {selector}")
        aircraft = match.group(2)
    directory = base / "config" / "aircraft" / aircraft
    if not directory.is_dir():
        raise FileNotFoundError(f"Aircraft configuration does not exist: {directory}")
    return directory


def config_file(relative, root=None) -> Path:
    """Resolve one parameter file below the selected aircraft directory."""
    return config_dir(root) / relative
