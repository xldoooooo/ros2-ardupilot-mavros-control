"""Inspect the active overlay for runtime_plan.sh without importing or running its contents."""

import argparse
from importlib.machinery import EXTENSION_SUFFIXES, PathFinder
import os
from pathlib import Path
import shutil
import sys
from xml.etree import ElementTree


ROOT = Path(__file__).resolve().parents[2]
# Names used by ros2 run / launch, not probes to be executed.
EXECUTABLES = {
    "guided_sim": "pose_to_tf.py", "onboard_control": "onboard_control_node",
    "avoidance_bridge": "avoidance_bridge_node", "correction_service": "correction_node",
    "mavros": "mavros_node", "odin_ros_driver": "host_sdk_sample",
    "extnav_bridge": "extnav_to_vision_pose",
}
MESSAGES = {"guided_interfaces": "_control_status", "correction_interfaces": "_correction_status"}


def module_path(name, search):
    """Walk packages without executing __init__.py, extension loaders or user site hooks."""
    for part in name.split("."):
        spec = PathFinder.find_spec(part, search)
        if not spec:
            return None
        search = spec.submodule_search_locations or []
    return Path(spec.origin).resolve() if spec.origin else None


def package_version(manifest, name):
    """Report package versions independently of the live wire protocol."""
    try:
        package = ElementTree.parse(manifest).getroot()
    except (OSError, ElementTree.ParseError):
        return None
    return package.findtext("version") if package.findtext("name") == name else None


def expected_install(name, local):
    """Check the final prefix even if an unrelated overlay provides the same version."""
    if local:
        return ROOT / "install"
    if name == "odin_ros_driver":
        return ROOT / "drivers/odin/install"
    if name == "path_planning" and os.getenv("AVOIDANCE_WORKSPACE"):
        return Path(os.environ["AVOIDANCE_WORKSPACE"]) / "install"
    return None


def check_package(name, prefix, local, search, errors):
    """Compare the ament winner with this checkout and the generated Python module."""
    version = package_version(prefix / "share" / name / "package.xml", name)
    print(f"package={name} prefix={prefix} package_version={version or 'unknown'}")
    if not version:
        errors.append(f"{name}: invalid or missing package.xml")
    expected = expected_install(name, local)
    override = {"extnav_bridge": "EXTNAV_OVERLAY_SETUP", "mavros": "MAVROS_OVERLAY_SETUP"}.get(name)
    if override and os.getenv(override):
        setup = Path(os.environ[override])
        if not setup.is_file() or not os.access(setup, os.R_OK):
            errors.append(f"{name}: unreadable {override}")
        expected = setup.parent
    if expected and prefix not in (expected.resolve(), (expected / name).resolve()):
        errors.append(f"{name}: unexpected prefix {prefix}, expected under {expected}")
    if local:
        source = ROOT / name if name == "correction_service" else ROOT / "src" / name
        wanted = package_version(source / "package.xml", name)
        if not wanted or version != wanted:
            errors.append(f"{name}: source version={wanted}, installed={version}")
    if name in MESSAGES:
        message = f"{name}.msg.{MESSAGES[name]}"
        path = module_path(message, search)
        print(f"message={message} module={path}")
        if not path or not path.is_relative_to(prefix):
            errors.append(f"{message}: generated Python module outside {prefix} or missing")
    if name in EXECUTABLES:
        executable = prefix / "lib" / name / EXECUTABLES[name]
        print(f"executable={executable}")
        if not executable.is_file() or not os.access(executable, os.X_OK):
            errors.append(f"{name}: missing executable {executable}")
        if name == "extnav_bridge":
            # The launcher also checks dynamic libraries. Do not invoke ldd on a target binary.
            if os.access(f"{executable}_native", os.X_OK):
                print("extnav=native-present (dynamic dependencies unverified)")
            elif os.access(f"{executable}_identity", os.X_OK):
                print("extnav=identity-only (correction unavailable)")
            else:
                errors.append("extnav_bridge: missing native and identity executables")


def check_camera(prefixes, search, errors):
    """Model each reader's path order, including the installed correction console script."""
    source = ROOT / "correction_service"
    expected = source / "correction_service/shared_camera.py"
    console_dir = prefixes.get("correction_service", ROOT) / "lib/correction_service"
    for reader, leading in (
        ("correction", [console_dir, ROOT]), ("line_follow", [ROOT, source]),
        ("downcam", [ROOT, source]), ("record_downcam", [ROOT, source, ROOT / "scripts/diagnostics"]),
    ):
        paths = [str(path) for path in leading] + search
        module = module_path("correction_service.shared_camera", paths)
        native = module_path("_correction_native", paths)
        print(f"reader={reader} module={module} native={native}")
        owner = prefixes.get("correction_service") if reader == "correction" else source
        if not module or not owner or not module.is_relative_to(owner):
            errors.append(f"{reader}: missing or shadowed shared_camera.py")
        elif not module.is_file() or not expected.is_file() or module.read_bytes() != expected.read_bytes():
            errors.append(f"{reader}: shared_camera.py differs from checkout")
        if (not native or not native.name.endswith(tuple(EXTENSION_SUFFIXES))
                or "correction_native" not in prefixes
                or not native.is_relative_to(prefixes["correction_native"])):
            errors.append(f"{reader}: missing or shadowed _correction_native")


def main():
    """Read only the prepared shell's search paths. No setup or configuration is loaded."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role")
    parser.add_argument("--local", nargs="+", required=True)
    parser.add_argument("--package", nargs=2, action="append", required=True)
    args = parser.parse_args()
    print(f"role={args.role} ROS={os.getenv('ROS_DISTRO')} python={sys.executable} "
          f"version={sys.version.split()[0]} resolution=static wire_protocol=unverified")
    # -I -S excludes untrusted .pth files. Reconstruct only explicit paths and normal packages.
    version = f"python{sys.version_info.major}.{sys.version_info.minor}"
    paths = os.environ["PYTHONPATH"].split(os.pathsep) if os.getenv("PYTHONPATH") else []
    search = paths + sys.path + [
        str(ROOT / ".venv/lib" / version / "site-packages"), "/usr/lib/python3/dist-packages"]
    errors = []
    if args.role != "camera":
        requested = "GROUND_STATION_ROS_DISTRO" if args.role == "ground" else "ONBOARD_ROS_DISTRO"
        if os.getenv(requested) and os.environ[requested] != os.getenv("ROS_DISTRO"):
            errors.append(f"{requested} differs from active ROS_DISTRO")
    prefixes = {}
    for name, path in args.package:
        if not path:
            errors.append(f"{name}: missing ament prefix")
            continue
        prefixes[name] = Path(path).resolve()
        check_package(name, prefixes[name], name in args.local, search, errors)
    if args.role == "ground":
        requested = os.getenv("GROUND_STATION_PYTHON")
        if requested and Path(requested).absolute().parent != Path(sys.executable).parent:
            errors.append("GROUND_STATION_PYTHON selects a different environment, imports unverified")
        for name in ("PySide6", "rclpy"):
            module = module_path(name, search)
            print(f"module={name} origin={module}")
            if not module:
                errors.append(f"missing ground Python module {name}")
        for command in ("ffmpeg", "ffprobe", "v4l2-ctl", "mediamtx"):
            path = shutil.which(command)
            if command == "mediamtx" and not path:
                path = shutil.which("/usr/local/bin/mediamtx")
            print(f"media={command} path={path}")
            if not path:
                errors.append(f"missing ground media tool {command}")
    if args.role in {"camera", "full"}:
        if os.getenv("ROS_DISTRO") != "jazzy":
            print("downcam launcher selects jazzy, reported paths apply only to the active shell")
        check_camera(prefixes, search, errors)
    for issue in errors:
        print(f"[runtime-sources] {issue}", file=sys.stderr)
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())
