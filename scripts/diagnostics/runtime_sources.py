"""Inspect the active overlay for runtime_plan.sh without importing or running its contents."""

import argparse
from importlib.machinery import EXTENSION_SUFFIXES, PathFinder
import os
from pathlib import Path
import re
import shutil
import sys
from xml.etree import ElementTree


ROOT = Path(__file__).resolve().parents[2]
# Names used by ros2 run / launch, not probes to be executed.
EXECUTABLES = {
    "onboard_control": ("onboard_control_node",), "correction_service": ("correction_node",),
    "avoidance_bridge": ("avoidance_bridge_node", "avoidance_backend_manager.py"),
    "path_planning": ("path_planning_node",), "mavros": ("mavros_node",),
    "odin_ros_driver": ("host_sdk_sample",), "extnav_bridge": ("extnav_to_vision_pose",),
}
# Resources opened by the independent bridge launch and the planner interface checks.
RESOURCES = {
    "avoidance_bridge": ("launch/avoidance.launch.py",),
    "path_planning": ("launch/parameter_config.py", "srv/PlanMotion.srv", "srv/SetGoal.srv",
                      "msg/PlanResult.msg"),
}
# Do not let a partial source checkout hide missing control, mission or correction endpoints.
REQUIRED_INTERFACES = {
    "guided_interfaces": {"msg": {"ControlStatus"}, "srv": {"ExecuteWaypoints"}},
    "correction_interfaces": {"msg": {"CorrectionStatus", "TagObservation"}, "srv": {"SetCorrection"}},
}


def module_origin(name, search):
    """Walk packages without executing __init__.py, extension loaders or user site hooks."""
    for part in name.split("."):
        spec = PathFinder.find_spec(part, search)
        if not spec:
            return None
        search = spec.submodule_search_locations or []
    return Path(spec.origin).absolute() if spec.origin else None


def module_path(name, search):
    origin = module_origin(name, search)
    return origin.resolve() if origin else None


def package_version(manifest, name):
    """Report package versions independently of the live wire protocol."""
    try:
        package = ElementTree.parse(manifest).getroot()
    except (OSError, ElementTree.ParseError):
        return None
    return package.findtext("version") if package.findtext("name") == name else None


def workspace_paths(name, local):
    """Mirror the distinct source layouts of the checkout, Odin and the standalone planner."""
    if local:
        source = ROOT / name if name == "correction_service" else ROOT / "src" / name
        return source, ROOT / "install"
    if name == "odin_ros_driver":
        driver = ROOT / "drivers/odin"
        return driver / "src" / name, driver / "install"
    if name == "path_planning":
        planner = Path(os.getenv("AVOIDANCE_WORKSPACE") or ROOT.parent / "dyn_small_obs_avoidance-ros2")
        return planner / name, planner / "install"
    return None, None


def check_programs(name, prefix, source, install, errors):
    """Show real targets and accept symlink installs from this package's own build or source."""
    for program in EXECUTABLES.get(name, ()):
        path = prefix / "lib" / name / program
        target = path.resolve()
        print(f"executable={path} target={target}")
        if not path.is_file() or not os.access(path, os.X_OK):
            errors.append(f"{name}: missing executable {path}")
        elif source and not target.is_relative_to(prefix.resolve()):
            build = install.parent / "build" / name
            if not target.is_relative_to(build.resolve()) and not target.is_relative_to(source.resolve()):
                errors.append(f"{name}: unexpected executable target {target}")
    for relative in RESOURCES.get(name, ()):
        resource = prefix / "share" / name / relative
        if not resource.is_file() or not os.access(resource, os.R_OK):
            errors.append(f"{name}: missing or unreadable {resource}")
    if name == "extnav_bridge":
        # The launcher also checks dynamic libraries. Do not invoke ldd on a target binary.
        base = prefix / "lib" / name
        native = base / "extnav_to_vision_pose_native"
        identity = base / "extnav_to_vision_pose_identity"
        if native.is_file() and os.access(native, os.X_OK):
            print(f"extnav=native-present (dynamic dependencies unverified) target={native.resolve()}")
        elif identity.is_file() and os.access(identity, os.X_OK):
            print(f"extnav=identity-only (correction unavailable) target={identity.resolve()}")
        else:
            errors.append("extnav_bridge: missing native and identity executables")


def check_interfaces(name, source, prefix, search, errors):
    """Generated package initializers also import the other declarations in each group."""
    if name not in REQUIRED_INTERFACES:
        return
    modules = [name]
    for kind, required in REQUIRED_INTERFACES[name].items():
        modules.append(f"{name}.{kind}")
        declared = {path.stem for path in (source / kind).glob(f"*.{kind}")}
        for missing in sorted(required - declared):
            errors.append(f"{name}: missing source {kind}/{missing}.{kind}")
        for interface in sorted(declared | required):
            # Match rosidl's CamelCase to lower_case_underscore conversion.
            stem = re.sub(r"(.)([A-Z][a-z]+)", r"\1_\2", interface)
            stem = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", stem).lower()
            modules.append(f"{name}.{kind}._{stem}")
    build = ROOT / "build" / name
    for module in modules:
        origin = module_origin(module, search)
        target = origin.resolve() if origin else None
        print(f"interface={module} module={origin} target={target}")
        # Bootstrap requires the advertised import under install even for a symlink build.
        if (not origin or not origin.is_relative_to(prefix)
                or not (target.is_relative_to(prefix) or target.is_relative_to(build))):
            errors.append(f"{module}: generated Python module outside {prefix} or missing")


def check_package(name, prefix, local, search, errors):
    """Compare the ament winner with this checkout and the generated Python module."""
    version = package_version(prefix / "share" / name / "package.xml", name)
    print(f"package={name} prefix={prefix} package_version={version or 'unknown'}")
    if not version:
        errors.append(f"{name}: invalid or missing package.xml")
    source, expected = workspace_paths(name, local)
    override = {"extnav_bridge": "EXTNAV_OVERLAY_SETUP", "mavros": "MAVROS_OVERLAY_SETUP"}.get(name)
    if override and os.getenv(override):
        setup = Path(os.environ[override])
        if not setup.is_file() or not os.access(setup, os.R_OK):
            errors.append(f"{name}: unreadable {override}")
        else:
            # Match runtime_package_overlay_root for install aliases and package-level hooks.
            expected = setup.resolve().parent
            if expected.parts[-2:] == ("share", name):
                expected = expected.parent.parent
    if expected:
        # Do not let a package directory symlink define its own trusted destination.
        install = expected.parent.resolve() / expected.name
        allowed = (install, install / name)
        if prefix.resolve() not in allowed or (local and prefix not in allowed):
            errors.append(f"{name}: unexpected prefix {prefix}, expected under {expected}")
    if source:
        wanted = package_version(source / "package.xml", name)
        print(f"source={source} source_version={wanted or 'unknown'}")
        if not wanted or version != wanted:
            errors.append(f"{name}: source version={wanted}, installed={version}")
        check_interfaces(name, source, prefix, search, errors)
    check_programs(name, prefix, source, expected, errors)


def check_camera(prefixes, search, errors):
    """Report effective source paths and independently check the fallback installation."""
    source = ROOT / "correction_service"
    expected = source / "correction_service/shared_camera.py"
    console_dir = prefixes.get("correction_service", ROOT) / "lib/correction_service"
    installed = module_path("correction_service.shared_camera", [str(console_dir), str(ROOT), *search])
    print(f"installed-correction module={installed}")
    if (not installed or "correction_service" not in prefixes or
            not installed.is_relative_to(prefixes["correction_service"]) or not expected.is_file() or
            installed.read_bytes() != expected.read_bytes()):
        errors.append("installed correction: missing or stale shared_camera.py")
    native_site = ROOT / "install/correction_native/lib" / ("python%d.%d" % sys.version_info[:2]) / "site-packages"
    common = [source, native_site, ROOT]
    for reader, leading in (
        ("correction", [console_dir, *common]), ("line_follow", [ROOT, *common]),
        ("downcam", [ROOT, *common]), ("record_downcam", [*common, ROOT / "scripts/diagnostics"]),
    ):
        paths = [str(path) for path in leading] + search
        module = module_path("correction_service.shared_camera", paths)
        native = module_path("_correction_native", paths)
        print(f"reader={reader} module={module} native={native}")
        if not module or module != expected.resolve():
            errors.append(f"{reader}: missing or shadowed shared_camera.py")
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
    if args.role == "ground":
        search.insert(0, str(ROOT))  # The ground_station entry script is in the checkout root.
    errors = []
    if args.role in {"onboard", "bridge", "full"} and os.getenv("ONBOARD_WORKSPACE"):
        if Path(os.environ["ONBOARD_WORKSPACE"]).resolve() != ROOT:
            errors.append("ONBOARD_WORKSPACE selects a different checkout")
    if args.role != "camera":
        requested = "GROUND_STATION_ROS_DISTRO" if args.role == "ground" else "ONBOARD_ROS_DISTRO"
        if os.getenv(requested) and os.environ[requested] != os.getenv("ROS_DISTRO"):
            errors.append(f"{requested} differs from active ROS_DISTRO")
    prefixes = {}
    for name, path in args.package:
        if not path:
            errors.append(f"{name}: missing ament prefix")
            continue
        prefixes[name] = Path(path).absolute()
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
