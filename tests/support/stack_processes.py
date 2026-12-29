"""Run the real stop launchers on a synthetic proc tree with all side effects recorded."""

from pathlib import Path
import subprocess


def stop_stack(script: Path, workspace: Path, *options: str, other_unit=False, video_unit="video-service.service"):
    """Redirect proc reads only and intercept systemd, device lookup and every signal."""
    proc = workspace / "proc"
    other = workspace / "other"
    primary = workspace / "video_service/onboard_video_node.py"
    launcher = workspace / "scripts/onboard/start_onboard_control.sh"
    switch = workspace / "scripts/onboard/switch_navigation_mode.sh"
    manual_switch = "--skip-service" in options
    onboard = "install/onboard_control/lib/onboard_control/onboard_control_node"
    extnav = "/external/install/extnav_bridge/lib/extnav_bridge/extnav_to_vision_pose"
    mavros = "/opt/ros/jazzy/lib/mavros/mavros_node"
    mounting = "config/aircraft/simulation/odin_extrinsics.yaml"
    mavros_config = "config/aircraft/simulation/mavros/apm_config.yaml"
    correction = "install/correction_service/lib/correction_service/correction_node"
    (workspace / "correction_service").mkdir()
    profile = workspace / "config/aircraft/simulation/video"
    profile.mkdir(parents=True)
    (profile / "camera.conf").write_text("[camera]\ndevice = /dev/null\n[rtsp]\nport = 8554\n")
    scripts = script.parents[1]
    for source in (script, *(scripts / "lib").glob("*.bash")):
        local = workspace / "scripts" / source.relative_to(scripts)
        local.parent.mkdir(parents=True, exist_ok=True)
        local.write_text(source.read_text().replace("/proc/", f"{proc}/"))
    tree = []
    for pid, parent, root, args in (
        (11101, 1, workspace, ["python3", primary]),
        (11102, 11101, workspace, ["ffmpeg", "-i", "/dev/null"]),
        (11103, 1, workspace, ["python3", "-m", "correction_service.shared_camera"]),
        (11104, 1, workspace, ["editor", primary]),
        (11105, 1, other, ["python3", other / "video_service/onboard_video_node.py"]),
        (11106, 1, workspace, ["other-rtsp"]),
        (11107, 1, workspace, ["ffmpeg", "-i", "/dev/null"]),
        (11108, 1, workspace, ["ffmpeg", "-i", "/dev/null"]),
        (11109, 1, other, ["mediamtx"]),
        (11201, 1, workspace, ["bash", launcher]),
        (11202, 11201, workspace, ["helper"]),
        (11203, 11201, workspace, [workspace / onboard]),
        (11204, 1, workspace, ["editor", workspace / onboard]),
        (11205, 1, other, [other / onboard]),
        (11206, 1, other, ["/opt/ros/jazzy/lib/mavros/mavros_node"]),
        (11207, 1, workspace, ["host_sdk_sample"]),
        (11208, 1, workspace, ["extnav_to_vision_pose"]),
        (11209, 1, workspace, ["mavros_node"]),
        (11210, 1, workspace, ["python3", "/opt/ros/jazzy/bin/ros2", "launch",
                               "odin_ros_driver", "odin1_ros2.launch.py"]),
        (11211, 11201, workspace, ["python3", "-m", "correction_service.shared_camera"]),
        (11212, 1, workspace, [other / onboard]),
        (11213, 1, other, [workspace / onboard]),
        # A stale inherited workspace cannot override an explicitly foreign aircraft file.
        (11214, 1, workspace, [extnav, "--ros-args", "--params-file", other / mounting]),
        (11215, 1, workspace, [mavros, "--ros-args", "--params-file", other / mavros_config]),
        (11216, 1, workspace, ["ros2", "run", "extnav_bridge", "extnav_to_vision_pose",
                               "--ros-args", "--params-file", other / mounting]),
        (11217, 1, workspace, ["ros2", "launch", workspace / "config/mavros/aircraft.launch.xml",
                               f"config_yaml:={other / mavros_config}"]),
        (11218, 11201, workspace, [extnav, "--params-file", other / mounting]),
        (11219, 1, workspace, [extnav, "--ros-args", "--params-file", workspace / mounting]),
        (11220, 1, workspace, [mavros, "--params-file", "/opt/ros/jazzy/share/mavros/plugins.yaml",
                               "--params-file", workspace / mavros_config]),
        (11221, 11201, other, [extnav]),
        (11222, 1, workspace, [extnav, "--params-file", mounting]),
        (11223, 1, workspace, [extnav, f"--params-file={other / mounting}"]),
        (11301, 1, workspace, ["python3", "/opt/ros/jazzy/bin/ros2", "run", "correction_service",
                               "correction_node"]),
        (11302, 11301, workspace, ["python3", workspace / correction]),
        (11303, 11302, workspace, ["python3", "-m", "correction_service.shared_camera"]),
        (11304, 1, other, ["python3", other / correction]),
        (11305, 1, workspace, ["editor", workspace / correction]),
        (11306, 1, workspace, ["bash", workspace / "scripts/onboard/start_onboard_correction.sh"]),
        (11307, 1, other, ["ros2", "run", "correction_service", "correction_node"]),
        (11308, 11302, workspace, ["worker"]),
        (11401, 11203, workspace, ["setsid", "--fork", "--wait", "bash", switch, "odom"]),
        (11402, 11401, workspace, ["bash", switch, "odom"]),
        (11403, 11402, workspace, ["tee", "-a", "switch.log"]),
    ):
        if pid >= 11401 and not manual_switch:
            continue
        tree.append(f"{pid} {parent}\n")
        entry = proc / str(pid)
        entry.mkdir(parents=True)
        (entry / "cmdline").write_text("\0".join(map(str, args)) + "\0")
        marker = f"ROS2_ARDUPILOT_STACK=video:{root}\0" if pid in (11107, 11109) else ""
        (entry / "environ").write_text(f"ONBOARD_WORKSPACE={root}\0{marker}")
        (entry / "stat").write_text(f"{pid} (test job) S {parent} " + "0 " * 17 + "1234\n")
        (entry / "cwd").symlink_to(root)
    (workspace / "tree").write_text("".join(tree))
    calls = workspace / "calls"
    stub = workspace / "commands"
    stub.write_text(r'''
if [[ "$MANUAL_SWITCH" == 1 ]]; then
  # This bash process represents the worker's stop helper, including its real shell PID.
  mkdir -p "$PROC/$$"
  echo "$$ (stop) S 11402 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1234" > "$PROC/$$/stat"
  printf 'bash\0%s\0--skip-service\0' "$0" > "$PROC/$$/cmdline"
  echo "$$ 11402" >> "$WORKSPACE/tree"
fi
sudo() { "$@"; }
systemctl() {
  case "$1" in
    show)
      case "$2:${@: -1}" in
        --property=WorkingDirectory:odin-correction.service) echo "$UNIT_ROOT/correction_service";;
        --property=WorkingDirectory:*) echo "$UNIT_ROOT";;
        *:odin-correction.service) echo "$UNIT_ROOT/scripts/onboard/start_onboard_correction.sh";;
        *:video-service.service) echo "$UNIT_ROOT/scripts/onboard/start_onboard_video.sh";;
        *) echo "$UNIT_ROOT/scripts/onboard/start_onboard_control.sh";;
      esac;;
    is-active) [[ -e "$WORKSPACE/active" ]];;
    stop) echo "$*" >> "$CALLS";;
    start) echo "$*" >> "$CALLS"; touch "$WORKSPACE/active";;
  esac
}
pgrep() {
  local pid
  for pid in "$PROC"/*; do
    [[ -s "$pid/cmdline" ]] || continue
    tr '\0' ' ' < "$pid/cmdline" | grep -Eq -- "${@: -1}" && echo "${pid##*/}"
  done
}
ps() { [[ "$1" != -eo ]] || cat "$WORKSPACE/tree"; }
compgen() { printf '/dev/null\n/dev/zero\n'; }
fuser() {
  local pid
  case "$1" in /dev/null) pid=11102;; /dev/zero) pid=11103;; 8554/tcp) pid=11106;; esac
  [[ ! -s "$PROC/$pid/cmdline" ]] || echo "$pid"
}
kill() {
  echo "$*" >> "$CALLS"
  # After INT the numeric PID is immediately reused by an unrelated process.
  if [[ "$2" == 11107 ]]; then
    sed -i 's/1234$/5678/' "$PROC/$2/stat"
    return 0
  fi
  # One child outlives its parent until TERM, the other ignores both graceful signals.
  if [[ "$2" == 11102 && "$1" == -INT ]] || [[ ( "$2" == 11202 || "$2" == 11308 ) && "$1" != -KILL ]]; then
    echo "$2 (test job) S 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 1234" > "$PROC/$2/stat"
    return 0
  fi
  rm -f "$PROC/$2/stat" "$PROC/$2/cmdline"
}
sleep() { :; }
''')
    result = subprocess.run(
        ["bash", workspace / "scripts/onboard" / script.name, *options],
        cwd=workspace, text=True, capture_output=True, timeout=10,
        env=dict(PATH="/usr/bin", WORKSPACE=str(workspace), UNIT_ROOT=str(other if other_unit else workspace),
                 MANUAL_SWITCH=str(int(manual_switch)),
                 PROC=str(proc), BASH_ENV=str(stub), CALLS=str(calls), VIDEO_SERVICE_SYSTEMD_UNIT=video_unit),
    )
    return result, calls.read_text().splitlines() if calls.exists() else []
