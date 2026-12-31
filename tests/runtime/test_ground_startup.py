"""验证地面站启动偏好与自动连接；全部使用替身，不连接飞机。"""

import os
import shutil
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from ground_station import _select_ui
from ground_station_core import startup
from ground_station_core.event_log import EventLog
from ground_station_core.models import FlightMode
from ground_station_core.qt_ui.main_window import GroundStationWindow
from tests.support.qt import (
    _FakeEnvironment,
    _FakeRosController,
    _FakeUpstreamService,
    _application,
    _close_window,
    _connect_simulation,
    _operational_snapshot,
)


def _startup_window(path: Path, environment: _FakeEnvironment) -> tuple:
    """为每个场景创建独立偏好文件与纯本地 Qt 窗口。"""
    _application()
    events = EventLog()
    ros = _FakeRosController(events, replace(_operational_snapshot(armed=False), on_ground=True))
    window = GroundStationWindow(
        event_log=events,
        ros_controller=ros,
        environment=environment,
        upstream_service=_FakeUpstreamService(),
        startup_preferences_path=path,
    )
    return window, ros


def test_saved_auto_connect_starts_full_workflow_with_saved_origin(tmp_path) -> None:
    """首次打开也使用原正式连接流程，且偏好可跨窗口恢复。"""
    path = tmp_path / "startup.json"
    origin = (31.0, 121.0, 28.0)
    startup.save_preferences(True, origin, path)
    environment = _FakeEnvironment()
    window, ros = _startup_window(path, environment)
    try:
        _application().processEvents()
        assert window.auto_connect_checkbox.isChecked()
        assert window._connection_mode == "hardware"
        assert environment.last_origin == origin
        assert not window.windowIcon().isNull()
        assert not ros.calls  # 自动连接只经环境入口，不请求解锁、起飞或航点。
        window._confirm_action = lambda *_args, **_kwargs: True
        window._disconnect_hardware()
        assert not window.auto_connect_checkbox.isChecked()
        assert startup.load_preferences(path)["auto_connect_aircraft"] is False
        if window._cleanup_thread is not None:
            window._cleanup_thread.join(timeout=1)
        _application().processEvents()
    finally:
        _close_window(window)


@pytest.fixture
def retry_clock(monkeypatch):
    """前进到下一次重试，无需直接覆盖会话中的退避记录。"""
    clock = SimpleNamespace(now=10.)
    clock.monotonic = lambda: clock.now
    monkeypatch.setattr("ground_station_core.qt_ui.main_window.time", clock)
    return clock


def test_failed_first_connection_retries_and_simulation_stays_selected(tmp_path, retry_clock) -> None:
    """飞机晚开机时失败后继续重试，仿真运行期间不切换到实机。"""
    environment = _FakeEnvironment()
    window, ros = _startup_window(tmp_path / "startup.json", environment)
    attempts = []

    def connect(_status, done) -> bool:
        """首轮模拟离线，次轮模拟飞机上线。"""
        attempts.append(retry_clock.now)
        done(len(attempts) > 1, "离线" if len(attempts) == 1 else "已连接")
        return True

    environment.initialize_hardware = connect
    try:
        window.auto_connect_checkbox.setChecked(True)
        window._auto_connect_hardware()
        assert len(attempts) == 1 and not window._environment_active
        window._auto_connect_hardware()
        assert len(attempts) == 1
        retry_clock.now += 5.
        window._auto_connect_hardware()
        assert len(attempts) == 2 and window._environment_active
        window._connection_mode = "simulation"
        retry_clock.now += 5.
        window._auto_connect_hardware()
        assert len(attempts) == 2 and not ros.calls
    finally:
        _close_window(window)


@pytest.mark.parametrize("auto_connect", [False, True])
def test_returning_link_maintains_origin_only_after_disarm(tmp_path, auto_connect, retry_clock) -> None:
    """已有会话恢复不依赖首次自动连接开关，维护成功前禁止再次起飞。"""
    environment = _FakeEnvironment()
    window, ros = _startup_window(tmp_path / "startup.json", environment)
    maintenance_attempts = []

    def maintain(origin, _status, done) -> bool:
        """第一轮维护失败，下一轮成功；两次均不接收外部预览参数。"""
        maintenance_attempts.append(origin)
        done(len(maintenance_attempts) > 1, "维护完成" if len(maintenance_attempts) > 1 else "稍后重试")
        return True

    try:
        window.auto_connect_checkbox.setChecked(auto_connect)
        window._auto_connect_hardware()
        if not auto_connect:
            assert not window._environment_active and environment.last_origin is None
            window._connect_hardware_workflow()
        environment.maintain_hardware_connection = maintain
        retry_clock.now += 5.
        ros.current_snapshot = replace(ros.current_snapshot, onboard_available=False)
        # 10 Hz 刷新须立即锁住恢复状态，不能等待较慢的自动连接定时器。
        window._refresh()
        assert window._auto_reconnect_required
        environment.last_origin = None
        ros.current_snapshot = replace(
            ros.current_snapshot, onboard_available=True, armed=True,
            active_mode=FlightMode.HOVER, controller_active=True,
        )
        window._refresh()
        assert window._availability.land and window._availability.hover
        window._auto_connect_hardware()
        assert not maintenance_attempts
        ros.current_snapshot = replace(
            ros.current_snapshot, armed=False, active_mode=FlightMode.IDLE,
            controller_active=False, autopilot_mode="LAND", message_rates_configured=True,
        )
        window._refresh()
        assert not window.operations.takeoff_button.isEnabled()
        assert "恢复初始化" in window._availability.flight_reason
        assert window._takeoff(upstream=True) is None and not ros.calls
        window._auto_connect_hardware()
        assert maintenance_attempts == [window.operations.origin()]
        assert window._environment_active and window._connection_mode == "hardware"
        assert window._auto_reconnect_required
        assert not window.operations.takeoff_button.isEnabled()
        retry_clock.now += 5.
        window._auto_connect_hardware()
        assert len(maintenance_attempts) == 2
        assert not window._auto_reconnect_required and not ros.calls
        assert window.operations.takeoff_button.isEnabled()
        assert not environment.cleanup_calls and environment.last_origin is None
    finally:
        _close_window(window)


def test_takeoff_confirmation_rechecks_connection_recovery(tmp_path) -> None:
    """确认期间飞机断线后即使遥测返回，也须等原点维护成功才发送起飞。"""
    environment = _FakeEnvironment()
    window, ros = _startup_window(tmp_path / "startup.json", environment)

    def confirm(*_args, **_kwargs):
        """模拟起飞确认框打开期间飞机断线并恢复遥测。"""
        online = ros.current_snapshot
        ros.current_snapshot = replace(online, connected=False)
        window._refresh()
        ros.current_snapshot = online
        window._refresh()
        return True

    try:
        window._connect_hardware_workflow()
        assert window.operations.takeoff_button.isEnabled()
        window._confirm_action = confirm
        assert window._takeoff() is None
        assert window._auto_reconnect_required and not ros.calls
        assert not window.operations.takeoff_button.isEnabled()
    finally:
        _close_window(window)


def _previous_entry(name: str) -> str:
    """独立复现已部署的桌面文件，避免安装器和样本一起变动。"""
    versioned = name.endswith("（新版 V5）")
    script = "start_ground_v5.sh" if versioned else "start_ground_all.sh"
    suffix = "-v5" if versioned else ""
    return (
        "[Desktop Entry]\nType=Application\nVersion=1.0\n"
        f"Name={name}\nComment=ROS 2 ArduPilot Ground Station\n"
        f'Exec=/bin/bash "{startup.PROJECT_ROOT}/scripts/ground/{script}"\nIcon={startup.ICON_PATH}\n'
        "Terminal=false\nCategories=Science;Robotics;\n"
        f"StartupWMClass=ros2-ardupilot-ground-station{suffix}\nX-GNOME-Autostart-enabled=true\n"
    )


def test_desktop_icon_and_login_autostart_use_project_launcher(tmp_path, monkeypatch) -> None:
    """菜单和登录项共用 ground_station，原有自启路径不变。"""
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path / "config"))
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "data"))
    launcher = startup.install_desktop_launcher()
    assert launcher == startup.install_desktop_launcher()
    assert list(launcher.parent.glob("*.desktop")) == [launcher]
    assert launcher.name == startup.autostart_path().name == "ros2-ardupilot-ground-station.desktop"
    startup.set_login_autostart(True)
    contents = startup.autostart_path().read_text(encoding="utf-8")
    assert launcher.read_text(encoding="utf-8") == contents
    assert "scripts/ground/start_ground_station.sh" in contents
    assert "Name=ground_station\n" in contents and "v5" not in contents.casefold()
    assert f"Icon={startup.ICON_PATH}" in contents
    assert "StartupWMClass=ground_station\n" in contents
    default, action = contents.split("[Desktop Action IsolatedSimulation]")
    assert "--isolated-simulation" not in default and "Actions=IsolatedSimulation;" in default
    assert action.endswith('start_ground_station.sh" --isolated-simulation\n')
    launcher.write_text(default.split("Actions=")[0], encoding="utf-8")
    assert startup.install_desktop_launcher().read_text() == contents
    startup.set_login_autostart(False)
    assert not startup.autostart_path().exists() and launcher.is_file()


@pytest.mark.parametrize("name", [None, "ArduPilot 地面站", "ArduPilot 地面站（旧版）", "ArduPilot 地面站（新版 V5）"])
def test_installer_merges_previous_menus_and_keeps_login_preference(tmp_path, monkeypatch, name):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path / "config"))
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "data"))
    folder = tmp_path / "data/applications"
    folder.mkdir(parents=True)
    menu = folder / f"{startup.DESKTOP_ID}.desktop"
    menu.write_text(_previous_entry("ArduPilot 地面站（旧版）"))
    (folder / f"{startup.DESKTOP_ID}-v5.desktop").write_text(_previous_entry("ArduPilot 地面站（新版 V5）"))
    login = startup.autostart_path()
    if name:
        login.parent.mkdir(parents=True)
        login.write_text(_previous_entry(name))
    assert startup.login_autostart_enabled() == bool(name)
    assert startup.install_desktop_launcher() == startup.install_desktop_launcher() == menu
    assert list(folder.glob("*.desktop")) == [menu]
    assert menu.read_text() == startup._desktop_contents()
    assert login.exists() == bool(name)
    if name:
        assert login.read_bytes() == menu.read_bytes()


@pytest.mark.parametrize("case", ["custom", "other_checkout", "symlink", "hardlink"])
def test_install_recognizes_only_unchanged_shortcuts_from_this_checkout(tmp_path, monkeypatch, case):
    """重装只迁移本树原样生成的自启和菜单，不替用户打开自启。"""
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path / "config"))
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "data"))
    menu = tmp_path / "data/applications/ros2-ardupilot-ground-station-v5.desktop"
    login = startup.autostart_path()
    old = _previous_entry("ArduPilot 地面站（新版 V5）")
    if case == "custom":
        old += "Hidden=true\n"
    elif case == "other_checkout":
        old = old.replace(str(startup.PROJECT_ROOT), "/other/checkout")
    linked = tmp_path / "linked.desktop"
    linked.write_text(old)
    for path in (menu, login):
        path.parent.mkdir(parents=True, exist_ok=True)
        if case == "symlink":
            path.symlink_to(linked)
        elif case == "hardlink":
            path.hardlink_to(linked)
        else:
            path.write_text(old)

    launcher = startup.install_desktop_launcher()
    assert launcher.is_file() and linked.read_text() == old
    for path in (menu, login):
        assert path.read_text() == old and path.is_symlink() == (case == "symlink")
        if case == "hardlink":
            assert path.samefile(linked)


@pytest.mark.parametrize("action", ["menu", "enable", "disable"])
@pytest.mark.parametrize("case", ["custom", "other_checkout", "symlink", "hardlink", "broken"])
def test_shortcut_conflict_preserves_existing_files(tmp_path, monkeypatch, action, case):
    """新的目标路径也必须属于本树，冲突时不清理已安装的入口。"""
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path / "config"))
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path / "data"))
    folder = tmp_path / "data/applications"
    folder.mkdir(parents=True)
    old_menu = folder / f"{startup.DESKTOP_ID}-v5.desktop"
    old = _previous_entry("ArduPilot 地面站（新版 V5）")
    old_menu.write_text(old)
    target = folder / f"{startup.DESKTOP_ID}.desktop" if action == "menu" else startup.autostart_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    other = tmp_path / "other.desktop"
    if case != "broken":
        other.write_text(startup._desktop_contents())
    if case in ("symlink", "broken"):
        target.symlink_to(other)
    elif case == "hardlink":
        target.hardlink_to(other)
    elif case == "other_checkout":
        target.write_text(startup._desktop_contents().replace(str(startup.PROJECT_ROOT), "/other"))
    else:
        target.write_text(startup._desktop_contents() + "Hidden=true\n")
    before = target.lstat().st_ino, target.read_bytes() if target.exists() else None
    with pytest.raises(FileExistsError, match="保留"):
        if action == "menu":
            startup.install_desktop_launcher()
        else:
            startup.set_login_autostart(action == "enable")
    assert old_menu.read_text() == old
    assert (target.lstat().st_ino, target.read_bytes() if target.exists() else None) == before
    assert (other.read_text() if other.exists() else None) == (
        None if case == "broken" else startup._desktop_contents()
    )


@pytest.mark.parametrize("case", ["managed", "hidden", "other_checkout"])
def test_login_checkbox_reflects_the_current_checkout_only(tmp_path, monkeypatch, case):
    """手改或异地登录项不代表本树自启，勾选失败也不能覆盖原项。"""
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path / "config"))
    startup.set_login_autostart(True)
    login = startup.autostart_path()
    if case == "hidden":
        login.write_text(login.read_text() + "Hidden=true\n")
    elif case == "other_checkout":
        login.write_text(login.read_text().replace(str(startup.PROJECT_ROOT), "/other/checkout"))
    before = login.read_bytes()
    window, ros = _startup_window(tmp_path / "prefs.json", _FakeEnvironment())
    try:
        assert window.windowTitle() == "ground_station"
        box = window.login_autostart_checkbox
        assert box.isChecked() == (case == "managed")
        box.click()
        assert not box.isChecked() and not ros.calls
        if case == "managed":
            assert not login.exists()
        else:
            assert login.read_bytes() == before
    finally:
        _close_window(window)


@pytest.mark.parametrize("launcher", [None, "start_ground_v5.sh", "start_ground_all.sh"])
def test_ui_entry_selects_matching_window_and_theme(tmp_path, launcher) -> None:
    """用替身截取公共脚本参数，独立进程核对主窗和主题，不启动 ROS 或触发退出清理。"""
    qt_args = ["-platform", "offscreen", "-name", "Ground Station"]
    args = qt_args
    if launcher:
        directory = tmp_path / "ground scripts"
        directory.mkdir()
        script = shutil.copy(startup.PROJECT_ROOT / "scripts" / "ground" / launcher, directory)
        (directory / "start_ground_station.sh").write_text('printf "%s\\n" "$@"\n', encoding="utf-8")
        args = subprocess.check_output([script, *qt_args], text=True).splitlines()
    ui, remaining = _select_ui(args)
    assert (ui, remaining) == ("ground_station", qt_args)
    for alias in ("ground_station", "v5"):
        assert _select_ui(["--ui", alias, *args]) == (ui, remaining)
    check = """
from ground_station_core.qt_ui import GroundStationWindow, active_theme
print(GroundStationWindow.__module__, active_theme.__name__)
"""
    output = subprocess.check_output(
        [sys.executable, "-c", check],
        env={**os.environ, "GROUND_STATION_UI": "legacy"}, cwd=startup.PROJECT_ROOT, text=True,
    )
    assert output.strip() == "ground_station_core.qt_ui.main_window ground_station_core.qt_ui.theme"


def test_media_tools_use_station_theme_without_loading_the_flight_window():
    """独立媒体工具可复用同一主题，只有索取主窗时才组装飞行客户端。"""
    check = """
import sys
from ground_station_core.qt_ui import active_theme, theme
from video_service import file_manager_app
from video_service.camera_app import downcam_panel, live_view, panel
assert active_theme is theme is live_view.active_theme is downcam_panel.active_theme is file_manager_app.active_theme
assert not set(sys.modules).intersection({
    "ground_station_core.qt_ui.main_window", "ground_station_core.environment",
    "ground_station_core.ros_controller", "ground_station_core.upstream.service",
})
from ground_station_core.qt_ui import GroundStationWindow
from ground_station_core.qt_ui.main_window import GroundStationWindow as Window
assert GroundStationWindow is Window
"""
    subprocess.run([sys.executable, "-B", "-c", check], cwd=startup.PROJECT_ROOT, check=True)


def test_removed_window_is_not_a_launch_option():
    with pytest.raises(SystemExit) as error:
        _select_ui(["--ui", "legacy"])
    assert error.value.code == 2


def test_station_keeps_editor_and_connection_gates(tmp_path) -> None:
    """未连接时锁定，进入替身仿真后可编辑但不会发送任务。"""
    _application()
    ros = _FakeRosController(EventLog(), _operational_snapshot(armed=False))
    window = GroundStationWindow(
        ros_controller=ros,
        environment=_FakeEnvironment(),
        upstream_service=_FakeUpstreamService(),
        startup_preferences_path=tmp_path / "startup.json",
    )
    try:
        window.show()
        assert window.workspace is not None
        assert not window.waypoints.add_button.isEnabled()
        _connect_simulation(window)
        window._refresh()
        window.waypoints.add_button.click()
        assert window.waypoints.table.rowCount() == 1
        assert not window.waypoints.send_button.isEnabled() and not ros.calls
    finally:
        _close_window(window)
