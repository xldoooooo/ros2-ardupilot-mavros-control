"""CSV 航点格式分派、内容校验、数量上限与示例文件回归。"""

from __future__ import annotations

import csv
import errno
import math
import os
import stat
from contextlib import contextmanager
from datetime import datetime
from pathlib import Path

import pytest

from ground_station_core.config import MAX_WAYPOINT_COUNT, PROJECT_ROOT
from ground_station_core.waypoint_io import (
    RouteTag,
    Waypoint,
    WaypointExportError,
    WaypointImportError,
    default_waypoint_export_path,
    load_route_file,
    load_waypoint_file,
    save_waypoint_file,
    waypoint_export_dialog_filter,
    waypoint_file_dialog_filter,
)


def test_example_csv_preserves_order_and_converts_yaw_to_radians() -> None:
    """交付示例可直接读取，位置不做相对偏移，偏航由角度转为弧度。"""
    waypoints = load_waypoint_file(PROJECT_ROOT / "examples/waypoints-example.csv")

    assert len(waypoints) == 5
    assert waypoints[0] == Waypoint(0.0, 0.0, 1.5, 0.0)
    assert waypoints[2][:3] == (2.0, 2.0, 1.8)
    assert math.isclose(waypoints[2][3], math.pi / 2.0)
    assert math.isclose(waypoints[-1][3], -math.pi / 2.0)


def test_csv_accepts_utf8_bom_trimmed_header_and_trailing_blank_lines(
    tmp_path: Path,
) -> None:
    """常见 UTF-8 BOM 和表头空格不会破坏严格的五列语义。"""
    source = tmp_path / "trimmed.CSV"
    source.write_text(
        "\ufeff INDEX , X , y ,z, yaw \n"
        "1, 1.25, -2.5, 3.75, 180\n\n",
        encoding="utf-8",
    )

    assert load_waypoint_file(source) == (
        Waypoint(1.25, -2.5, 3.75, math.pi),
    )


@pytest.mark.parametrize(
    ("body", "message"),
    (
        ("x,index,y,z,yaw\n1,0,0,1,0\n", "表头"),
        ("index,x,y,z,yaw\n2,0,0,1,0\n", "index 应为 1"),
        ("index,x,y,z,yaw\n1,nan,0,1,0\n", "有限数字"),
        ("index,x,y,z,yaw\n1,0,0,1,181\n", "yaw 超出允许范围"),
        ("index,x,y,z,yaw\n1,0,0,1\n", "应有 5 列"),
        ("index,x,y,z,yaw\n", "没有可导入"),
        ('index,x,y,z,yaw\n1,0,0,1,"0\n', "CSV 语法错误"),
        ("index,x,y,z,yaw\n1,0,0,1,0\n,,,,\n", "index 必须是整数"),
    ),
)
def test_csv_rejects_ambiguous_or_unsafe_rows(
    tmp_path: Path, body: str, message: str
) -> None:
    """格式或数值不合法时整体失败，禁止返回部分航点。"""
    source = tmp_path / "invalid.csv"
    source.write_text(body, encoding="utf-8")

    with pytest.raises(WaypointImportError, match=message):
        load_waypoint_file(source)


def test_csv_import_limit_matches_onboard_executor_limit(tmp_path: Path) -> None:
    """256 个航点可导入，第 257 个航点会使整个文件失败。"""
    valid = tmp_path / "maximum.csv"
    rows = ["index,x,y,z,yaw"]
    rows.extend(f"{index},{index},0,1,0" for index in range(1, MAX_WAYPOINT_COUNT + 1))
    valid.write_text("\n".join(rows) + "\n", encoding="utf-8")
    assert len(load_waypoint_file(valid)) == MAX_WAYPOINT_COUNT

    too_many = tmp_path / "too-many.csv"
    rows.append(f"{MAX_WAYPOINT_COUNT + 1},0,0,1,0")
    too_many.write_text("\n".join(rows) + "\n", encoding="utf-8")
    with pytest.raises(WaypointImportError, match="单次最多导入 256"):
        load_waypoint_file(too_many)


def test_file_format_dispatcher_exposes_csv_and_reserves_other_formats(
    tmp_path: Path,
) -> None:
    """选择器由格式表生成，尚未注册的 Excel 扩展名被明确拒绝。"""
    assert "*.csv" in waypoint_file_dialog_filter()
    assert "*.xlsx" not in waypoint_file_dialog_filter()

    with pytest.raises(WaypointImportError, match="当前支持：.csv"):
        load_waypoint_file(tmp_path / "future.xlsx")


def test_csv_export_uses_import_schema_and_round_trips_current_list(
    tmp_path: Path,
) -> None:
    """导出追加属性表头、保留顺序和角度单位，未写扩展名时自动补 CSV。"""
    waypoints = (
        (1.25, -2.5, 3.75, math.pi / 2.0),
        (-4.0, 5.5, 6.0, -math.pi),
    )

    destination = save_waypoint_file(tmp_path / "current-waypoints", waypoints)

    assert destination == tmp_path / "current-waypoints.csv"
    assert destination.read_text(encoding="utf-8").splitlines() == [
        "index,x,y,z,yaw,is_inspection,is_calibration,calibration_tag_id,continue_window",
        "1,1.25,-2.5,3.75,90,false,false,0,false",
        "2,-4,5.5,6,-180,false,false,0,false",
    ]
    loaded = load_waypoint_file(destination)
    assert len(loaded) == len(waypoints)
    for exported, original in zip(loaded, waypoints, strict=True):
        assert exported[:4] == pytest.approx(original)
        assert exported[4:] == (False, False, 0, False)


def test_export_path_filter_and_invalid_exports_are_rejected(tmp_path: Path) -> None:
    """默认名包含本地时间，保存过滤器与写入层都只接受 CSV。"""
    moment = datetime(2026, 9, 16, 8, 7, 6)
    assert default_waypoint_export_path(moment) == Path(
        "export/waypoints-export-20260916-080706.csv"
    )
    assert waypoint_export_dialog_filter() == "CSV 文件 (*.csv)"

    with pytest.raises(WaypointExportError, match="只能导出为 .csv"):
        save_waypoint_file(tmp_path / "waypoints.txt", ((0.0, 0.0, 1.0, 0.0),))
    with pytest.raises(WaypointExportError, match="列表为空"):
        save_waypoint_file(tmp_path / "empty.csv", ())


@pytest.mark.parametrize("failure", ["write", "sync", "close", "permission", "replace"])
def test_export_failure_preserves_previous_csv(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, failure: str,
) -> None:
    """写满、刷盘、关闭、权限或最终替换失败，旧 CSV 和权限都应保留。"""
    destination = tmp_path / "old.csv"
    original = b"index,x,y,z,yaw\n1,2,3,4,0\n"
    destination.write_bytes(original)
    before = destination.stat()

    def disk_full(*args):
        raise OSError(errno.ENOSPC, "disk full")

    if failure == "write":
        writer = csv.writer

        def fail_after_header(stream, **kwargs):
            output = writer(stream, **kwargs)

            class LimitedWriter:
                def writerow(self, row):
                    if row[0] != "index":
                        disk_full()
                    return output.writerow(row)

            return LimitedWriter()

        monkeypatch.setattr(csv, "writer", fail_after_header)
    elif failure == "sync":
        monkeypatch.setattr(os, "fsync", disk_full)
    elif failure == "close":
        fdopen = os.fdopen

        @contextmanager
        def fail_on_close(*args, **kwargs):
            with fdopen(*args, **kwargs) as stream:
                yield stream
            disk_full()

        monkeypatch.setattr(os, "fdopen", fail_on_close)
    elif failure == "permission":
        def deny_chmod(fd, mode):
            raise PermissionError(errno.EACCES, "cannot set permissions")

        monkeypatch.setattr(os, "fchmod", deny_chmod)
    else:
        def deny_replace(source, target):
            assert Path(source).parent == destination.parent
            assert Path(target) == destination
            assert destination.read_bytes() == original
            raise PermissionError(errno.EACCES, "cannot replace")

        monkeypatch.setattr(os, "replace", deny_replace)

    with pytest.raises(WaypointExportError, match="cannot replace|disk full|cannot set permissions"):
        save_waypoint_file(destination, (Waypoint(3., 4., 5., 0.),))
    assert destination.read_bytes() == original
    assert destination.stat().st_ino == before.st_ino
    assert destination.stat().st_mode == before.st_mode
    assert list(tmp_path.iterdir()) == [destination]


def test_export_keeps_changes_made_during_confirmation(tmp_path: Path) -> None:
    """确认只允许覆盖弹窗时那一版文件，不能覆盖随后到达的更新。"""
    destination = tmp_path / "route.csv"
    destination.write_bytes(b"old")

    def confirm(path):
        path.write_bytes(b"new version")
        return True

    with pytest.raises(WaypointExportError, match="目标已变化"):
        save_waypoint_file(destination, (Waypoint(3., 4., 5., 0.),), confirm_overwrite=confirm)
    assert destination.read_bytes() == b"new version"
    assert list(tmp_path.iterdir()) == [destination]


@pytest.mark.parametrize("kind", ["readonly", "symlink", "dangling", "hardlink"])
def test_export_rejects_readonly_and_link_targets(tmp_path: Path, kind: str) -> None:
    """目录可写也不绕过目标权限，不改写链接、其他文件或创建悬空链接的目标。"""
    destination = tmp_path / "chosen.csv"
    source = tmp_path / "original.csv"
    if kind != "dangling":
        source.write_bytes(b"old")
    if kind == "readonly":
        source.chmod(0o444)
        destination = source
    elif kind == "hardlink":
        destination.hardlink_to(source)
    else:
        destination.symlink_to(source)
    before = destination.lstat()
    existing = set(tmp_path.iterdir())

    with pytest.raises(WaypointExportError, match="只读|链接"):
        save_waypoint_file(destination, (Waypoint(3., 4., 5., 0.),))
    assert destination.lstat().st_ino == before.st_ino
    if kind == "dangling":
        assert not source.exists()
    else:
        assert source.read_bytes() == b"old"
    assert set(tmp_path.iterdir()) == existing


def test_export_replaces_legacy_csv_with_its_permissions(tmp_path: Path) -> None:
    """直接调用保留无后缀保存与覆盖用法，新文件遵守 umask，旧文件保留权限。"""
    destination = tmp_path / "route.csv"
    destination.write_text("index,x,y,z,yaw\n1,2,3,4,90\n")
    default_mode = stat.S_IMODE(destination.stat().st_mode)
    destination.chmod(0o640)
    points = load_waypoint_file(destination)
    assert save_waypoint_file(tmp_path / "route", points) == destination
    assert stat.S_IMODE(destination.stat().st_mode) == 0o640
    assert load_waypoint_file(destination) == points
    other = save_waypoint_file(tmp_path / "other", points)
    assert stat.S_IMODE(other.stat().st_mode) == default_mode
    assert set(tmp_path.iterdir()) == {destination, other}


def test_named_waypoint_defaults_and_updated_examples_are_ordinary() -> None:
    """旧四元素构造与全部既有示例均默认普通点，前四索引与属性一致。"""
    point = Waypoint(1.0, 2.0, 3.0, 0.5)
    assert point[:4] == (point.x, point.y, point.z, point.yaw)
    assert point[4:] == (False, False, 0, False)
    for source in (PROJECT_ROOT / "examples").glob("waypoints*.csv"):
        assert all(point[4:] == (False, False, 0, False) for point in load_waypoint_file(source))


def test_csv_round_trip_preserves_independent_flags_and_repeated_tag_ids(tmp_path: Path) -> None:
    """Tag 次序与重复不由 IO 判定；独立标志与窗口选项完整往返。"""
    points = (
        Waypoint(0.0, 0.0, 1.0, 0.0, True, True, 42, False),
        Waypoint(1.0, 2.0, 1.5, math.pi / 2.0, False, True, 7, True),
        Waypoint(3.0, 2.0, 2.0, 0.0, True, False, 42, True),
    )
    destination = save_waypoint_file(tmp_path / "attributes.csv", points)
    assert load_waypoint_file(destination) == points
    text = destination.read_text().replace("true", "1").replace("false", "0")
    destination.write_text(text)
    assert load_waypoint_file(destination) == points


@pytest.mark.parametrize(
    ("attributes", "message"),
    (
        ("maybe,false,0,false", "is_inspection.*布尔值"),
        ("false,,0,false", "is_calibration.*布尔值"),
        ("false,true,-1,false", "calibration_tag_id.*非负整数"),
        ("false,true,1.5,false", "calibration_tag_id.*非负整数"),
        ("false,true,2147483648,false", "calibration_tag_id.*非负32位整数"),
        ("false,true,true,false", "calibration_tag_id.*非负整数"),
        ("false,true,0,2", "continue_window.*布尔值"),
        ("false,true,0", "应有 9 列"),
    ),
)
def test_csv_rejects_invalid_waypoint_attributes(
    tmp_path: Path, attributes: str, message: str,
) -> None:
    """新字段必须明确合法，禁止空值、负 ID 或非布尔字符串静默变普通点。"""
    source = tmp_path / "invalid-attributes.csv"
    source.write_text(
        "index,x,y,z,yaw,is_inspection,is_calibration,calibration_tag_id,continue_window\n"
        f"1,0,0,1,0,{attributes}\n"
    )
    with pytest.raises(WaypointImportError, match=message):
        load_waypoint_file(source)


@pytest.mark.parametrize(
    ("field", "value"),
    (("is_inspection", "false"), ("is_calibration", 1), ("continue_window", None),
     ("calibration_tag_id", -1), ("calibration_tag_id", True), ("calibration_tag_id", 2**31)),
)
def test_csv_export_rejects_invalid_attribute_types(
    tmp_path: Path, field: str, value: object,
) -> None:
    """内存中的非法标志和 ID 不能被 bool/int 隐式转换后导出。"""
    point = Waypoint(0.0, 0.0, 1.0, 0.0)._replace(**{field: value})
    with pytest.raises(WaypointExportError, match=field):
        save_waypoint_file(tmp_path / "invalid.csv", (point,))


@pytest.mark.parametrize("extra_fields", [(True,), (True, False), (True, False, 0)])
def test_export_rejects_partial_behavior_records(tmp_path: Path, extra_fields: tuple) -> None:
    """五到七项输入不能借具名元组的默认值偷偷补齐。"""
    with pytest.raises(WaypointExportError, match="八项完整记录"):
        save_waypoint_file(tmp_path / "partial.csv", ((0.0, 0.0, 1.0, 0.0, *extra_fields),))


def test_route_shares_tags_and_retains_old_files(tmp_path: Path) -> None:
    """重复 ID 共享，普通点的默认 0 不引用 Tag 0。旧文件保持不带参数。"""
    first = Waypoint(1., 0., 1., math.pi / 2, True, True, 0)
    points = (first, Waypoint(2., 0., 1., 0.), first._replace(x=3.))
    tags = {0: RouteTag(1.2345678901234567, -2., -.05, 90., .175)}
    path = save_waypoint_file(tmp_path / "route", points, tags=tags)
    assert load_route_file(path).tags == tags
    assert load_route_file(path).waypoints == points
    lines = path.read_text().splitlines()
    assert lines[0].endswith(",tag_x,tag_y,tag_z,tag_yaw_deg,tag_size_m")
    assert lines[2].endswith(",,,,,")
    assert lines[1].split(",")[9:] == lines[3].split(",")[9:]
    with pytest.raises(WaypointImportError, match="ground_station"):
        load_waypoint_file(path)
    with pytest.raises(WaypointExportError, match="不完整"):
        save_waypoint_file(path, points, tags={0: RouteTag(x=0.)})
    assert path.read_text().splitlines() == lines
    assert not load_route_file(save_waypoint_file(path, points)).tags


@pytest.mark.parametrize(("values", "message"), [
    ("0,0,0,0,0", "大于 0"), ("0,0,0,0,-1", "大于 0"),
    ("0,0,0,,0.15", "不完整"), ("nan,0,0,0,0.15", "有限数字"),
    ("0,0,0,inf,0.15", "有限数字"), ("0,0,0,0,0.16", "冲突"),
])
def test_route_rejects_invalid_or_conflicting_tags(tmp_path: Path, values: str, message: str) -> None:
    path = tmp_path / "invalid-route.csv"
    path.write_text(
        "index,x,y,z,yaw,is_inspection,is_calibration,calibration_tag_id,continue_window,"
        "tag_x,tag_y,tag_z,tag_yaw_deg,tag_size_m\n"
        "1,0,0,1,0,false,true,2,false,0,0,0,0,0.15\n"
        f"2,1,0,1,0,false,true,2,false,{values}\n"
    )
    with pytest.raises(WaypointImportError, match=f"第 3 行 Tag 2.*{message}"):
        load_route_file(path)
