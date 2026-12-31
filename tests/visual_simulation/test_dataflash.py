"""Independent packed DataFlash fixtures, including malformed and incomplete records."""

import json
import subprocess
import sys
from struct import calcsize, pack
from types import SimpleNamespace

import numpy as np
import pytest

from visual_simulation.flight_log import _native, open_log
from visual_simulation.flight_log.build import build

SYNC = b"\xa3\x95"  # Two sync bytes, then a one-byte type.


def declaration(key, length, name, codes, labels):
    return pack("<3sBB4s16s64s", SYNC + b"\x80", key, length, name, codes, labels)


FMT = declaration(128, 89, b"FMT", b"BBnNZ", b"Type,Length,Name,Format,Columns")


@pytest.fixture(scope="module", autouse=True)
def native_index():
    """Run the production compiler entry point on fresh checkouts."""
    if not _native.binary().is_file():
        build()


def test_wire_types_order_ownership_and_interleaved_declarations(tmp_path):
    path = tmp_path / "多实例.bin"
    payload = pack("<QqbBhHiIfdB", 2**64 - 1, -2**63, -128, 255, -32768, 65535,
                   -2**31, 2**32 - 1, np.inf, np.nan, 31)
    row = SYNC + b"\0" + payload
    edge = declaration(0, len(row), b"EDGE", b"QqbBhHiIfdM", b"TimeUS,q,b,B,h,H,i,I,f,d,Mode")
    samples = tuple(range(-16, 16))
    # Sync pairs and FMT signatures in a payload have no framing meaning.
    data = SYNC + b"\xff" + pack("<4s16s64s32h", b"TEST", SYNC + b"\x80", b"a\0b", *samples)
    batch = declaration(255, len(data), b"TEST", b"nNZa", b"s,m,l,Acc")
    empty = declaration(1, 67, b"NONE", b"a", b"xyz")
    prefix = FMT + edge + row + batch + data + edge
    path.write_bytes(prefix + row + empty)
    with open_log(str(path)) as log:
        assert log.counts == {"FMT": 5, "EDGE": 2, "TEST": 1}
        assert log.message_ids == {"FMT": 128, "EDGE": 0, "TEST": 255, "NONE": 1}
        offsets = log.offsets("EDGE")
        assert offsets.tolist() == [178, len(prefix)] and offsets.dtype == np.uint32
        with pytest.raises(ValueError):
            offsets.flags.writeable = True
        assert log.read("NONE", ["xyz"])["xyz"].shape == (0, 32)
        assert log.fields("TEST") == ("s", "m", "l", "Acc")
        names = list(reversed(log.fields("EDGE")))
        values = log.read("EDGE", names)
        assert list(values) == names
        for field, value in values.items():
            np.testing.assert_array_equal(value, log.read("EDGE", field)[field])
            assert value.flags.owndata and value.flags.c_contiguous
        strings = log.read("TEST", ["m", "s", "l", "Acc"])
        xyz = log.read("TEST", ["Acc"])["Acc"]
        assert log.read("FMT", []) == {}
        with pytest.raises(KeyError):
            log.read("EDGE", ["missing"])
        with pytest.raises(KeyError):
            log.offsets("missing")
    log.close()
    with pytest.raises(ValueError, match="已关闭"):
        log.read("EDGE", ["TimeUS"])
    assert offsets[1] == len(prefix)
    assert values["TimeUS"].tolist() == [2**64 - 1] * 2 and values["TimeUS"].dtype == np.uint64
    assert [int(values[k][0]) for k in "qbBhHiI"] == [-2**63, -128, 255, -32768, 65535, -2**31, 2**32 - 1]
    assert np.isnan(values["d"]).all() and np.isposinf(values["f"]).all() and values["Mode"][0] == 31
    assert [strings[k][0] for k in ("s", "m", "l")] == [b"TEST", SYNC + b"\x80", b"a\0b"]
    assert xyz.shape == (1, 32) and xyz.dtype == np.int16 and xyz.flags.owndata
    np.testing.assert_array_equal(xyz, [samples])
    np.testing.assert_array_equal(xyz, strings["Acc"])


def test_fixed_point_raw_integer_clock_and_late_unit_tables(tmp_path):
    path = tmp_path / "fields.BIN"
    raw = (2**53 + 1, 3, -57, 65535, -2**31, 2**32 - 1, -1234567890)
    row = SYNC + b"\x01" + pack("<QBhHiIi", *raw)
    path.write_bytes(
        FMT + declaration(1, len(row), b"GPS", b"QBcCeEL", b"TimeUS,I,c,C,e,E,Lng") + row
        + declaration(2, 44, b"FMTU", b"QBNN", b"TimeUS,FmtType,UnitIds,MultIds")
        + SYNC + b"\x02" + pack("<QB16s16s", 5, 1, b"s#ddddU", b"F-BBBBG")
        + declaration(3, 76, b"UNIT", b"QbZ", b"TimeUS,Id,Label")
        + SYNC + b"\x03" + pack("<Qb64s", 6, ord("d"), b"deg")
        + declaration(4, 20, b"MULT", b"Qbd", b"TimeUS,Id,Mult")
        + SYNC + b"\x04" + pack("<Qbd", 7, ord("B"), 0.01)
    )
    with open_log(path) as log:
        names = log.fields("GPS")
        assert tuple(v.item() for v in log.read("GPS", names, raw=True).values()) == raw
        decoded = log.read("GPS", names)
        assert decoded["TimeUS"].item() == raw[0]
        for key, integer in zip(names[2:], raw[2:], strict=True):
            expected = integer / (1e7 if key == "Lng" else 100.)
            assert decoded[key].tobytes() == pack("<d", expected)
            assert log.read("GPS", key)[key].item() == expected
        info = log.metadata("GPS")
        assert info["I"].unit_id == "#" and info["Lng"].unit is None
        assert info["c"].unit == "deg" and info["c"].multiplier == 0.01
        assert info["TimeUS"].multiplier_id == "F" and info["TimeUS"].multiplier is None


def test_truncation_at_every_byte_and_optional_tail_policy(tmp_path):
    path = tmp_path / "cut.BIN"
    row = SYNC + b"\x07" + pack("<Q", 123)
    data = FMT + declaration(7, len(row), b"CLK", b"Q", b"TimeUS") + row + row
    boundaries = [0, 89, 178, 178 + len(row), len(data)]
    for length in range(1, len(data) + 1):
        path.write_bytes(data[:length])
        end = max(k for k in boundaries if k <= length)
        if length == end:
            with open_log(path) as log:
                assert log.truncated_at is None
            continue
        with pytest.raises(ValueError, match=f"offset {end}$"):
            open_log(path)
        if not end:
            with pytest.raises(ValueError, match="offset 0"):
                open_log(path, allow_truncated_tail=True)
            continue
        with pytest.warns(UserWarning, match=f"offset {end}"):
            log = open_log(path, allow_truncated_tail=True)
        with log:
            assert log.truncated_at == end
            assert log.counts.get("CLK", 0) == int(end > 178)


@pytest.mark.parametrize(("damage", "reason"), [
    (b"\0", "invalid sync"),
    (SYNC + b"\x05", "undeclared type"),
    (declaration(1, 2, b"A", b"B", b"X"), "invalid FMT length"),
    (declaration(0, 4, b"A", b"b", b"X"), "conflicting FMT"),
    (declaration(1, 4, b"A", b"B", b"X"), "conflicting FMT"),
    (declaration(1, 4, b"\xff", b"B", b"X"), "invalid FMT name"),
])
def test_no_resynchronization_or_silent_schema_changes(tmp_path, damage, reason):
    path = tmp_path / "broken.BIN"
    prefix = FMT + declaration(0, 4, b"A", b"B", b"X")
    path.write_bytes(prefix + damage + SYNC + b"\0\x01")
    with pytest.raises(ValueError, match=f"{reason}.*offset {len(prefix)}"):
        open_log(path, allow_truncated_tail=True)


@pytest.mark.parametrize(("codes", "labels"), [(b"?", b"A"), (b"BB", b"A,A"), (b"B", b"A"), (b"BB", b"A")])
def test_undecodable_message_does_not_disable_other_types(tmp_path, codes, labels):
    path = tmp_path / "partial.BIN"
    path.write_bytes(FMT + declaration(7, 5, b"BAD", codes, labels) + SYNC + b"\x07\0\0"
                     + declaration(8, 4, b"OK", b"B", b"x") + SYNC + b"\x08\xfe")
    with open_log(path) as log:
        with pytest.raises(ValueError, match="BAD FMT at offset 89"):
            log.read("BAD", ["A"])
        assert log.counts["BAD"] == 1 and log.read("OK", ["x"])["x"].tolist() == [254]


def test_unsupported_inputs_and_missing_library(tmp_path, monkeypatch):
    path = tmp_path / "log.BIN"
    path.touch()
    for invalid in (path, tmp_path / "folder.BIN", "tcp:127.0.0.1:5760", tmp_path / "log.txt"):
        with pytest.raises(ValueError):
            open_log(invalid)
    with pytest.raises(ValueError, match="PX4"):
        open_log("sample.ULG")
    path.write_bytes(FMT)
    _native._library.cache_clear()
    monkeypatch.setattr(_native, "binary", lambda: tmp_path / "missing.so")
    with pytest.raises(RuntimeError, match="visual_simulation.flight_log.build"):
        open_log(path)


def _messages():
    """A missing ARM start, a ground-only ARM, then an unclosed airborne interval."""
    formats = {
        1: (b"ARM", b"QB", b"TimeUS,ArmState"),
        2: (b"EV", b"QB", b"TimeUS,Id"),
        3: (b"XKF4", b"Qb", b"TimeUS,PI"),
        4: (b"XKF1", b"QBfffccCfff", b"TimeUS,C,PE,PN,PD,Roll,Pitch,Yaw,VE,VN,VD"),
        5: (b"VISP", b"QffffffQ", b"TimeUS,PX,PY,PZ,R,P,Y,RTimeUS"),
        6: (b"MODE", b"QB", b"TimeUS,ModeNum"),
    }
    layouts = {k: b"<" + codes.replace(b"c", b"h").replace(b"C", b"H")
               for k, (_, codes, _) in formats.items()}

    def frame(key, *values):
        return SYNC + bytes([key]) + pack(layouts[key], *values)

    def pose(t, lane, down=-1.):
        return frame(4, t, lane, 1., 2., down, 300, 500, 11500, .3, .4, -.2)

    header = FMT + b"".join(declaration(k, calcsize(layouts[k]) + 3, *spec) for k, spec in formats.items())
    return header + b"".join((
        frame(6, 100, 4), frame(3, 200, 0), frame(2, 1000, 28), pose(1050, 0),
        frame(5, 1100, 2., 1., -1., 3., 5., 115., 2**64 - 1),
        pose(1220, 0), pose(1220, 1), frame(3, 1220, 1), frame(1, 1300, 0), frame(2, 1310, 18),
        frame(1, 2000, 1), pose(2050, 1), frame(1, 2100, 0),
        frame(1, 3000, 1), frame(2, 3100, 28), pose(3120, 1, np.nan),
        # The intermediate PI is unchanged but separates two groups with stamp 3150.
        pose(3150, 1), frame(3, 3149, 1), frame(3, 3150, 0), pose(3170, 0),
    ))


def test_airborne_view_is_separate_and_reproducible(tmp_path, capsys):
    from visual_simulation.__main__ import main
    from visual_simulation.comparison import _fingerprint
    from visual_simulation.flight import intervals, read_flights
    from visual_simulation.recording import Recording, sha256

    path = tmp_path / "events.BIN"
    path.write_bytes(_messages())
    history = read_flights(path)
    assert [(row.start_us, row.end_us) for row in history] == [(2000, 2100), (3000, None)]
    first, last = read_flights(path, airborne=True)
    assert first.arm_number is None and last.arm_number == 2 and last.end_us is None
    assert first.events == [(1000, "mode", 4), (1220, "lane", 1)]
    assert first.ekf[0]["pose"] == first.extnav[0]["pose"]
    assert first.extnav[0]["remote_us"] == 2**64 - 1
    assert first.extnav[0]["reset"] is None and first.extnav[0]["valid"]
    assert [(r["source_us"], r["lane"]) for r in last.ekf] == [(3150, 1), (3170, 0)]
    choices = intervals(path)
    assert "未记录离地" in choices[0]["label"]
    assert [c["arm_number"] for c in choices if c["kind"] == "EV"] == [None, 2]
    args = ["from-log", str(path), "--camera", "standard"]
    assert main([*args, "--intervals"]) == 0
    listing = capsys.readouterr().out
    assert "缺少 ARM 起点" in listing and "未闭合" in listing and "EV 2" in listing
    catalog = tmp_path / "choices.json"
    assert main([*args, "--intervals", "--output", str(catalog)]) == 0
    assert json.loads(catalog.read_text()) == choices
    with pytest.raises(FileExistsError):
        main([*args, "--intervals", "--output", str(catalog)])
    output = tmp_path / "segment"
    assert main([*args, "--segment", "1", "--output", str(output)]) == 0
    record = Recording(output)
    info = record.manifest["flight"]
    assert info["segment"] == 1 and info["closed"] and "number" not in info and info["arm_number"] is None
    assert info["sha256"] == sha256(path) and "--segment 1" in record.manifest["reproduce"]
    assert [(e["event_id"], e["source_us"]) for e in record.streams["events"] if e["stage"] == "EV"] == [
        (28, 1000), (18, 1310)
    ]
    historical = dict(record.manifest, flight={"number": 1, "sha256": info["sha256"]})
    assert _fingerprint(historical) != _fingerprint(record.manifest)
    unfinished = tmp_path / "unfinished"
    assert main([*args, "--segment", "2", "--output", str(unfinished)]) == 0
    record = Recording(unfinished)
    assert not record.manifest["flight"]["closed"]
    assert [e["event_id"] for e in record.streams["events"] if e["stage"] == "EV"] == [28]
    with pytest.raises(ValueError, match="空中片段编号"):
        main([*args, "--segment", "3"])
    assert path.read_bytes() == _messages()


def test_reboot_and_optional_record_damage(tmp_path):
    from visual_simulation.flight import intervals, read_flights

    path = tmp_path / "restart.BIN"
    path.write_bytes(_messages() + SYNC + b"\3" + pack("<Qb", 0, 0))
    with pytest.raises(ValueError, match="XKF4.TimeUS 回退.*offset"):
        read_flights(path)
    path.write_bytes(_messages().replace(b"QffffffQ", b"Q?fffffQ"))
    with pytest.warns(UserWarning, match="跳过 VISP"):
        first, _ = read_flights(path, airborne=True)
    assert not first.extnav and len(first.ekf) == 2
    path.write_bytes(_messages().replace(b"TimeUS,Id", b"TimeUS,id"))
    with pytest.warns(UserWarning, match="跳过 EV"):
        assert [c["kind"] for c in intervals(path)] == ["ARM", "ARM"]
    with pytest.raises(ValueError, match="EV.Id"):
        read_flights(path, airborne=True)

    # A corrupt flag must not become a spurious ARM edge through bool(nan).
    path.write_bytes(FMT + declaration(1, 15, b"ARM", b"Qf", b"TimeUS,ArmState")
                     + SYNC + b"\1" + pack("<Qf", 100, np.nan))
    with pytest.raises(ValueError, match="ARM.ArmState 需要整数"):
        intervals(path)


def test_clean_interpreter_reads_flight_and_sitl_without_mavlink(tmp_path):
    """Reject even an attempted optional import in either offline path."""
    path = tmp_path / "events.BIN"
    path.write_bytes(_messages())
    logs = tmp_path / "sitl/logs"
    logs.mkdir(parents=True)
    (logs / "001.BIN").write_bytes(
        FMT + declaration(5, 27, b"SIM", b"Qffff", b"TimeUS,Q1,Q2,Q3,Q4")
        + SYNC + b"\5" + pack("<Qffff", 100, 1., 0., 0., 0.)
        + declaration(6, 47, b"SIM2", b"Qdddfff", b"TimeUS,PN,PE,PD,VN,VE,VD")
        + SYNC + b"\6" + pack("<Qdddfff", 101, 2., 1., -3., 4., 5., -6.)
        + declaration(7, 44, b"VISP", b"QQIBfffff", b"TimeUS,RTimeUS,CTimeMS,Ign,PX,PY,PZ,PErr,AErr")
        + SYNC + b"\7" + pack("<QQIBfffff", 103, 2**53 + 1, 2, 1, 2., 1., -3., .5, .25)
    )
    code = """
import sys
from pathlib import Path
class Reject:
    def find_spec(self, name, *args):
        if name.partition('.')[0] == 'pymavlink':
            raise AssertionError(name)
sys.meta_path.insert(0, Reject())
from visual_simulation.__main__ import main
from visual_simulation.sitl.study import _dataflash, _vision
assert main(['from-log', sys.argv[1], '--list']) == 0
sim, state, vision = _dataflash(Path(sys.argv[1]).parent)
assert [v.item() for v in sim.values()] == [100, 1, 0, 0, 0]
assert [v.item() for v in state.values()] == [101, 1, 2, 3, 5, 4, 6]
assert [v.item() for v in vision.values()] == [103, 2**53 + 1, 2, 1, 1, 2, 3, .5, .25]
row = dict(stamp_ns=(2**53 + 1) * 1000, pose=[1, 2, 3], source_s=0.001)
result = _vision(vision, {"extnav": [row]}, [row])
assert result["paired"] == 1 and result["xyz_m"]["max"] == 0
row["stamp_ns"] -= 1000
assert _vision(vision, {"extnav": [row]}, [row])["paired"] == 0
assert 'pymavlink' not in sys.modules
"""
    subprocess.run([sys.executable, "-B", "-c", code, path], check=True)


def test_study_refuses_to_merge_across_reboot(tmp_path):
    from visual_simulation.sitl.study import _dataflash

    logs = tmp_path / "sitl/logs"
    logs.mkdir(parents=True)
    for i, stamp in enumerate((500, 20)):
        (logs / f"{i}.BIN").write_bytes(
            FMT + declaration(5, 27, b"SIM", b"Qffff", b"TimeUS,Q1,Q2,Q3,Q4")
            + SYNC + b"\5" + pack("<Qffff", stamp, 1., 0., 0., 0.)
        )
    with pytest.raises(ValueError, match="1.BIN.*SIM.TimeUS 回退.*offset 178"):
        _dataflash(tmp_path)


def test_audit_matches_full_unsigned_remote_microseconds(tmp_path):
    from visual_simulation.flight_audit import _dataflash

    logs = tmp_path / "sitl/logs"
    logs.mkdir(parents=True)
    # Give the first observed segment an actual ARM start for the historical audit.
    data = _messages().split(SYNC + b"\x01" + pack("<QB", 2000, 1))[0]
    start = SYNC + b"\x02" + pack("<QB", 1000, 28)
    (logs / "1.BIN").write_bytes(data.replace(start, SYNC + b"\x01" + pack("<QB", 900, 1)))
    row = {"stamp_ns": (2**64 - 1) * 1000, "pose": [1, 2, 1], "t": 0., "source_s": 0.}
    record = SimpleNamespace(path=tmp_path, streams={"truth": [row], "extnav": [row]})
    assert _dataflash(record)["flights"][0]["visp_matched"] == 1
    row["stamp_ns"] -= 1000
    assert _dataflash(record)["flights"][0]["visp_matched"] == 0
