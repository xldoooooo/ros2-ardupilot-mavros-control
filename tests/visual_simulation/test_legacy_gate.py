"""Verify fail-closed ownership checks for the unmodified lightweight SITL."""

import pytest

from visual_simulation.sitl import legacy_gate


def test_lightweight_requires_single_arducopter_with_mavproxy_and_mavros(monkeypatch):
    rows = [
        '0 0 127.0.0.1:5762 127.0.0.1:42001 users:(("arducopter",pid=10,fd=3))',
        '0 0 127.0.0.1:5760 127.0.0.1:42000 users:(("arducopter",pid=10,fd=4))',
        '0 0 127.0.0.1:42000 127.0.0.1:5760 users:(("python",pid=20,fd=5))',
        '0 0 127.0.0.1:42001 127.0.0.1:5762 users:(("mavros",pid=30,fd=6))',
    ]
    identities = {"10": "SITL", "11": "SITL", "20": "MAVProxy", "30": "MAVROS"}
    monkeypatch.setattr(legacy_gate, "_owner", identities.__getitem__)
    tcp = "\n".join(rows)
    assert legacy_gate.verify_links(tcp, "") == {"SITL": "10", "MAVProxy": "20", "MAVROS": "30"}
    for invalid in (
        tcp.replace("pid=10", "pid=11", 1),
        tcp.replace("pid=20", "pid=30"),
        "\n".join(rows[:-1]),
        tcp + "\n" + rows[0],
    ):
        with pytest.raises(RuntimeError, match="端点归属"):
            legacy_gate.verify_links(invalid, "")
    with pytest.raises(RuntimeError, match="非回环"):
        legacy_gate.verify_links(tcp, "0 0 127.0.0.1:41001 192.0.2.4:1234")
    with pytest.raises(RuntimeError, match="连接不匹配"):
        legacy_gate.verify_links(tcp.replace("42000", "42002", 1), "")
