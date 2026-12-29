"""不启动 Qt 或 ROS，逐步核对组合动作与进度。"""

import pytest

from ground_station_core.models import CommandResult
from ground_station_core.upstream.sequence import (
    Abort,
    Advance,
    Complete,
    FlightSequence,
    result_transition,
)


@pytest.mark.parametrize(("kind", "phase", "expected"), [
    ("inspection", "takeoff", Advance("waypoints_pending")),
    ("return", "waypoints", Advance("land_pending")),
    ("inspection", "land", Advance("standby", finish_inspection=True)),
    ("return", "land", Advance("standby")),
    ("abnormal", "clear_abnormal", Complete("异常已清除，允许发送待机 01")),
])
def test_result_transition_requires_current_final_ticket(kind, phase, expected):
    """只计算下一步，留给调用方按原顺序消费终态、移交和清票。"""
    seq = FlightSequence(kind, phase, ticket=8)
    assert result_transition(seq, None) is None
    assert result_transition(seq, CommandResult(1, 7, phase, False, "迟到")) is None
    assert result_transition(seq, CommandResult(2, 8, phase, True, "进度", final=False)) is None
    assert result_transition(seq, CommandResult(3, 8, phase, False, "拒绝")) == Abort(f"{phase} 阶段失败：拒绝")
    assert result_transition(seq, CommandResult(4, 8, phase, True, "完成")) == expected
    assert (seq.phase, seq.ticket) == (phase, 8)
