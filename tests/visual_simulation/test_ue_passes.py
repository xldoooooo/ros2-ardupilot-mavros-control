"""Check Unreal's delayed GPU samples and replay step markers independently."""

import pytest

from visual_simulation.ue.passes import summarize


def test_profile_excludes_warmup_and_missing_end_of_pipe_rows(tmp_path):
    """UE appends the complete header and emits zeroes for unreported counters."""
    (tmp_path / "frames.csv").write_text("step,frame\n0,192\n1,193\n")
    (tmp_path / "passes.csv").write_text(
        "EVENTS,FarmOrdinal,GPUTime,GPU/Basepass\n"
        "warmup,0,80,50\n"
        ",1,10,3,200,0,8.5\n"
        ",0,11,2,180,4096,0\n"
        ",2,12,0,0,4200,0\n"
        "flush,0,99,90,250,6500,50\n"
        "EVENTS,FarmOrdinal,GPUTime,GPU/Basepass,RHI/DrawCalls,GPUMem/LocalUsedMB,PSO/GraphicsPSOHitchTime\n"
        "[HasHeaderRowAtEnd],1\n"
    )
    result = summarize(tmp_path)
    assert (result["source_steps"], result["engine_frames"], result["graphics_frames"]) == (2, 3, 2)
    assert result["time_ms"]["GPUTime"]["median"] == 11
    assert result["graphics_exclusive_ms"]["Basepass"]["mean"] == 2.5
    assert result["counters"]["RHI/DrawCalls"]["mean"] == 190
    assert result["counters"]["GPUMem/LocalUsedMB"]["samples"] == 2
    assert result["pso_hitches"] == [{"step": 0, "timer": "PSO/GraphicsPSOHitchTime", "ms": 8.5}]

    (tmp_path / "frames.csv").write_text("step,frame\n0,192\n1,193\n2,194\n")
    with pytest.raises(ValueError, match="frames.csv"):
        summarize(tmp_path)
