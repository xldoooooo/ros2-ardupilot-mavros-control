"""Exercise HZ file selection and delivery accounting without remote access."""

import pytest

from visual_simulation.ue import bench, hz


def test_sync_conflicts_do_not_overwrite_edits():
    assert hz.changed({"mesh": "new"}, {"mesh": "before", "extra": "hz"}, {"mesh": "before"}) == {"mesh": "new"}
    for baseline in ({}, {"mesh": "before"}):
        with pytest.raises(RuntimeError, match="保留"):
            hz.changed({"mesh": "new"}, {"mesh": "elsewhere"}, baseline)


def test_explore_previews_and_fonts_are_scoped_to_the_menu(tmp_path):
    """Stage the Chinese typefaces and local UE stills, not unrelated project media."""
    for folder in ("Content/Explore", "Content/Farm"):
        target = tmp_path / folder
        target.mkdir(parents=True)
        for name in ("aisle.jpg", "Bold.otf", "OFL.txt", "notes.txt", "original.mp4", "demo.bin"):
            (target / name).write_bytes(b"fixture")
    assert set(hz.files_at(tmp_path, hz.SOURCES)) == {
        "Content/Explore/aisle.jpg", "Content/Explore/Bold.otf", "Content/Explore/OFL.txt"
    }


def test_only_generated_data_is_synced(tmp_path):
    for model in ("01", "03", "04", "other"):
        folder = tmp_path / "fuyang" / "aircraft" / model
        folder.mkdir(parents=True)
        for item in ("geometry.bin", "scene.json", "private.jpg"):
            (folder / item).write_bytes(b"fixture")
    assert set(hz.files_at(tmp_path, ("fuyang",))) == {
        f"fuyang/aircraft/{model}/{item}" for model in ("03", "04") for item in ("geometry.bin", "scene.json")
    }
    farm = tmp_path / "jiande"
    (farm / "detail").mkdir(parents=True)
    for name in ("geometry.bin", "detail/scene.json", "hall-relief.png", "private.jpg", "bake.json"):
        (farm / name).write_bytes(b"fixture")
    assert set(hz.files_at(tmp_path, ("jiande",))) == {
        "jiande/geometry.bin", "jiande/detail/scene.json", "jiande/hall-relief.png"
    }
    (farm / "slab.jpg").symlink_to(farm / "private.jpg")
    with pytest.raises(ValueError):
        hz.files_at(tmp_path, ("jiande",))
    for unsafe in ("../a", "a/../b", "/data", "a//b", "x\\y"):
        with pytest.raises(ValueError):
            hz.safe_name(unsafe)


def test_jpeg_completion_order_and_missing_camera(tmp_path):
    (tmp_path / "options.txt").write_text("-Sensors=both\n")
    (tmp_path / "frames.csv").write_text("frame,t,wall_s\n0,0,0\n1,0.5,1\n2,1,2\n")
    (tmp_path / "delivery.csv").write_text(
        "sensor,frame,request_s,done_s,readback_ms,encode_ms,deliver_ms\n"
        "down,0,10,12.5,1,2,3\ndown,1,11,12,1,2,3\ndown,1,12,13,1,2,3\n"
    )
    report = bench.summarize(tmp_path)
    assert report["render"]["replay_ratio"] == 0.5
    assert report["down"]["effective_hz"] == 2
    assert report["down"]["missing"] == report["down"]["extra"] == report["down"]["reordered"] == 1
    assert report["gimbal"]["missing"] == 3
    assert report["gimbal"]["interval_ms"] is None
