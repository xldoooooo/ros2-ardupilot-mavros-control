"""Exercise batch scheduling and evidence reuse with offline sample records."""

import json
from threading import Barrier, Event

import pytest

from visual_simulation import __main__ as cli
from visual_simulation.recording import write_json


@pytest.mark.parametrize(("jobs", "options"), [(2, []), (1, ["--jobs", "2"])])
def test_parallel_batch_preserves_order_and_retry_paths(tmp_path, monkeypatch, jobs, options):
    plan, output = tmp_path / "plan.yaml", tmp_path / "out"
    plan.write_text(
        f"jobs: {jobs}\n"
        "defaults: {mode: sample, experiment: {sample: {hold_s: 0.1, pose: [0,0,1.25,0,0,0]}}}\n"
        "cases: [{name: a, seed: 1}, {name: b, seed: 2}, {name: a.attempt-2, seed: 3}]"
    )
    overlap, second_done = Barrier(2, timeout=10), Event()
    finished = []
    retry = False

    def fake(mode, scene, camera, experiment, folder, seed, **kwargs):
        if not retry and seed == 3:
            # This case name remains reserved even though its directory does not exist.
            raise RuntimeError("failed before creating a record")
        experiment["sample"]["hold_s"] = seed
        overlap.wait()
        assert experiment["sample"]["hold_s"] == seed
        if not retry and seed == 1:
            assert second_done.wait(10)
        folder.mkdir()
        failed = not retry and seed == 1
        summary = {"mode": mode, "seed": seed, "status": "failed" if failed else "complete", "camera": {"frames": 1}}
        (folder / "frames").mkdir()
        (folder / "frames/1.jpeg").write_bytes(b"sample")
        (folder / "timeline.jsonl").write_text('{"stream":"frames","path":"frames/1.jpeg"}\n')
        for name in ("manifest.json", "metrics.json"):
            write_json(folder / name, summary)
        finished.append(seed)
        if seed == 2:
            second_done.set()
        return int(failed)

    monkeypatch.setattr(cli, "run_experiment", fake)
    assert cli.main(["batch", str(plan), "--output", str(output), *options]) == 1
    assert finished == [2, 1]
    rows = json.loads((output / "batch.json").read_text())
    assert [(r["name"], r["outcome"]) for r in rows] == [
        ("a", "unmet"), ("b", "completed"), ("a.attempt-2", "incomplete")
    ]
    counts = json.loads((output / "summary.json").read_text())
    assert counts["completed"] == counts["unmet"] == counts["incomplete"] == 1

    retry = True
    assert cli._batch(plan, output, resume=True, jobs=2) == 0
    assert sorted(finished[2:]) == [1, 3]
    assert json.loads((output / "a/manifest.json").read_text())["status"] == "failed"
    rows = json.loads((output / "batch.json").read_text())
    assert [r["name"] for r in rows] == ["a", "b", "a.attempt-2"]
    assert [r["record"] for r in rows[1:]] == ["b", "a.attempt-2"]
    for seed, row in enumerate(rows, 1):
        record = json.loads((output / row["record"] / "manifest.json").read_text())
        assert row["passed"] and record["seed"] == seed and record["status"] == "complete"


@pytest.mark.parametrize("preflight", [False, True])
@pytest.mark.parametrize(
    ("jobs", "override"), [(0, None), (-1, None), (True, None), ("2", None), (1.5, None), (2, 0)]
)
def test_invalid_batch_jobs_create_no_output(tmp_path, monkeypatch, jobs, override, preflight):
    plan, output = tmp_path / "plan.yaml", tmp_path / "out"
    plan.write_text(json.dumps({"jobs": jobs, "cases": [{"name": "a"}]}))
    monkeypatch.setattr(cli, "run_experiment", lambda *a, **kw: pytest.fail("unexpected run"))
    with pytest.raises((TypeError, ValueError)):
        cli._batch(plan, output, jobs=override, preflight=preflight)
    assert not output.exists()


def test_parallel_preflight_creates_no_output(tmp_path, monkeypatch):
    plan, output = tmp_path / "plan.yaml", tmp_path / "out"
    plan.write_text("jobs: 2\ncases: [{name: a}, {name: b}]")
    monkeypatch.setattr(cli, "run_experiment", lambda *a, **kw: pytest.fail("unexpected run"))
    monkeypatch.setattr(cli, "resources", lambda spec: [])
    assert cli._batch(plan, output, preflight=True) == 0
    assert not output.exists()


def test_parallel_interrupt_drains_started_cases_and_leaves_the_rest_pending(tmp_path, monkeypatch):
    """A single parent interrupt propagates even though worker threads never receive SIGINT."""
    plan, output = tmp_path / "plan.yaml", tmp_path / "out"
    plan.write_text("jobs: 2\ncases: [{name: a}, {name: b}, {name: c}]")
    ready = Barrier(3, timeout=10)
    wait = cli.wait

    def interrupt(*args, **kwargs):
        ready.wait()
        monkeypatch.setattr(cli, "wait", wait)
        raise KeyboardInterrupt

    def run(mode, scene, camera, experiment, folder, seed, *, batch):
        folder.mkdir()
        ready.wait()
        assert batch.stopping.wait(10)
        for file in ("manifest.json", "metrics.json"):
            write_json(folder / file, {"mode": mode, "seed": seed, "status": "cancelled"})
        return 130

    monkeypatch.setattr(cli, "wait", interrupt)
    monkeypatch.setattr(cli, "run_experiment", run)
    assert cli._batch(plan, output) == 130
    rows = json.loads((output / "batch.json").read_text())
    assert [(r["name"], r["status"]) for r in rows] == [("a", "cancelled"), ("b", "cancelled")]
    assert not (output / "c").exists()


@pytest.mark.parametrize("force", [False, True])
def test_parallel_interrupt_during_submit_keeps_the_worker_result(tmp_path, monkeypatch, capsys, force):
    """Invoke the handler between submission and registration without signalling the test process."""
    import signal

    previous = signal.getsignal(signal.SIGINT)
    submit = cli.ThreadPoolExecutor.submit

    def interrupt(pool, *args):
        future = submit(pool, *args)
        handler = signal.getsignal(signal.SIGINT)
        handler(signal.SIGINT, None)
        if force:
            handler(signal.SIGINT, None)
        return future

    def run(*args, batch):
        assert batch.stopping.wait(10)
        raise KeyboardInterrupt

    monkeypatch.setattr(cli.ThreadPoolExecutor, "submit", interrupt)
    monkeypatch.setattr(cli, "run_experiment", run)
    pending = [({"name": name}, tmp_path / name) for name in ("a", "b")]
    rows = []
    assert cli._parallel(tmp_path / "plan.yaml", pending, 2, rows.append)
    assert [(r["name"], r["code"]) for r in rows] == [("a", 130)]
    assert signal.getsignal(signal.SIGINT) is previous
    assert ("已强制停止" in capsys.readouterr().err) is force


def test_summary_failure_still_allows_forced_shutdown(tmp_path, monkeypatch):
    """An interrupt while the other worker drains must reach its owner after a write failure."""
    import signal
    from unittest.mock import Mock

    from visual_simulation.sitl import isolation

    ready, forced = Event(), Event()
    process = Mock()
    process.poll.return_value = None
    process.stdin.close.side_effect = lambda: signal.getsignal(signal.SIGINT)(signal.SIGINT, None)
    process.kill.side_effect = forced.set
    monkeypatch.setattr(isolation, "CONTROL_LOCK", tmp_path / "control.lock")
    monkeypatch.setattr(isolation, "spawn", Mock(return_value=process))

    def run(path, name, batch):
        if name == "first":
            assert ready.wait(10)
            return {"code": 0}
        worker = batch.start({})
        ready.set()
        forced.wait(10)
        batch.finished(worker)
        return {"code": 130}

    monkeypatch.setattr(cli, "_run_case", run)
    collect = Mock(side_effect=OSError("summary full"))
    with pytest.raises(OSError, match="summary full"):
        cli._parallel(tmp_path / "plan.yaml", [("first",), ("second",)], 2, collect)
    collect.assert_called_once()
    process.stdin.close.assert_called_once()
    process.kill.assert_called_once()
    with isolation._control_lock():
        pass
