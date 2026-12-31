"""A common moving box must hide the print, block a ray and intersect the swept body."""

import numpy as np
import pytest

from visual_simulation.camera import Renderer, image_camera, load_camera
from visual_simulation.experiment import load_experiment
from visual_simulation.geometry import boxes_at
from visual_simulation.scanner import clearance, first_hits
from visual_simulation.scene import load_scene


def test_moving_box_occlusion_and_clearance_between_samples():
    scene = load_scene("fuyang")
    box = {"id": "cart", "center": [-0.05, -1, 0.6], "size": [0.25, 0.3, 0.3],
               "active_s": [1, 3], "velocity_m_s": [0, 1, 0]}
    scene["world"]["boxes"].append(box)
    renderer = Renderer(scene, image_camera(load_camera(), load_experiment()["video"]))
    pose = [-0.157, 0, 1.25, 0, 0, 0]
    renderer.prepare()
    normal, hidden = [renderer.render(pose, t=t) for t in (1, 2)]
    assert not np.array_equal(normal, hidden)
    assert np.array_equal(normal, renderer.render(pose, t=3))
    assert [renderer.annotations(pose, t=t)["tags"][0]["visible"] for t in (1, 2, 3)] == [True, False, True]
    assert not boxes_at([box], 3)
    assert first_hits([-0.05, 0, 1.235], np.array([[0, 0, -1.0]]), boxes_at([box], 2))[0] == pytest.approx(0.485)
    truth = [{"pose": [-0.05, 0, 0.6, 0, 0, 0], "t": t} for t in (0, 4)]
    result = clearance(truth, [box])
    assert result["collision"] and 1.8 < result["t"] < 2.2
    assert box["center"] == [-0.05, -1, 0.6]
    box["velocity_m_s"] = [0, 1]
    with pytest.raises(ValueError, match="velocity_m_s"):
        load_scene(scene)


def test_resident_plan_validation():
    with pytest.raises(ValueError, match="inspection"):
        load_experiment({"inspection_rounds": ["normal"]})
    with pytest.raises(ValueError, match="inspection_rounds"):
        load_experiment({"inspection": True, "correction": "multi", "inspection_rounds": ["unknown"]})


def test_no_simulated_planner_for_remote_inspection():
    with pytest.raises(ValueError, match="CHECK_LINE"):
        load_experiment({"inspection": True, "correction": "multi", "strategy": "hover_on_obstacle"})


def test_parallel_rays_and_pruning_keep_all_contacts():
    boxes = [{"id": str(i), "center": [i, 0, 1], "size": [1, 1, 1]} for i in (10, 2, 3, 50)]
    values = first_hits([0, .5, 1], np.array([[1., 0, 0], [-1., 0, 0], [0, 1., 0]]), boxes)
    assert list(values) == [1.5, np.inf, np.inf]
    assert first_hits([0, .5001, 1], np.array([[1., 0, 0]]), boxes)[0] == np.inf
    path = [{"t": t, "pose": [t, 0, 1, 0, 0, 0]} for t in (0, 4)]
    result = clearance(path, boxes)
    assert {v["box"] for v in result["contacts"]} == {"2", "3"}
    assert result["center_m"] == pytest.approx(-.5, abs=1e-5)


def test_rail_overlap_is_reported_independently_from_visual_mesh():
    from math import hypot

    from visual_simulation.factory import checked_asset
    from visual_simulation.recording import sha256
    from visual_simulation.scanner import contact_bounds

    world = load_scene("strawberry_jiande")["world"]
    path = checked_asset(world, "aircraft")
    rail = next(b for b in world["boxes"] if b["id"] == "rail-north")
    poses = [{"t": t, "pose": [t, 0, .10, 0, 0, 0]} for t in (0, .005)]
    primary = clearance(poses, [rail])
    # The nominal hub is 7.5 mm inside the aisle from the rail edge.
    assert primary["collision"] and primary["clearance_m"] == pytest.approx(hypot(.0075, .065) - .14)
    assert primary["tip_witness"] is None
    assets = {str(path): sha256(path)}
    result = contact_bounds(poses, world, primary, assets)
    assert result["checks"][0]["separated"]
    for row in poses:
        row["pose"][2] = .04
    assert clearance(poses, [rail])["collision"]
    assert not contact_bounds(poses, world, primary, assets)["checks"][0]["separated"]
    assert "error" in contact_bounds(poses, world, primary, {})


def test_crossing_intersects_a_swept_tip_with_clear_center():
    """Reproduce a recorded rear-rotor overlap at the actual FDM sample."""
    box = {"id": "crossing", "center": [2.5, -1.2, 1.5], "size": [.36, .36, 3.0],
           "active_s": [21, 29], "velocity_m_s": [0, .36, 0]}
    pose = [2.860684, .005533, 1.529145, .000028835, .02603215, .00036810]
    row = {"t": 23.191414583, "pose": pose}
    gap = clearance([row], [box])
    assert gap["part"] == "rotor -1,-1" and gap["center_m"] > 0
    witness = gap["tip_witness"]
    assert witness["signed_m"] < 0 and witness["t"] == row["t"]
    assert np.all(np.abs(np.subtract(witness["tip_enu_m"], witness["center_enu_m"])) < np.array(box["size"])/2)
    assert not clearance([row], [dict(box, velocity_m_s=[0, .30, 0])])["collision"]


def test_virtual_odin_acknowledges_source_without_sending_truth():
    import socket

    from visual_simulation.sitl.odometry import MEASUREMENT, RECEIPT, Publisher

    class Stack:
        def spawn(self, name, args, *, pass_fds):
            self.peer = socket.fromfd(pass_fds[0], socket.AF_UNIX, socket.SOCK_SEQPACKET)
            self.peer.send(b"ready")

    stack = Stack()
    publisher = Publisher(stack)
    raw = {"pose": [1.] * 6, "velocity": [2.] * 3, "gyro": [3.] * 3}
    truth = [4.] * 6
    with publisher.channel, stack.peer:
        publisher.submit(7, (raw, {"bias": [8., 9.]}), truth)
        assert MEASUREMENT.unpack(stack.peer.recv(1024)) == (7, *raw["pose"], *raw["velocity"], *raw["gyro"])
        assert list(publisher.receipts()) == []
        stack.peer.send(RECEIPT.pack(7, 8, 9, 4))
        result, = publisher.receipts(finish=True)
        assert result[2] is truth and result[3:] == (8, 9, 4)
        publisher.submit(10, (raw, {}), truth)
        stack.peer.send(RECEIPT.pack(7, 11, 12, 7))
        with pytest.raises(RuntimeError, match="不一致"):
            list(publisher.receipts())
