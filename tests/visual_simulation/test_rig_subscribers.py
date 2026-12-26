"""Round-trip rig pixels through real ROS 2 and HTTP in a fresh loopback-only namespace."""

import http.client
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import pytest

from visual_simulation.camera_rig import cameras, editable_rig
from visual_simulation.sitl.isolation import DOMAIN, ROOT, check_namespace, local_env
from visual_simulation.sitl.rig_outputs import CameraTopics, MjpegStream


@pytest.mark.integration
def test_private_image_subscribers(tmp_path):
    """Keep DDS, shared memory and the read-only HTTP server out of the host graph."""
    setup = """
ip link set lo up
mount -t tmpfs -o mode=1777 tmpfs /dev/shm
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH"
exec "$1" "$2"
"""
    env = dict(local_env(), ROS_HOME=str(tmp_path), ROS_LOG_DIR=str(tmp_path))
    result = subprocess.run(
        ["unshare", "--map-root-user", "--net", "--ipc", "--mount", "--pid", "--fork",
         "--kill-child", "--mount-proc", "--", "bash", "-ec", setup, "rig-test",
         sys.executable, str(Path(__file__).resolve())],
        env=env, cwd=ROOT, capture_output=True, text=True, timeout=30, check=False,
    )
    if result.returncode and result.stderr.startswith("unshare:") and "Operation not permitted" in result.stderr:
        pytest.skip("当前环境不允许创建隔离命名空间，未启动 ROS 或 HTTP")
    assert result.returncode == 0, result.stderr


def _mjpeg(jpeg, stamp):
    stream = MjpegStream("gimbal_left")
    connection = http.client.HTTPConnection("127.0.0.1", stream.server.server_port, timeout=5)
    try:
        connection.request("GET", "/gimbal_right.mjpg")
        assert connection.getresponse().status == 404
        connection.request("GET", "/gimbal_left.mjpg")
        with connection.getresponse() as reply:
            assert reply.status == 200
            deadline = time.monotonic() + 5
            while not stream.readers:
                assert time.monotonic() < deadline
                time.sleep(.001)
            stream.publish({"seq": 11, "stamp_ns": stamp}, jpeg)
            assert reply.readline() == b"--jpeg\r\n"
            assert reply.readline() == b"Content-Type: image/jpeg\r\n"
            assert int(reply.readline().split(b": ")[1]) == len(jpeg)
            assert reply.readline() == b"X-Sequence: 11\r\n"
            assert int(reply.readline().split(b": ")[1]) == stamp
            assert reply.readline() == b"\r\n" and reply.read(len(jpeg)) == jpeg
    finally:
        connection.close()
        stream.close()


def _private_graph():
    """Exercise the original 04 output grids and both ROS topic modes on one clock."""
    check_namespace()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image

    rig = editable_rig("04")
    rig["instances"][0]["output_mode"] = "raw"
    for camera in rig["instances"]:
        camera["outputs"]["ros"] = True
    selected = cameras(rig)
    rclpy.init(args=[], domain_id=DOMAIN)
    node = rclpy.create_node("simulation_rig_test")
    try:
        topics = {name: CameraTopics(node, camera) for name, camera in selected.items()}
        assert not any(topic.subscribed() for topic in topics.values())
        received = {name: {} for name in selected}
        encoded = {}
        for name, camera in selected.items():
            pixels = np.full((camera["height"], camera["width"], 3), 60 * (len(encoded) + 1), "u1")
            encoded[name] = cv2.imencode(".jpg", pixels)[1].tobytes()
            mode = "image_raw" if name == "down" else "image_rect"
            assert topics[name].topics["image"] == f"/visual_simulation/{name}/{mode}"
            for key, kind in (("image", Image), ("compressed", CompressedImage), ("camera_info", CameraInfo)):
                def receive(msg, camera_id=name, output=key):
                    received[camera_id][output] = msg

                node.create_subscription(kind, topics[name].topics[key], receive, qos_profile_sensor_data)
        deadline = time.monotonic() + 10
        while not all(p.get_subscription_count() for topic in topics.values() for p in topic.publishers.values()):
            assert time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=.01)
        stamp = time.time_ns()
        for name, topic in topics.items():
            assert len(topic.publish(stamp, encoded[name])) == 3
        while not all(len(row) == 3 for row in received.values()):
            assert time.monotonic() < deadline
            rclpy.spin_once(node, timeout_sec=.1)
        for name, messages in received.items():
            for msg in messages.values():
                assert msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec == stamp
                assert msg.header.frame_id == f"virtual_{name}_optical"
            lens = selected[name]["algorithm"]
            image, info = messages["image"], messages["camera_info"]
            assert info.height == image.height == lens["height"]
            assert info.width == image.width == lens["width"]
            assert image.encoding == "bgr8" and image.step == info.width * 3
            assert bytes(messages["compressed"].data) == encoded[name]
            pixels = cv2.imdecode(np.frombuffer(encoded[name], np.uint8), cv2.IMREAD_COLOR)
            assert np.array_equal(np.frombuffer(image.data, np.uint8), pixels.ravel())
            assert np.array_equal(np.ravel(lens["K"]), info.k) and np.array_equal(lens["D"], info.d)
        _mjpeg(encoded["gimbal_left"], stamp)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    _private_graph()
