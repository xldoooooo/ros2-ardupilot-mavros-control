"""Read FCU landed-state reports and advertise the independent downcam recorder."""

import json
import logging
import os
import socket
import threading
import time
from pathlib import Path

import rclpy
import yaml
from correction_service.config import load_camera_profile
from mavros_msgs.msg import ExtendedState
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from project_configuration import config_dir
from video_service.camera_app.config import detect_lan_ipv4
from video_service.downcam_api import DowncamServer
from video_service.downcam_recorder import Recorder
from video_service.downcam_store import DowncamStore


def run(aircraft, root):
    """Status discovery and file transfers may fail without stopping flight recording."""
    store = DowncamStore(root, aircraft.name)
    recorder = Recorder(store, load_camera_profile(aircraft / 'correction'))
    params = yaml.safe_load((aircraft / 'control.yaml').read_text())
    prefix = params['/**']['ros__parameters'].get('mavros_prefix', '/mavros')
    node = rclpy.create_node('downcam_recorder')
    node.create_subscription(ExtendedState, prefix + '/extended_state',
                             lambda msg: recorder.landed_state(msg.landed_state), qos_profile_sensor_data)
    publisher = node.create_publisher(String, '/downcam/status', qos_profile_sensor_data)
    local = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    server = None
    refresh = 0.
    url = ''

    def publish():
        """Refresh the LAN address after DHCP changes, also allowing offline boot."""
        nonlocal server, refresh, url
        if time.monotonic() >= refresh:
            refresh = time.monotonic() + 10.
            try:
                if server is None:
                    server = DowncamServer(store, '127.0.0.1' if local else '')
                    threading.Thread(target=server.serve_forever, daemon=True).start()
                host = '127.0.0.1' if local else detect_lan_ipv4()
                url = f'http://{host}:{server.server_port}{server.prefix}'
            except OSError:
                logging.getLogger(__name__).exception('下视文件服务暂不可用')
        publisher.publish(String(data=json.dumps(dict(recorder.status(), api_url=url, live_version=1))))

    node.create_timer(1., publish)
    recorder.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        recorder.close()
        if server:
            server.shutdown()
            server.server_close()
        node.destroy_node()


def main():
    """Run exactly one automatic recorder for this host, independently of manual capture."""
    os.umask(0o077)
    aircraft = config_dir()
    if aircraft.name == 'simulation':
        raise SystemExit('请先选择机载档案')
    with socket.socket(socket.AF_UNIX) as lock:
        lock.bind(b'\0downcam-auto-recorder')
        rclpy.init()
        try:
            run(aircraft, Path.home() / 'recordings' / 'downcam-auto' / aircraft.name)
        finally:
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
