"""架构量化口径的合成反例。既不加载业务模块，也不依赖仓库当前指标。"""
from tests.architecture_audit import audit


def test_direct_writers_ignore_init_and_container_mutation():
    path = "ground_station_core/state.py"
    report = audit({path: """
class State:
    key: int

    def __init__(self):
        self.key = 0
        self.queue = []
        self.stage = None

    def begin(self):
        self.key += 1
        self.key, self.stage = 2, 3
        self.queue.append(1)

    async def finish(self):
        self.queue[0] = None
        del self.key
        self.session.stage = None
"""})
    info = report["classes"][f"{path}:State"]
    assert info["methods"] == 3 and info["annotations"] == 1
    assert info["writers"] == {"key": {"begin", "finish"}, "queue": set(), "stage": {"begin"}}
    assert info["multi_writer_count"] == 1
    assert info["nested_writes"] == {"self.session.stage": {"finish"}}
    assert not info["private_writes"]


def test_window_alias_and_dependencies_in_new_module():
    path = "ground_station_core/upstream/example.py"
    report = audit({path: """
from .. import qt_ui
from .models import Ticket as Order

class Adapter:
    def finish(self, peer):
        import rclpy as ros
        win = self.window
        win._state = self.window._state
        win.panel.done()
        del peer._flag
        self._state = 1

def extracted(window):
    window._state = None
"""})
    assert report["imports"][path] == {
        "ground_station_core.qt_ui", "ground_station_core.upstream.models.Ticket", "rclpy",
    }
    info = report["classes"][f"{path}:Adapter"]
    assert info["private_writes"] == {"self.window._state": {"finish"}, "peer._flag": {"finish"}}
    assert info["window_members"] == {"_state": {"finish"}, "panel": {"finish"}}
    assert report["functions"][path]["private_writes"] == {"window._state": {"extracted"}}
