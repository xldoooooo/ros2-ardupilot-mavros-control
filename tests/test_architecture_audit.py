"""架构量化口径的合成反例。既不加载业务模块，也不依赖仓库当前指标。"""
from tests.architecture_audit import NODE_HEADER, audit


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
        session = self.session
        session.stage = 3

    async def finish(self):
        self.queue[0] = None
        del self.key
        self.session.stage = None
"""})
    info = report["classes"][f"{path}:State"]
    assert info["methods"] == 3 and info["annotations"] == 1
    assert info["writers"] == {"key": {"begin", "finish"}, "queue": set(), "stage": {"begin"}}
    assert info["multi_writer_count"] == 1
    assert info["nested_writes"] == {"self.session.stage": {"begin", "finish"}}
    assert info["nested_multi_writer_count"] == 1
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

def extracted(*, window):
    window._state = None
"""})
    assert report["imports"][path] == {
        "ground_station_core.qt_ui", "ground_station_core.upstream.models.Ticket", "rclpy",
    }
    info = report["classes"][f"{path}:Adapter"]
    assert info["private_writes"] == {"self.window._state": {"finish"}, "peer._flag": {"finish"}}
    assert info["window_members"] == {"_state": {"finish"}, "panel": {"finish"}}
    assert report["functions"][path]["private_writes"] == {"window._state": {"extracted"}}
    assert report["functions"][path]["window_members"] == {"_state": {"extracted"}}


def test_container_edits_and_external_attributes_are_reported_separately():
    path = "video_service/example.py"
    report = audit({path: """
class Service:
    def start(self, job):
        self.sessions[job.key] = job
        job.active = True
        seen = self.seen
        seen.add(job.key)

    def stop(self, job):
        del self.sessions[job.key]
        self.seen.discard(job.key)
        self.sessions.get(job.key)
        job.active = False
        self.history.records.append(job)

def close(job):
    job.outcome = "closed"
"""})
    info = report["classes"][f"{path}:Service"]
    assert not info["writers"]
    assert info["container_edits"] == {
        "self.sessions": {"start", "stop"}, "self.seen": {"start", "stop"},
        "self.history.records": {"stop"},
    }
    assert info["external_writes"] == {"job.active": {"start", "stop"}}
    assert report["functions"][path]["external_writes"] == {"job.outcome": {"close"}}


def test_local_sliding_window_and_nested_class_have_distinct_owners():
    path = "ground_station_core/example.py"
    report = audit({path: """
class Reader:
    def read(self):
        window = []
        window.append(1)

        class Sample:
            def __init__(self):
                self.value = 1

        self.latest = Sample()
"""})
    info = report["classes"][f"{path}:Reader"]
    assert not info["window_members"]
    assert info["writers"] == {"latest": {"read"}}


def test_cpp_node_methods_and_mutations_exclude_comments_strings_and_free_functions():
    cpp = audit({
        NODE_HEADER: "Vec reference_; int index_, stage_, idle_; // fake_",
        "first.cpp": """
#include "onboard_control/state.hpp"
void OnboardControlNode::step()
{
    if (stage_ == 0) { reference_.position.head<2>() += delta; }
    reference_.x() = 2;
    ++this->index_;
    stage_ = 1'000;
}
void OnboardControlNode::observe() const {
    // idle_ = 5;
    /* #include <wrong> */
    log(R"tag(} idle_ = 3; " {)tag");
    if (index_ >= 3 && stage_ != 2) { log("reference_.setZero();"); }
    other.reference_ = sample;
    OnboardControlNode::step();
}
void unrelated() { stage_++; }
""",
        "second.cpp": """
void OnboardControlNode::stop() {
    this->reference_.velocity.setZero();
    index_++;
}
void OnboardControlNode::adjust() { reference_.position[axis] -= 1; }
""",
    })["cpp"]
    assert cpp["definitions"] == {"first.cpp": ["step", "observe"], "second.cpp": ["stop", "adjust"]}
    assert cpp["includes"]["first.cpp"] == {"onboard_control/state.hpp"}
    assert cpp["multi_cpp_count"] == 2
    assert cpp["uses"]["idle_"] == set()
    assert cpp["writers"] == {
        "reference_": {"step", "stop", "adjust"}, "index_": {"step", "stop"},
        "stage_": {"step"}, "idle_": set(),
    }


def test_cpp_owner_calls_do_not_count_as_direct_assignments():
    cpp = audit({
        NODE_HEADER: "Task task_;",
        "sample.cpp": """
void OnboardControlNode::start() {
    task_.begin();
    other.task_.finish();
    log("task_.finish();");
    read(task_.current());
}
void OnboardControlNode::update() { this->task_.next(value); read(task_.current()); }
void free_function() { task_.finish(); }
""",
    })["cpp"]
    assert cpp["writers"]["task_"] == set()
    assert cpp["owner_calls"]["task_"] == {
        "begin": {"start"}, "current": {"start", "update"}, "next": {"update"},
    }


def test_source_graph_resolves_python_reexports_and_local_cpp_headers_only():
    module = "correction_service/correction_service/"
    header = "src/onboard_control/include/onboard_control/state.hpp"
    graph = audit({
        module + "__init__.py": "from .state import Snapshot",
        module + "state.py": "from dataclasses import dataclass",
        module + "service.py": "from correction_service import Snapshot\nfrom . import state",
        module + "adapter.py": "from .service import Runner",
        NODE_HEADER: '#include "onboard_control/state.hpp"',
        header: '#include <vector>',
        "sample.cpp": '#include "onboard_control/onboard_control_node.hpp"',
    })["dependencies"]
    assert graph[module + "adapter.py"] == {module + "service.py"}
    assert graph[module + "service.py"] == {module + "__init__.py", module + "state.py"}
    assert graph[module + "__init__.py"] == {module + "state.py"}
    assert not graph[module + "state.py"]
    assert graph["sample.cpp"] == {NODE_HEADER} and graph[NODE_HEADER] == {header}
    assert not graph[header]
