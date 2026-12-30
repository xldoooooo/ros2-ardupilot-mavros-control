"""离线对照专项核心源码的状态写入与依赖。默认读工作树，--rev 指定提交，--json 展开明细。

Python 单列可能的容器变更。C++ 词法近似不推断别名、宏展开或参数回写。
仅衡量源码中可见的关系，不执行产品代码，不推断运行时调用或并发安全。
"""
from __future__ import annotations

import argparse
import ast
from collections import Counter, defaultdict
from importlib.util import resolve_name
import json
from pathlib import Path
import re
import subprocess


ROOT = Path(__file__).resolve().parents[1]
# 只读各目录直接跟踪的模块，不递归进入历史窗口、标定目录或构建产物。
HEADER_DIR = "src/onboard_control/include/onboard_control"
NODE_HEADER = f"{HEADER_DIR}/onboard_control_node.hpp"
SOURCE_DIRS = {
    "ground_station_core": ".py", "ground_station_core/qt_ui": ".py",
    "trajectory_validation": (".py", ".cpp"), "free_flight": (".py", ".cpp", ".hpp"),
    "ground_station_core/upstream": ".py", "correction_service/correction_service": ".py",
    "video_service": ".py", "video_service/camera_app": ".py",
    HEADER_DIR: ".hpp", "src/onboard_control/src": (".cpp", ".hpp"),
}
# 摘要关注 ground_station 和共享业务。明细保留所有类，便于检查拆分后写入是否转移。
FOCUS = {
    "GroundStationWindow": "_upstream_sequence",
    "GroundStationRosController": "_running",
    "VehicleSnapshot": None,
    "InspectionFeedback": "current",
    "CorrectionServiceNode": "_saved_candidate",
    "CameraController": "_last_error",
    "GroundMedia": "_stream_error",
    "StationTask": None, "FlightSequence": None, "Inspection": None,
    "CommandResults": None, "ControlLease": None, "CommandTransport": None,
    "RosSession": None, "RosConnection": None, "VehicleTelemetry": None,
    "JobLifecycle": None, "ApplicationAttempt": None, "CalibrationSession": None,
    "CalibrationWindow": None, "SamplingRun": None,
    "RecordingSession": None, "DeliveryLedger": None, "ArchiveJobs": None,
    "StreamProcesses": None, "CaptureRun": None, "UploadIndex": None,
}
# 只作为复核线索。同名业务方法也会命中，不能当作已证实的容器写入。
MUTATORS = {
    "add", "append", "appendleft", "clear", "discard", "extend", "extendleft", "insert",
    "pop", "popleft", "popitem", "remove", "reverse", "setdefault", "sort", "update",
}


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True)


def sources(rev):
    """锁定一次提交，或读取索引已跟踪文件的当前内容。拒绝跟随工作树链接。"""
    commit = git("rev-parse", "--verify", "--end-of-options", f"{rev or 'HEAD'}^{{commit}}").strip()
    command = ("ls-tree", "-r", "--name-only", "-z", commit) if rev else ("ls-files", "-z")
    files = {}
    for name in git(*command, "--", *SOURCE_DIRS).split("\0"):
        path = Path(name)
        suffixes = SOURCE_DIRS.get(path.parent.as_posix(), ())
        if not suffixes or not path.name.endswith(suffixes) or path.name.startswith("legacy_"):
            continue
        if rev:
            files[name] = git("cat-file", "blob", f"{commit}:{name}")
        elif (ROOT / path).resolve() == ROOT / path and (ROOT / path).is_file():
            files[name] = (ROOT / path).read_text(encoding="utf-8")
    return commit, files


def imports(path, tree):
    """记录静态依赖，包含函数内和条件导入。from 导入保留符号名以识别子模块。"""
    package = ".".join(Path(path).parent.parts).removeprefix("correction_service.")
    result = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            result.update(item.name for item in node.names)
        elif isinstance(node, ast.ImportFrom):
            module = resolve_name("." * node.level + (node.module or ""), package)
            result.update(f"{module}.{item.name}" for item in node.names)
    return result


def receiver(node):
    """只保留简单接收方路径，不推测函数返回值或下标对象的身份。"""
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        return f"{receiver(node.value)}.{node.attr}"
    return "<?>"


def method_nodes(node):
    """保留闭包对当前实例的写入，排除局部类自己的 self。"""
    if not isinstance(node, ast.ClassDef):
        yield node
        for child in ast.iter_child_nodes(node):
            yield from method_nodes(child)


def scope_audit(scope):
    """直接赋值或删除按方法去重，构造方法只计属性。另列外部私有写入、嵌套状态和窗口依赖。"""
    methods = [n for n in scope.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]
    writers, nested, private, window = (defaultdict(set) for _ in range(4))
    external, containers = defaultdict(set), defaultdict(set)
    for method in methods:
        # 只识别 win = self.window 这样的局部别名，不做跨方法数据流推断。
        nodes = list(method_nodes(method))
        # 仅接收方字段和入参视作窗口，排除局部同名的滑窗队列与配置字典。
        windows = {"self.window", "self._window"}
        args = method.args
        parameters = args.posonlyargs + args.args + args.kwonlyargs
        windows.update(arg.arg for arg in parameters if arg.arg in ("window", "win"))
        stores = Counter(n.id for n in nodes if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store))
        aliases = {
            n.targets[0].id: receiver(n.value) for n in nodes
            if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name)
            and stores[n.targets[0].id] == 1 and isinstance(n.value, ast.Attribute)
        }
        for node in nodes:
            if isinstance(node, ast.Subscript) and isinstance(node.ctx, (ast.Store, ast.Del)):
                owner = receiver(node.value)
            elif isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in MUTATORS:
                owner = receiver(node.func.value)
            else:
                owner = ""
            if owner:
                owner = aliases.get(owner, owner)
                if owner.startswith("self."):
                    containers[owner].add(method.name)
            if not isinstance(node, ast.Attribute):
                continue
            owner = receiver(node.value)
            owner = aliases.get(owner, owner)
            if owner in windows:
                window[node.attr].add(method.name)
            if not isinstance(node.ctx, (ast.Store, ast.Del)):
                continue
            if owner == "self" and isinstance(scope, ast.ClassDef):
                names = writers[node.attr]  # 保留仅在构造时初始化的属性。
                if method.name != "__init__":
                    names.add(method.name)
            else:
                key = f"{owner}.{node.attr}"
                if node.attr.startswith("_"):
                    private[key].add(method.name)
                if owner.startswith("self.") and method.name != "__init__":
                    nested[key].add(method.name)
                if not owner.startswith("self.") and not owner.startswith("<?>"):
                    external[key].add(method.name)
    return {
        "methods": len(methods),
        "annotations": sum(isinstance(n, ast.AnnAssign) for n in scope.body),
        "writers": writers,
        "multi_writer_count": sum(len(names) >= 2 for names in writers.values()),
        "nested_writes": nested,
        "nested_multi_writer_count": sum(len(names) >= 2 for names in nested.values()),
        "private_writes": private,
        "external_writes": external,
        "container_edits": containers,
        "window_members": window,
    }


# 先排除注释及字面量，保留单独的 include 依赖。数字分隔符不是字符字面量。
CPP_TOKEN = re.compile(
    r'^\s*#\s*include\s*["<](?P<header>[^">\n]+)[">]|//[^\n]*|/\*.*?\*/|'
    r'R"(?P<delim>\w*)\(.*?\)(?P=delim)"|"(?:\\.|[^"\\])*"|(?<!\d)\'(?:\\.|[^\'\\\n])*\'',
    re.MULTILINE | re.DOTALL,
)
FIELD = r"\b[A-Za-z_]\w*_\b"
METHOD = re.compile(r"\bOnboardControlNode::(~?\w+)\s*\([^;{}]*\{")
BRACE = re.compile("[{}]")
# 包括 Eigen 的 position.x()、head<2>() 等左值、下标及有限的原位写操作。
TARGET = rf"(?<![.>])(?:this\s*->\s*)?({FIELD})"
WRITE = re.compile(
    TARGET + r"(?:\s*(?:\.\s*\w+(?:<[\w, ]+>)?(?:\(\))?|\[[^;\]\n]+\]))*\s*"
    r"(?:\+\+|--|(?:[+\-*/%&|^]|<<|>>)?=(?!=)|\.\s*(?:setZero|setConstant|clear|reset)\s*\()"
)
PREFIX = re.compile(r"(?:\+\+|--)\s*" + TARGET)
OWNER_CALL = re.compile(TARGET + r"\s*(?:\.|->)\s*(\w+)\s*\(")


def method_bodies(source):
    """用括号深度限定节点方法，避免把后续自由函数或调用点当成写入者。"""
    start = 0
    while match := METHOD.search(source, start):
        depth = 1
        for brace in BRACE.finditer(source, match.end()):
            depth += 1 if brace[0] == "{" else -1
            if not depth:
                yield match[1], source[match.end():brace.start()]
                start = brace.end()
                break
        else:
            raise ValueError(f"无法定位 OnboardControlNode::{match[1]} 末尾")


def cpp_audit(files):
    """按头文件同名标识符统计 cpp 分布，写入按节点方法名去重。"""
    if NODE_HEADER not in files:
        raise ValueError(f"无法统计机载节点，缺少 {NODE_HEADER}")
    clean, includes, definitions = {}, {}, {}
    for path, source in files.items():
        includes[path] = {m["header"] for m in CPP_TOKEN.finditer(source) if m["header"]}
        clean[path] = CPP_TOKEN.sub(" ", source)
    fields = set(re.findall(FIELD, clean[NODE_HEADER]))
    uses = {name: set() for name in fields}
    writers = {name: set() for name in fields}
    calls = {name: defaultdict(set) for name in fields}
    for path, source in clean.items():
        if not path.endswith(".cpp"):
            continue
        for field in fields.intersection(re.findall(FIELD, source)):
            uses[field].add(path)
        for method, body in method_bodies(source):
            definitions.setdefault(path, []).append(method)
            for field in fields.intersection(WRITE.findall(body) + PREFIX.findall(body)):
                writers[field].add(method)
            for field, operation in OWNER_CALL.findall(body):
                if field in calls:
                    calls[field][operation].add(method)
    return {
        "definitions": definitions, "uses": uses, "writers": writers, "includes": includes,
        "owner_calls": calls,
        "multi_cpp_count": sum(len(paths) >= 2 for paths in uses.values()),
    }


def source_dependencies(python, headers):
    """只列清点范围内可定位的直接 import/include，含条件导入，未模拟插件或隐式加载。"""
    graph = {path: set() for path in (*python, *headers)}
    modules = {}
    for path in python:
        module = ".".join(Path(path).with_suffix("").parts).removeprefix("correction_service.")
        modules[module.removesuffix(".__init__")] = path
    for path, imports_used in python.items():
        for symbol in imports_used:
            target = modules.get(symbol) or modules.get(symbol.rpartition(".")[0])
            if target and target != path:
                graph[path].add(target)
    for path, names in headers.items():
        for name in names:
            for root in (Path(path).parent, Path(HEADER_DIR).parent):
                target = (root / name).as_posix()
                if target in headers:
                    graph[path].add(target)
                    break
    return graph


def audit(files):
    """可复用的纯源码入口。按文件、类名保留写入方，避免同名类相互覆盖。"""
    classes, functions, dependencies, cpp = {}, {}, {}, {}
    for path, source in files.items():
        if not path.endswith(".py"):
            cpp[path] = source
            continue
        tree = ast.parse(source, filename=path)
        dependencies[path] = imports(path, tree)
        # 抽成普通函数后仍可见外部写入和反向依赖。
        module = scope_audit(tree)
        if module["external_writes"] or module["private_writes"] or module["window_members"]:
            functions[path] = module
        for cls in tree.body:
            if isinstance(cls, ast.ClassDef):
                classes[f"{path}:{cls.name}"] = scope_audit(cls)
    native = cpp_audit(cpp) if cpp else {}
    return {
        "classes": classes, "functions": functions, "imports": dependencies,
        "cpp": native,
        "dependencies": source_dependencies(dependencies, native.get("includes", {})),
    }


def summary(report):
    print(report["revision"])
    for key, info in sorted(report["classes"].items()):
        name = key.split(":")[-1]
        if name not in FOCUS:
            continue
        writers, field = info["writers"], FOCUS[name]
        window = info["window_members"]
        print(f"{key} 方法={info['methods']} 注解字段={info['annotations']} 直接属性={len(writers)}"
              f" 非构造多写者属性={info['multi_writer_count']} 嵌套多写者属性={info['nested_multi_writer_count']}"
              f" 外部属性写入={len(info['external_writes'])} 外部私有写入={len(info['private_writes'])}"
              f" 容器变更线索={len(info['container_edits'])}"
              f" 窗口成员={len(window)}（私有 {sum(k.startswith('_') for k in window)}）")
        if field:
            print(f"  {field} 写入方法={len(writers[field]) if field in writers else '未找到'}")
    cpp = report["cpp"]
    if not cpp:
        print("未找到机载 C++ 源码")
        return
    definitions = cpp["definitions"]
    print(f"OnboardControlNode（词法近似）成员定义={sum(map(len, definitions.values()))}"
          f" 分布文件={len(definitions)} 头文件标识符={len(cpp['uses'])} 多 cpp={cpp['multi_cpp_count']}")
    for field in ("reference_", "waypoint_index_", "calibration_stage_", "vehicle_"):
        if field not in cpp["uses"]:
            print(f"  {field} 未找到")
            continue
        names = cpp["writers"][field]
        print(f"  {field} cpp={len(cpp['uses'][field])} 写入方法={len(names)} {', '.join(sorted(names))}")
    for field in ("flight_", "reference_state_", "segment_", "waypoint_task_", "calibration_", "authority_"):
        if field in cpp["uses"]:
            print(f"  {field} cpp={len(cpp['uses'][field])} 直接写入方法={len(cpp['writers'][field])}"
                  f" 调用操作={len(cpp['owner_calls'][field])}（含只读）")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rev", help="指定 Git 提交，缺省读取当前树已跟踪源码")
    parser.add_argument("--json", action="store_true", help="列出写入者、依赖和文件明细")
    args = parser.parse_args()
    commit, files = sources(args.rev)
    report = audit(files)
    report["revision"] = commit if args.rev else f"worktree @ {commit}"
    if args.json:
        print(json.dumps(report, indent=2, sort_keys=True, default=sorted, ensure_ascii=False))
    else:
        summary(report)


if __name__ == "__main__":
    main()
