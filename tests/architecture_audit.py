"""离线对照专项核心源码的状态写入与依赖。默认读工作树，--rev 指定提交，--json 展开明细。

仅衡量源码中可见的关系，不执行产品代码，不推断运行时调用或并发安全。
"""
from __future__ import annotations

import argparse
import ast
from collections import Counter, defaultdict
from importlib.util import resolve_name
import json
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[1]
# 只读各目录直接跟踪的模块，不递归进入历史窗口、标定目录或构建产物。
PY_DIRS = (
    "ground_station_core", "ground_station_core/qt_ui", "ground_station_core/upstream",
    "correction_service/correction_service", "video_service", "video_service/camera_app",
)
# 摘要关注 V5 和共享业务。明细保留所有类，便于检查拆分后写入是否转移。
FOCUS = {
    "GroundStationWindow": "_upstream_sequence",
    "GroundStationRosController": "_running",
    "VehicleSnapshot": None,
    "InspectionFeedback": "current",
    "CorrectionServiceNode": "_saved_candidate",
    "CameraController": "_last_error",
    "GroundMedia": "_stream_error",
}


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True)


def sources(rev):
    """锁定一次提交，或读取索引已跟踪文件的当前内容。拒绝跟随工作树链接。"""
    commit = git("rev-parse", "--verify", "--end-of-options", f"{rev or 'HEAD'}^{{commit}}").strip()
    command = ("ls-tree", "-r", "--name-only", "-z", commit) if rev else ("ls-files", "-z")
    files = {}
    for name in git(*command, "--", *PY_DIRS).split("\0"):
        path = Path(name)
        if path.parent.as_posix() not in PY_DIRS or path.suffix != ".py" or path.name.startswith("legacy_"):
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


def scope_audit(scope):
    """直接赋值或删除按方法去重，构造方法只计属性。另列外部私有写入、嵌套状态和窗口依赖。"""
    methods = [n for n in scope.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]
    writers, nested, private, window = (defaultdict(set) for _ in range(4))
    for method in methods:
        # 只识别 win = self.window 这样的局部别名，不做跨方法数据流推断。
        nodes = list(ast.walk(method))
        stores = Counter(n.id for n in nodes if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store))
        aliases = {
            n.targets[0].id: receiver(n.value) for n in nodes
            if isinstance(n, ast.Assign) and len(n.targets) == 1 and isinstance(n.targets[0], ast.Name)
            and stores[n.targets[0].id] == 1 and isinstance(n.value, ast.Attribute)
        }
        for node in nodes:
            if not isinstance(node, ast.Attribute):
                continue
            owner = receiver(node.value)
            owner = aliases.get(owner, owner)
            if owner in ("window", "self.window", "self._window"):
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
    return {
        "methods": len(methods),
        "annotations": sum(isinstance(n, ast.AnnAssign) for n in scope.body),
        "writers": writers,
        "multi_writer_count": sum(len(names) >= 2 for names in writers.values()),
        "nested_writes": nested,
        "private_writes": private,
        "window_members": window,
    }


def audit(files):
    """可复用的纯源码入口。按文件、类名保留写入方，避免同名类相互覆盖。"""
    classes, functions, dependencies = {}, {}, {}
    for path, source in files.items():
        tree = ast.parse(source, filename=path)
        dependencies[path] = imports(path, tree)
        # 抽成普通函数后仍可见外部写入和反向依赖。
        module = scope_audit(tree)
        if module["private_writes"] or module["window_members"]:
            functions[path] = module
        for cls in tree.body:
            if isinstance(cls, ast.ClassDef):
                classes[f"{path}:{cls.name}"] = scope_audit(cls)
    return {"classes": classes, "functions": functions, "imports": dependencies}


def summary(report):
    print(report["revision"])
    for key, info in sorted(report["classes"].items()):
        name = key.split(":")[-1]
        if name not in FOCUS:
            continue
        writers, field = info["writers"], FOCUS[name]
        window = info["window_members"]
        print(f"{key} 方法={info['methods']} 注解字段={info['annotations']} 直接属性={len(writers)}"
              f" 非构造多写者属性={info['multi_writer_count']} 外部私有写入={len(info['private_writes'])}"
              f" 窗口成员={len(window)}（私有 {sum(k.startswith('_') for k in window)}）")
        if field:
            print(f"  {field} 写入方法={len(writers[field]) if field in writers else '未找到'}")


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
