<!-- 在开发机隔离运行旧链路回归、缺陷回放和时钟偏移观测。 -->
# 旧链路离线回放

[进度与本批结果](legacy-progress.md)集中记录分支、实测与待定策略。[核验表](legacy-audit-evidence.md)保留发现时的证据。早期脚本可用 `git show legacy-cleanup-baseline-20261229:docs/legacy-replays.md` 查阅。原先需要替换窗口全局类、导入其他测试文件或手写延迟脚本的实验，现已接入[统一测试入口](../tests/README.md)。

## 隔离环境

在独立工作区根目录使用 Bash，先按[测试指南](../tests/README.md#环境与结果边界)准备本树的 `.venv`、ROS Jazzy、同级原生规划器及 `bash tests/build_native.sh`。以下各段复用第一段定义。需要 Bubblewrap。每次调用使用私有网络、进程、设备、临时目录及共享内存，项目只读。缺少工具、构建或隔离能力时先解决环境问题，不移除隔离连接现场。

```bash
# 开发机，Bash，工作区根目录。确保本树已完成 tests/build_native.sh。
# 导出对话框会先保证默认目录存在，再询问保存位置。只读挂载前先建空目录。
mkdir -p export
for package in onboard_control avoidance_bridge
do
  if [[ -d "build/$package" ]]; then
    mkdir -p "build/$package"/{Testing,test_results}
  fi
done
function legacy_isolated() {
  local -a mounts=()
  local dir
  for dir in agent export build/{onboard_control,avoidance_bridge}/{Testing,test_results} \
             build/onboard_control/ament_cmake_gtest build/avoidance_bridge/ament_cmake_pytest
  do
    if [[ -d "$dir" ]]; then
      mounts+=(--tmpfs "$PWD/$dir")
    fi
  done
  env -i HOME=/tmp USER="$USER" LANG=C.UTF-8 TERM=dumb PATH=/usr/local/bin:/usr/bin:/bin \
    bwrap --die-with-parent --unshare-net --unshare-pid --ro-bind / / --proc /proc \
      --dev /dev --tmpfs /dev/shm --tmpfs /tmp "${mounts[@]}" \
      --setenv PYTHONDONTWRITEBYTECODE 1 --setenv PYTEST_ADDOPTS '-p no:cacheprovider' \
      --setenv ROS_AUTOMATIC_DISCOVERY_RANGE LOCALHOST --setenv ROS_DOMAIN_ID 231 \
      --setenv ROS_LOG_DIR /tmp/ros --setenv QT_QPA_PLATFORM offscreen \
      -- "$@"
}
```

### 合成相机与逐机配置

不使用现场标定时，先为私有挂载准备临时相机档案。用 `config/aircraft/simulation` 的 `odin_extrinsics.yaml` 和 `correction` 下的 `camera.conf`、`lens.conf`、`extrinsics.yaml`、`tag_pose.csv`、`general_settings.yaml` 作为模板。只改临时副本。将设备设为不存在的路径，图像设为 1920×1200。另造同尺寸的 `intrinsics.yaml`，主点 (960, 600)，五项畸变为零。共享相机测试中胶带占 39 px，带宽 0.015 m，相机离地 0.91 − 0.01726 m，所以两个焦距均为 `39 × (0.91 − 0.01726) / 0.015 = 2321.124` px。其他测试的 1150 px 焦距在这里会把带宽还原成约 30 mm，巡线不出几何结果。

在上面函数拼装挂载时，用 `--ro-bind` 分别将这一套临时 `correction` 目录和外参文件映射到测试工作区的三个 `uav00*` 档案对应位置。确认私有进程读到临时设备路径，运行修正和航点组。逐机完整性测试 `test_aircraft_correction_configs_are_complete` 的 `uav001`、`uav002`、`uav003` 三项用 `--deselect` 明确排除并报告，保留 simulation 项。合成结果不计入设备验收。

### 离线仿真兼容组

`visual_simulation` 有用例写地坪缓存，另有三个用例自行创建网络命名空间。在上面的只读 Bubblewrap 中运行前者会报只读错误，后者在本机被嵌套隔离策略拒绝。先预览影响范围，将常规组与此组分开。专用工作区执行以下离线检查，保留每组退出码。需要已有的 EGL 开发库和可用的本机 `unshare`。这组不启动 UE 或连接设备，图形硬件及可选工具跳过项按输出单记。

```bash
# 仅在独立工作区执行，主工作区只用来统一统计本机盘额
set -e
repo=$(dirname "$(git rev-parse --path-format=absolute --git-common-dir)")
test "$repo" != "$PWD"
mkdir -p agent export
(
  cd "$repo"
  .venv/bin/python -B - "$OLDPWD" <<'PY'
import os, pathlib, subprocess, sys
from visual_simulation.ue.StrawberrySim.Source.storage_guard import reserve
target = pathlib.Path(sys.argv[1])
local = target / "visual_simulation/local"
assert not local.is_symlink()
with reserve([(local, 3_000_000_000)]):
    subprocess.run(["bash", "visual_simulation/egl/build.sh"], cwd=target, check=True)
    command = r"""
ip link set lo up
for path in /tmp /dev/shm "$PWD/agent" "$PWD/export"
do
  mount -t tmpfs -o mode=1777 tmpfs "$path"
done
exec bash tests/run.sh --group visual_simulation -- -ra --tb=short
"""
    subprocess.run([
        "unshare", "--map-root-user", "--net", "--ipc", "--mount", "--pid", "--fork",
        "--kill-child", "--mount-proc", "--", "bash", "-ec", command,
    ], cwd=target, check=True, env={
        "HOME": "/tmp", "USER": os.environ["USER"], "LANG": "C.UTF-8", "TERM": "dumb",
        "PATH": "/usr/local/bin:/usr/bin:/bin", "PYTHONDONTWRITEBYTECODE": "1",
        "PYTEST_ADDOPTS": "-p no:cacheprovider", "QT_QPA_PLATFORM": "offscreen",
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "ROS_DOMAIN_ID": "231",
        "ROS_LOG_DIR": "/tmp/ros",
    })
PY
)
```

执行期间按[容量说明](../visual_simulation/storage.md)预留，退出自动归还。仅本树 `visual_simulation/local` 留下可重建库和缓存。不得指向原库、真实标定或历史记录。

## 常规检查

当前地面站统一为 `ground_station`。先用 `legacy_isolated bash tests/run.sh --changed <基线> --list` 预览，再将 `--list` 改为 `-- -ra --tb=short`。显式缺陷回放和常规组分开记录结果。

逐个预览 T1 和协议相关文件，避免多个变更的并集掩盖漏选。检查真实收集时，将预览中首条产品 pytest 命令的路径参数传给 `legacy_isolated bash tests/run.sh --tests <路径...> -- --collect-only -ra`。若收集提前中断，检查跳过原因和本树依赖。涉及巡线的整组收集会导入已有仿真测试，本机用与主工作区相同的 `embreex==4.4.0.post1`。这里只运行合成样本的离线兼容用例，不启动 UE。

```bash
for file in line_follow/{camera,worker}.py tests/support/line_geometry.py \
            ground_station_core/{ros_controller,waypoint_io,models,event_log}.py \
            src/guided_interfaces/{msg/Waypoint.msg,srv/ExecuteWaypoints.srv} \
            src/guided_sim/package.xml src/onboard_control/src/reference_generator.cpp \
            src/onboard_control/include/onboard_control/reference_generator.hpp \
            ground_station_core/qt_ui/main_window.py
do
  legacy_isolated bash tests/run.sh --files "$file" --list || break
done
```

定向验证入口、跨模块用例和 `ground_station` 窗口，离屏外观对照见[测试说明](../tests/README.md)。

```bash
legacy_isolated bash tests/run.sh --tests tests/test_selection.py tests/test_build_native.py \
  tests/test_architecture_audit.py tests/test_architecture_boundaries.py
legacy_isolated bash tests/run.sh --group shared-camera line-samples route-upload \
  inspection-media flight-protocol waypoint-methods configuration -- -ra --tb=short
legacy_isolated bash tests/run.sh --tests tests/upstream/test_inspection_feedback.py \
  tests/upstream/test_upstream_gui.py tests/upstream/test_upstream_countdown.py \
  tests/upstream/test_route_adapter.py -- -ra --tb=short
legacy_isolated bash tests/run.sh --tests tests/flight/test_command_transport.py -- -k queue_wait -s
```

G8 的 `queue_wait` 对照立即取件和人为积压，比较增量按序发送与假设丢弃过期反向增量后的差异。只使用内存端点，不能推断现场等待时间。每次 ROS 连接结束时，命令日志按类别汇总最后 512 次本地排队的中位数、95 分位和最大值。Tag 核验和服务响应另行计时，正常发送仍使用原顺序和网络有效期。

按[首轮范围](legacy-cleanup-plan.md#本轮核验)复跑六组旧业务与校准包内用例，混合界面文件另跑。以下命令不包括 CTest。需要预览收集时在尾行 `verify` 后加 `--collect-only`。

```bash
legacy_isolated bash -euo pipefail -c '
mapfile -t filters < <(.venv/bin/python - <<PY
from tests.impact import CAMERA_GUI, GROUND_GUI
for file in sorted(set(GROUND_GUI) | {"tests/video/test_downcam_panel.py", "tests/video/test_file_manager.py",
        "tests/correction/test_correction_panel.py", "tests/upstream/test_inspection_feedback.py",
        "tests/upstream/test_route_adapter.py"}):
    print("--ignore=" + file)
for test in CAMERA_GUI:
    print("--deselect=" + test)
PY
)
test "${#filters[@]}" -gt 0
bash tests/run.sh --tests tests/runtime tests/flight tests/waypoints tests/upstream tests/video tests/correction correction_service/test -- "${filters[@]}" -k "not v5" --tb=short -ra "$@"
' verify
```

机载与桥的原生套件单独运行。下面的 `mkdir` 只为已构建的测试工作区准备挂载点。桥使用本机规划器和虚构端点，不连接板卡。

```bash
# 仅允许本工作区 CTest 写入下述结果目录，挂载临时文件系统保留原结果。
mkdir -p build/{onboard_control,avoidance_bridge}/{Testing,test_results} \
  build/onboard_control/ament_cmake_gtest build/avoidance_bridge/ament_cmake_pytest
legacy_isolated bash -ec '
source /opt/ros/jazzy/setup.bash
source ../dyn_small_obs_avoidance-ros2/install/local_setup.bash
source install/local_setup.bash
ctest --test-dir build/onboard_control --output-on-failure --no-tests=error
ctest --test-dir build/avoidance_bridge --output-on-failure --no-tests=error
'
```

## 架构和时序基线

在独立工作区先按测试指南构建。下面分别检查静态结构、合成里程计经真实节点到模拟 FCU 的读数、两版 SDK 布局与地图控制周期。驱动回放仅临时编译发布器，不接 Odin。时序回放故意阻塞抓拍和回执发布，只能在上方私有环境执行。

```bash
.venv/bin/python tests/architecture_audit.py --rev 4d79138
.venv/bin/python tests/architecture_audit.py --rev f56061b
.venv/bin/python tests/architecture_audit.py --json
bash tests/build_native.sh --packages correction_interfaces correction_native onboard_control extnav_bridge
legacy_isolated bash tests/run.sh --group odometry-chain
legacy_isolated bash tests/run.sh --tests tests/flight/replay_odin.py tests/flight/replay_control_profile.py tests/flight/replay_output_order.py -- -s --tb=short
legacy_isolated bash tests/run.sh --tests tests/flight/test_external_takeover.py \
  tests/flight/test_flight_authority.py tests/flight/test_start_authority.py \
  tests/flight/test_flight_state.py tests/flight/test_navigation_executor.py -- -ra --tb=short
```

F1 自动回归使用飞控替身。在线且已武装时，机载端在当前进程中观察到非预期模式才判为外部接管。测试覆盖切回 GUIDED、失联、同名续租、解除武装证据、LAND 票据更换及空中重启。启动后首次在线状态为已武装 GUIDED 时允许主动下令。未在线过的缓存状态不得触发控制。有效飞行中真实断流仍应触发原保护。

**F1 仿真联测**。另在私有网络、PID、IPC 和虚拟设备环境重建一套 ArduCopter SITL、MAVROS、机载进程和地面 ROS 客户端。只允许回环，确认心跳来自本轮新建的模拟器。按[容量约定](../visual_simulation/storage.md)预留独立仿真目录，SITL 只用新建参数和日志，飞行节点用 simulation 配置。旁路计数 MAVROS 发往模拟器的姿态、模式和飞行动作，同时记录飞控心跳与机载状态。虚拟 RC 输入直接交给模拟器，不能用程序调用切模服务代替。

1. 仿照[导航替身](../tests/support/navigation_node.py)发合成地图状态、零偏移和单位变换。模拟飞行进入三点航段后只停 TF，等默认 5 s 失效进入本地制动。保持持权、不切模式，检查默认 15 s 等待后有且仅有一次程序 LAND，最终由模拟器回报在地和解除武装。
2. 用相同输入重跑，制动后虚拟 RC 切 LOITER。确认机载已让权后释放租约，保持 TF 中断超过 15 s，再恢复 TF、重新获权、切回 GUIDED。原航点有且仅有原票终态，新的悬停和降落均被拒绝。检查接管后姿态和飞行动作没有增加，再由虚拟 RC 选择降落并核对解武。 最后保持同一个机载进程和持权期，模拟器解武并回到待机后先静置，确认无旧动作恢复。模拟环境重新完成检查，以新票开始第二架次，验证新起飞、悬停和降落，等第二次解武回读。
3. 独立复测进程重启。接管后切回 GUIDED，只重启隔离环境内的机载进程。首次在线回报为已武装 GUIDED，重获新租约且完成参数和遥测检查后，旧任务不续跑。新的主动悬停应有输出，再切 LOITER 后输出应停止。另在重启前停发 TF，保留定位状态。参数和持权就绪后继续等待超过 15 s，核对无新增姿态或切模。恢复 TF 也不能自动开始控制。用[可控回放](../tests/flight/test_external_takeover.py)分别让飞控状态和地图先到，暂扣参数，随后恢复定位和参数、主动悬停，再次断图应进入保护。
4. 单独或在航点前复测同名重获。模拟器进入悬停后构造一张带原持权期的 HOVER 票，暂不发送。让同一个客户端释放并重新获权，在原票 TTL 内首次发出旧票，再用同序号提交真实的新请求。记录服务响应、实际等待时间和原票终态。验证旧票不能被受理或消耗新票，另以正常续租作对照。

对可靠发布的回放同时查姿态源间隔、阻塞窗内输出、接收端按票统计和关停。观察到本地发送成功不能证明对端已收到。对照时分开记录无阻塞和注入阻塞的样本。[发布隔离组](../tests/flight/test_publish_isolation.py)用真实 ROS 客户端核对 126 和 512 条积压结果。另将末点抓拍保持阻塞，检查 LAND 拒绝和普通超时两条路径都可先返回终态，解除阻塞后只补发一次原票抓拍。详见[拥塞顺序例外](architecture.md#通知与控制时序)。

[发送顺序回放](../tests/flight/replay_output_order.py)临时编译 [RCL 探针](../tests/support/output_order.cpp)，核对抓拍、航线清空、进度或终态、姿态及校准中 LAND 的先后。它只观察本地发送入口，不能证明接收端顺序。

用[队列原生测试](../src/onboard_control/test/test_flight_output_queue.cpp)复核旧刷新与到达事件的先后。先让已受理的刷新在交接时限内延迟，紧接着提交抓拍、清路和终态，四项发送顺序须不变。再将刷新阻塞到远超 3 ms，验证释放前抓拍及降落回执都能发出。隔离 ROS 回放另用 `test_reliable_stall_keeps_attitudes_and_arrival_order`，包含录像开关阻塞 200 ms 的到点用例。

机载 CTest 的 `test_dob_controller` 已包含队列单测。需独立检查数据竞争时，可在上面的临时文件系统内另行编译。若 ThreadSanitizer 在进入测试前报 `unexpected memory mapping`，该次没有执行测试，须单记为运行环境问题。检查退出码、每轮结果和运行时诊断，不能只看最后一行。

```bash
legacy_isolated bash -ec '
cd src/onboard_control
g++ -Iinclude -std=c++17 -O1 -g -fno-omit-frame-pointer -fno-sanitize-recover=all -fsanitize=thread \
    -fno-pie -no-pie -pthread test/test_flight_output_queue.cpp -lgtest_main -lgtest -o /tmp/output_test
TSAN_OPTIONS=halt_on_error=1 /tmp/output_test --gtest_repeat=15 --gtest_shuffle --gtest_random_seed=17
'
```

调度修改另跑 `legacy_isolated bash tests/run.sh --tests tests/flight/test_flight_protection.py tests/flight/test_publish_isolation.py -- -s --tb=short`。F4 同步对照 State 的 DDS 时间、回调入口及拿锁时间。状态发送阻塞期间注入人工 LAND、第二个姿态发布者、单路与多路真实停发，核对请求时刻、末次姿态与恢复后的状态源戳。正在发送的一帧仍可能晚到，未发送的快照仅保留最新一帧。

按同一份脚本比较两个提交。另查原地修改、间接回写与跨线程调度。时序同时记录发布源时间差和原生超期计数，注明同机负载。变更选测的 `--level unit` 识别直接声明 `pytestmark = pytest.mark.integration` 的整份回放，显式 `--tests` 仍交由 pytest 选取并保留其退出状态。

复算 [P2 结构指标](legacy-progress.md#p2-整体架构验收)时用同一版本的清点器。常规输出按类列出属性和方法。以下补充集合大小，最后一列为字段与直接写入方法的组合数。依赖计入条件导入和类型导入，不能看出包初始化的全部副作用。独立进程回归另查 [V5 工具](../tests/runtime/test_ground_startup.py)与[巡检任务](../tests/upstream/test_sequence.py)。

```bash
.venv/bin/python - <<'PY'
from tests.architecture_audit import audit, sources
for rev in ("4d79138", "f56061b"):
    report = audit(sources(rev)[1])
    graph, native = report["dependencies"], report["cpp"]
    scopes = report["classes"] | report["functions"]
    writers = native["writers"].values()
    print(rev, "files, edges, private writes", len(graph), sum(map(len, graph.values())),
          sum(len(item["private_writes"]) for item in scopes.values()))
    print("C++ identifiers, multi-file, multi-writer, field-method pairs",
          len(native["uses"]), native["multi_cpp_count"],
          sum(len(methods) > 1 for methods in writers), sum(map(len, writers)))
PY
```

用干净解释器单独检查任务、确认、会话、校准作业及媒体状态。没有加载 ROS overlay 或项目夹具。以下命令还检查测试结束时是否引入上层适配器。完整验证仍需上述原生和界面组。

```bash
legacy_isolated env PYTHONPATH="$PWD/correction_service" PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python - <<'PY'
import sys, pytest
forbidden = {
    "PySide6", "rclpy", "correction_native", "ground_station_core.qt_ui", "ground_station_core.ros_controller",
    "ground_station_core.upstream.service", "video_service.ground_media", "correction_service.node",
}
from ground_station_core import command_codec, command_results, control_lease, vehicle_telemetry
result = pytest.main(["--noconftest", "-q", "-ra", "--tb=short", *"""
    tests/upstream/test_sequence.py
    tests/runtime/test_connection_workflow.py
    tests/flight/test_navigation_restart.py
    tests/waypoints/test_confirmation_policy.py
    tests/waypoints/test_waypoint_submission.py
    tests/correction/test_calibration_job.py
    tests/video/test_media_state.py
    tests/video/test_capture_state.py
    tests/video/test_upload_index.py
""".split()])
print("loaded", sorted(forbidden.intersection(sys.modules)))
assert not forbidden.intersection(sys.modules)
raise SystemExit(result)
PY
```

## 0.6 上传队列单条查询

[基线测试](../tests/video/test_upload_lookup.py)在 `1faaddd` 已有 30 项，生产代码与第一批阶段标签相同。候选版另有一项按 JSON 解码次数验证复杂度。原有[交付测试](../tests/video/test_delivery_upload.py)会终止真实的本地子进程组，[媒体存储测试](../tests/video/test_media_store.py)用本地目录传输，均在上述隔离环境中执行。

```bash
legacy_isolated bash tests/run.sh --tests tests/video/test_upload_lookup.py \
  tests/video/test_delivery_upload.py tests/video/test_media_store.py -- -ra --tb=short
legacy_isolated bash tests/run.sh --group video -- -ra --tb=short
legacy_isolated bash tests/run.sh --tests tests/video/test_delivery_isolation.py -- -ra --tb=short
legacy_isolated env PYTHONFAULTHANDLER=1 bash tests/run.sh --tests \
  tests/video/test_onboard_video_service.py::test_video_node_process_exits_cleanly_on_sigint -- -ra --tb=short
```

逐条执行，分别记视频组、M1 回归和节点退出的结果。旧窗最小宽度、M1 及节点退出偶发失败见[专项台账](legacy-progress.md#第二批验收)。重跑时保留失败记录和原断言。

以下在私有临时目录从已核对的阶段标签取出两个 Python 文件，与当前工作树配对。仅测 `_check_active()`，活动项排在队尾，预热 3 次后交替计时 31 次。每行依次是 SQLite 模式、条数、旧版与本版中位毫秒数。文件模式在临时内存文件系统上使用 WAL，不能据此估计现场磁盘或网络吞吐。

```bash
legacy_isolated bash -ec '
mkdir /tmp/phase
for name in media_transfer media_store; do
    git show legacy-cleanup-p0-01-02-20261229:video_service/$name.py > "/tmp/phase/$name.py"
done
exec .venv/bin/python -
' <<'PY'
from contextlib import ExitStack, closing, nullcontext
from pathlib import Path
import sqlite3
from statistics import median
import sys
from time import perf_counter_ns
from unittest.mock import patch

sys.path.insert(0, "/tmp")
from phase.media_transfer import UploadQueue as Before
from video_service.media_transfer import UploadQueue as After

for mode in ("memory", "wal"):
    for n in (64, 512, 4096):
        with ExitStack() as stack:
            queues, times = [], [[], []]
            for k, factory in enumerate((Before, After)):
                root = Path(f"/tmp/{mode}-{n}-{k}")
                connect = nullcontext()
                if mode == "memory":
                    db = sqlite3.connect(":memory:", check_same_thread=False)
                    connect = patch.object(sqlite3, "connect", return_value=db)
                with connect:
                    q = stack.enter_context(closing(factory(root, "test", "unused", "/unused")))
                assert q.db.execute("PRAGMA journal_mode").fetchone() == (mode,)
                # 新队列只允许 _save 更新已有记录。两版使用各自的登记入口。
                insert = q._insert if hasattr(q, "_insert") else q._save
                for i in range(n):
                    insert(dict(id=f"{i:032x}", session_id=f"s{i:06}", kind="video", state="uploading",
                                created_at=float(i), attempts=1, retry_at=0, error=""))
                q._active_record_id = f"{n-1:032x}"
                for _ in range(3):
                    q._check_active()
                queues.append(q)
            assert queues[0].records() == queues[1].records()
            for i in range(31):
                for k in ((0, 1) if i % 2 else (1, 0)):
                    start = perf_counter_ns()
                    queues[k]._check_active()
                    times[k].append((perf_counter_ns() - start) / 1e6)
            assert queues[0].records() == queues[1].records()
            print(mode, n, *(f"{median(t):.6f}" for t in times))
PY
```

## 独立缺陷回放

这些文件断言目标行为。基线存在不满足断言的场景，命令会以非零状态结束。先检查失败用例、输入对照和错误位置，不能只比较失败数。缺产物、构建过旧、采样中断及收集错误须另查。常规目录收集不含 `replay_*.py`。用 `--changed` 或 `--files` 命中这些文件时自动分开运行，保留非零退出状态。修复时将相应场景移入常规回归。

```bash
legacy_isolated bash tests/run.sh --tests tests/*/replay_*.py -- -s -ra --tb=short
```

按需把通配符换成单个文件或 pytest 用例编号，含方括号时用单引号。F4 旁路计时和 K1 清理顺序用 `-s` 显示。两种对照均在虚构端点内运行，不接触飞行器。

| 入口 | 触发和观察 |
| --- | --- |
| [A、B、F2–F6（已转常规）](../tests/flight/test_flight_protection.py) | 延迟 GUIDED 回执、LAND 证据、残缺导航、终态、状态发布阻塞与真实断流、过期心跳、落地证据中断。配合 `test_start_authority.py`、`test_flight_state.py` 和 `test_navigation_executor.py` 复测 |
| [跨持权期首次送达](../tests/flight/test_flight_authority.py) | 同名重获后，旧 HOVER 即使仍在 TTL 内也须拒绝。另测新持权期时钟回拨约 140 ms、普通续租、同名客户端重启、旧释放和五类命令的跨期重放 |
| [未确认申请撤销](../tests/flight/test_control_lease.py) | 申请、重试和撤销用全部六种到达顺序复测。再保留首次授权前的空闲快照，令重试拒绝、无回执或已获新授权。检查下一实例能否立即获权。机载用 [FlightAuthority](../src/onboard_control/test/test_flight_authority.cpp)，跨进程用 [ROS 服务](../tests/flight/test_flight_authority.py) |
| [撤销后再申请](../tests/flight/test_control_lease.py) | 第一笔已获权但地面未见状态与回执。序号 2 撤销首笔，3 重获，交错投递 1 和 3 对应状态，分别丢弃或交付两次回执。心跳、出站命令和退出目标不能退回旧代次。另测按 1→3→2 抵达，3 被拒后再退出须发送 4 撤销 1，收到真实释放回执才能确认。再模拟退出时释放服务不可用，恢复后不重新申请而直接再次退出 |
| [组合任务跨期](../tests/upstream/test_task_lifecycle.py) | 对同一来源和连接，依次提供起飞、航点和降落时的持权代次。41→41→41 正常完成，41→42→42 止于起飞，41→41→42 止于航点。再测切客户端、倒计时内取消、异常清除、独立人工降落、旧仿真调用 |
| [F1 外部接管](../tests/flight/test_external_takeover.py) | 先后切换地图、飞控模式及心跳，检查重获授权、返回 GUIDED、断联默认未武装、降落票变更及延迟回执。飞控在线解除武装前须无新 LAND、姿态输出或任务。以无人接管时保护照常触发为对照 |
| [到点告警](../tests/flight/replay_flight.py) | 观察到点告警后持续漂移、重新停稳与明确取消的抓拍和索引 |
| [C、D、G1（已转常规）](../tests/upstream/test_station_routing.py) | 内存报文经过收件、V5 与投影器。无效替换、切站、同号异站、无 UUID 旧工具、迟到回执和拒绝后的人工处置入口 |
| [G3、G7（已转常规）](../tests/waypoints/test_submission_confirmation.py) | 确认期间的状态、权限与导航变化，入队后换图及 511/512/513 条运动进度或 512 条悬停终态。使用地面客户端队列和内存端点，不启动 ROS 客户端线程 |
| [E（已转常规）](../tests/flight/test_calibration_fusion.py) | 暂停位置、速度或两路，检查超时前的中间进度和最终票据。再对照单路迟到、过期帧重送、零修正，以及冻结样本、作业、会话或版本中断后的完整判稳时间。与正常、超出容差、寻码和取消分开复核 |
| [K1（已转常规）](../tests/test_calibration_ownership.py) | `odometry-chain` 分域捕获拒绝独占、丢失独占或启动回执后的清理请求。没有 job ID 时只释放本来源。采样和相机关闭，不能推断现场先后顺序 |
| [共享相机标定拒绝（已转常规）](../tests/correction/test_shared_camera.py) | 用真实 Unix 套接字固定请求和服务端拒绝的先后顺序，以 `MSG_PEEK` 确认原始诊断在接收缓冲区，未消费它 |
| [M1（已转常规）](../tests/video/test_delivery_isolation.py) | 临时上传库、地面交付和进程替身。对照未绑定、跨机同号及独立票号 |
| [机型选择（已转常规）](../tests/runtime/test_aircraft_selector.py) | 临时选择文件分别交给 Python、Bash 和 Odin 直接入口，检查所选路径以及非法输入能否被拒绝 |
| [K7 路径、TF 和连接](../tests/runtime/replay_odin_shutdown.py) | 用替身 SDK 和虚构 USB 探测临时编译驱动、深度图和重投影入口，核对搬迁、根目录退出、异常长度、无效姿态、旧连接回调、重连和收尾。不接设备 |

复核降落时一起跑 [机载顺序](../tests/flight/test_flight_state.py) 和 [上位机投影](../tests/upstream/test_upstream_communication.py)。可靠进度沿用 `飞控已回读 LAND，等待落地和解除武装`。改动时同步核对机载 `kLandConfirmed` 和地面 `_LAND_CONFIRMED`。服务只确认发送、快照显示上一拍 LAND 或活动命令与回执同票但来源或持权代次不同，均不报 07。若缺少确认进度，可靠成功终态仍可补报。

第二次主批复跑时，[原共享相机用例](../tests/correction/test_shared_camera.py)在 `mismatch.latest()` 偶发断管。原断言保留在常规回归。用下面的命令同时查看自然调度和固定顺序结果。测试只使用合成输入，不会启动真实相机。

```bash
legacy_isolated bash tests/run.sh --tests tests/correction/test_shared_camera.py -- -ra --tb=short
```

## 定位、巡线和轨迹对照

按上文构建原生模块，在各版本的独立工作区使用相同的合成输入和用例。先看静态采样和原生 CTest，再跑私有 ROS。以下命令均保留原断言和退出状态，巡线与 Tag 只用生成的图像。

```bash
legacy_isolated bash tests/run.sh --tests tests/correction/test_correction_detector_border.py tests/correction/test_correction_native.py tests/waypoints/test_line_geometry.py tests/waypoints/test_line_timeline.py -- -s -ra --tb=short
legacy_isolated bash tests/run.sh --tests tests/flight/test_calibration_fusion.py tests/flight/test_control_diagnostics.py tests/test_odometry_chain.py tests/flight/test_line_executor.py -- -s -ra --tb=short
legacy_isolated bash tests/run.sh --tests tests/runtime/replay_odin_shutdown.py tests/flight/replay_odin.py -- -s -ra --tb=short
legacy_isolated bash tests/run.sh --tests tests/flight/replay_tracking.py -- -s -ra --tb=short
```

- **E**　按真实执行器的可靠结果关联任务、点号和终态。停一路和两路都要从应用前看至超时后。对照正常恢复和原始锚点时，同时核对判稳起点、保护次数和故障帧。桥的确认、冻结样本、四路新数据和位置速度判稳分别验证。不能从通过位置容差推出 EKF 已完全吸收修正。
- **K5–K7**　同号分离轮廓、重叠轮廓、不同 ID 和重获分别核对。只有检出两个目标才能识别重复。按每条 raw 的源戳和接收时间检查时钟域，另记成像时间与所选样本的实际位置差。查回拨、重启和安装补偿时分别跟踪驱动连接、原生采集会话和桥的会话及修订号。假 SDK 不能验证厂商实际调度。
- **L1–L3**　[跨语言回放](../tests/waypoints/test_line_timeline.py)将视觉结果送入[报文解码与 100 Hz 参考](../tests/support/line_timeline.cpp)。分别改变 ACK 顺序、处理延迟、采集间隔、换轴和地图扰动。测冲突触发拍、终点恢复及保护。私有节点闭环把姿态和推力还原成加速度，按固定 10 ms 推进点质量，假设机体姿态即时响应。
- **L4、参考与 DOB**　[原生对照](../tests/support/tracking_profile.cpp)按相同初态和时间轴输出参考、模型、控制器和推力。比较四种参考与两种跟踪器，单独切换限速后重算前馈或关闭观测器，再叠加延迟、重定位、停顿、换基和接管。核对误差、峰值、加加速度、饱和、告警和到点时间。单项变好不能替代全组判定。起飞推力回读单跑 [test_takeoff_height.py](../tests/flight/test_takeoff_height.py)。

时序输出使用姿态消息源戳间隔的 p50、p95、p99、最大值和原生超期增量。`TrackingSample` 按需订阅，单独记录序号缺口。位置和速度年龄从锁内解码完成、写入 `received` 算至控制采样，不含传感器、传输和回调等锁时间。比较时固定诊断开关，注明并发负载。短窗数据只用于检查回归。

### 扩展时间对照

- **判稳**　用[同一执行器](../tests/flight/test_calibration_fusion.py)设置保持 300 ms、超时 500 ms。将任一路改为每 25 ms 交付一帧、源戳只走 1 ms。分别在开始时及三帧正常数据后将源钟拨快 400 ms。另测拨快 200 ms 后每帧走 12 ms。记录可靠进度和四路回调进入时间，单独复测零保持、固定偏移的匀速钟和正常收包。对应的精确边界见[原生时钟测试](../src/onboard_control/test/test_calibration_state.cpp)。
- **飞控时序**　私有、无外路由的静止 SITL 保持未解锁。用仿真原点、EKF3、外部定位和 MAVROS，以 100 Hz 静止合成 raw 经过原生桥。取 `VISO_POS_M_NSE` 为 0.10 和 0.45，校正后的 X 依次取 0、0.05、0.75、0 m。每次变化后记录 8 s，保留四路消息头、到达相对时间与确认时刻。把各段起始 X 归零并将 Z 平移到替身高度，按原时间轴送入隔离执行器。另从首段应用回执前 35 ms 起停 FCU 位置、速度或两者。以桥服务返回应用回执为零点，分别记录状态确认与航点推进。此对照不含解锁、飞行或执行器到仿真机体的反馈。
- **里程计**　使用[长短包发布器](../tests/flight/replay_odin.py)依次发送设备戳 10、10、9.9、9.5、10.01 s，补偿后 X 为 0、0.13、0.26、0.39、0.01 m，间隔 190 ms。分别设设备时间、主机时间和模拟对时。对时先固定偏移 −10 s，再在第二包前减 10 μs。检查驱动直接输出及桥的 `raw_messages` 均只有首尾两帧，原生快照 X 依次为 0、0、0、0、0.01 m。换包格式、普通与高频通道、断线后旧回调和地图 TF 另查[连接回放](../tests/runtime/replay_odin_shutdown.py)。

## K6 人工时钟偏移

这是独立的观测脚本。沿用[原生接收器测试](../tests/correction/test_correction_native.py)的时间参数，以 400 Hz 输入匀速 0.3 m/s 的合成数据。比较第 400、401 条的时钟来源、匹配误差和相对真值的位置差。未订阅设备，没有把异常输出写成通过条件。

```bash
legacy_isolated bash -e <<'CHECK'
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
.venv/bin/python - <<'PY'
import _correction_native as native
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message

for shift in (0, 1, 6):
    receiver = native.OdometryCapture(4., 20., 30., 5., "test", lambda: None)
    for i in range(401):
        t = 100_000_000_000 + i * 2_500_000
        truth = .3 * i * .0025
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = "odom", "fcu"
        odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(t, 1_000_000_000)
        odom.header.stamp.sec += shift
        odom.pose.pose.position.x, odom.pose.pose.orientation.w = truth, 1.
        odom.twist.twist.linear.x = .3
        receiver.add(serialize_message(odom), t, 10. + i * .0025)
        if i < 399:
            continue
        result = receiver.match(t)
        if result is None:
            print("K6", shift, i + 1, "no match")
            continue
        data, delta, source = result
        x = deserialize_message(data, Odometry).pose.pose.position.x
        print("K6", shift, i + 1, source, delta, "ms", round(x - truth, 5), "m")
PY
CHECK
```

对照[校准与定位的 K6 记录](legacy-audit-evidence.md#校准与定位)。已知时钟偏差下，即使选中样本的时间戳与图像一致，位置也可能有偏差。现场是否存在同类时钟偏移仍须独立取证。
