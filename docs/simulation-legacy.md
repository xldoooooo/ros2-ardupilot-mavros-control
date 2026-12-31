# 仿真入口迁移与保留项

以 `8caff17a` 的调用关系为起点。P0 定位与性能对照见[验收记录](simulation-acceptance.md)，P6 已移除宿主仿真。当前从[原窗口](../visual_simulation/station.md)操作，回滚按[合并方案](simulation-unification.md#冗余删除与回滚)恢复对应版本和构建。

## 已验收并移除

- P5 在[原窗口](../ground_station_core/qt_ui/simulation_session.py)和[科研操作](../visual_simulation/station.py)验收通过后移除独立选择器、重复控制窗口和隐藏父窗的切换逻辑。命令行 station 保留原参数，watch 仍只读。见[视觉与科研验收](simulation-acceptance.md#p5-原窗口视觉与科研)。

- P4 已删除[设置页](../visual_simulation/station_settings.py)临时屏蔽巡检的开关及测试中替换媒体构造器的两处代码。离线与巡检均按本次选择启用，测试通过与部署一致的 `SIMULATION_MEDIA_CONFIG` 指向私有样例。
- P3 已删除科研子窗的 `_Offline` 替身及重复的回放进程启动逻辑。直接启动和主窗切换共用[通讯模式](../ground_station_core/upstream/service.py)与[回放入口](../ground_station_core/qt_ui/simulation_session.py)。[切换测试](../tests/visual_simulation/test_original_station.py)检查离线切换。
- P2 已删除隔离子窗的航点发送重载和 Session.tags 临时读写。各入口由[航点提交](../ground_station_core/waypoint_submission.py)一次冻结当前请求的有效表。参见[跨入口用例](../tests/visual_simulation/test_station_submission.py)和[验收记录](simulation-acceptance.md)。
- P1 已删除[确认快照](../ground_station_core/waypoint_confirmation.py)中跳过仿真持权代次的分支。两种客户端都在入队前复核输入身份，缺项直接拒绝。见[确认测试](../tests/waypoints/test_confirmation_policy.py)和[通道测试](../tests/visual_simulation/test_session_contract.py)。

## P6 启动、场景与验证

| 原用途 | 当前入口与验证 |
| --- | --- |
| 宿主 SITL、原生 GPS 和两套飞行环境 | 「启动仿真」、桌面动作与 `station` 共用[原窗口](../ground_station_core/qt_ui/simulation_session.py)。[隔离栈](../visual_simulation/sitl/stack.py)按[仿真配置](../config/aircraft/simulation/)加载飞控与模拟 Odin。[实机环境](../ground_station_core/environment.py)保留连接、维护、被动检查及取消 |
| 圆柱增删、刹停恢复和显示 | [圆柱场景](../visual_simulation/scenes/cylinder.yaml)按稳定状态插柱。操作员从[科研操作](../visual_simulation/station.md#圆柱演示与执行路径)接管，显示以真实扫描修订为准。[扫描](../visual_simulation/sitl/lidar.py)、[碰撞复核](../visual_simulation/scanner.py)和预览共用几何。保留 `guided_sim` 模型、TF、独立 RViz 及实机路径和点云 |
| 宿主 ROS 障碍订阅与示例表 | 宿主[预览](../ground_station_core/qt_ui/route_preview.py)只为已确认的实机域创建订阅。仿真[本轮预览](../visual_simulation/station.py)读取隔离区的扫描、机载路径和算法表。算法表不能证明物理位置或检测成功 |
| 旧链独立验证和避障测试装置 | [隔离检查](../visual_simulation/sitl/isolation.py)验证私网、监听、连接端点、PID 和临时端口。[八场景](../tests/flight/sitl_avoidance_scenarios.py)覆盖抓拍、避障、恢复、超时与取消。[巡检验收](../tests/runtime/replay_station_inspection.py)覆盖原窗口双轮交付 |

## 依赖和外部调用方

- 原 ArduPilot `5390960a9d` 通过 MAVProxy 占用 TCP 5760，默认转发 UDP 14550，仓内未找到依赖该转发或控制台的业务。隔离栈以 Telemetry 接 5760，MAVROS 接 5762，关闭 GCS 转发。[实时遥测](../visual_simulation/mavlink_io/README.md)使用 libmavconn，[参数协议测试](../tests/flight/test_priority_parameter_reads.py)独立核对线格式和 CRC。[BIN 导入](../visual_simulation/flight.py)和[离线复核](../visual_simulation/sitl/study.py)共用[本地读取器](../visual_simulation/flight_log/README.md)。旧脚本路径仅用于推导 ArduPilot 根目录，优先设置 `ARDUPILOT_ROOT`，见[安装说明](ground-station-deployment.md#媒体与本地仿真)。
- [桌面和登录项](../ground_station_core/startup.py)、`start_ground_all.sh` 和 `start_ground_v5.sh` 都进入[公共启动壳](../scripts/ground/start_ground_station.sh)。信号发给本次 GUI 并等候收尾。升级前已运行的壳若在退出时传入原清理参数，程序直接退出，避免重新开窗或扫描其他实例。
- HZ 的 `F:\WSL\HZ-Ground.cmd` 转发到 `HZ-SITL.cmd ground`，再由 `hz_sitl.py` 取得 F 盘预留、加载 WSL 环境并进入 `scripts/ground/start_ground_v5.sh`。后者将参数原样转交公共启动壳。普通命令通过 `-m visual_simulation` 进入 CLI。两条调用链和 `--watch` 参数均须保留。
- mini2 的 `mini2-stability.service` 调用外部 `~/.local/lib/mini2-stability/exercise.py`。P6 已将脚本改为只识别原窗口的隔离巡检会话，通过 Alt+1 / Alt+2 和「临时连接」访问专用回环站点。要求人工先打开已升级的[隔离巡检](../visual_simulation/station.md)并断开上位机。旧桌面或实机窗口会被拒绝。退出仅断开压测自己的连接，保留操作者的窗口及持久配置。脚本不随仓库部署，核验时用户级压测服务为 `static`、`inactive`。

## 升级时的兼容边界

- HZ WSL 旧主机配置含 `GROUND_STATION_SIM_VEHICLE`，启动环境另有 `ARDUPILOT_ROOT`。[路径解析](../visual_simulation/sitl/isolation.py)优先使用后者，前者只取目录，不检查或运行旧脚本。确认部署配置全部改用根目录后可移除这一解析分支。mini2 和 HZ 的旧配置中还有 `GROUND_STATION_MAVPROXY`，新版不再使用，升级时可移除该键。
- 更新源码时，已运行的旧壳仍可能调用 `ground_station.py --cleanup-local-processes`。[入口](../ground_station.py)对此参数直接返回，防止退出操作重新打开默认窗口。待旧壳全部退出、外部脚本均指向公共启动壳后可移除此判断。HZ 启动器仍使用 `start_ground_v5.sh`，改指 `start_ground_station.sh` 并核对参数转发后才可删该别名。
- [事件查询](../ground_station_core/qt_ui/log_history.py)保留 `mavros_sim` 作为历史日志分类，旧 `v5` 录制仍由回放读取。这些名称不创建进程或连接。
