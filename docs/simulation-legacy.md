# 仿真旧入口与退役条件

按 [P0～P4 合并方案](simulation-unification.md#冗余删除与回滚)核对 `8caff17a` 的调用关系。下表描述迁移前基线，实际入口见[仿真巡检](simulation-workflow.md)。每项在替代路径通过等价测试后独立删除。

## 首版可移除的旁路

- P4 已删除[设置页](../visual_simulation/station_settings.py)临时屏蔽巡检的开关及测试中替换媒体构造器的两处代码。离线与巡检均按本次选择启用，测试通过与部署一致的 `SIMULATION_MEDIA_CONFIG` 指向私有样例。
- P3 已删除科研子窗的 `_Offline` 替身及重复的回放进程启动逻辑。直接启动和主窗切换共用[通讯模式](../ground_station_core/upstream/service.py)与[回放入口](../ground_station_core/qt_ui/simulation_session.py)。[切换测试](../tests/visual_simulation/test_integration.py)检查离线时未创建通讯线程。
- P2 已删除隔离子窗的航点发送重载和 Session.tags 临时读写。各入口由[航点提交](../ground_station_core/waypoint_submission.py)一次冻结当前请求的有效表。参见[跨入口用例](../tests/visual_simulation/test_station_submission.py)和[验收记录](simulation-acceptance.md)。
- P1 已删除[确认快照](../ground_station_core/waypoint_confirmation.py)中跳过仿真持权代次的分支。两种客户端都在入队前复核输入身份，缺项直接拒绝。见[确认测试](../tests/waypoints/test_confirmation_policy.py)和[通道测试](../tests/visual_simulation/test_session_contract.py)。

## 有独立调用方的旧实现

| 保留项 | 现有调用方与用途 | 迁移和删除条件 |
| --- | --- | --- |
| 综合手动子窗 | [主窗](../ground_station_core/qt_ui/main_window.py)的顶栏和仿真按钮菜单调用 [choose_session](../visual_simulation/station.py)。[CLI](../visual_simulation/__main__.py) 的 `station` 直接创建同一 `StationWindow`，共用离线通讯模式 | 原窗验过自定义布局与装配、Tag 表、共享下视、巡线寻码、扰动、独立观察和回放，再移除子窗、父窗隐藏恢复、`_inspection_window` 收尾。保留 `station` 参数和只读 `watch`，迁移[切换](../tests/visual_simulation/test_integration.py)和[布局](../tests/visual_simulation/test_workbench_layout.py)断言 |
| 宿主 SITL | [轻量按钮](../ground_station_core/qt_ui/operations_panel.py)经主窗调用 [EnvironmentInitializer.initialize_simulation](../ground_station_core/environment.py)，沿用原生 GPS、SITL Home、机载定时校准和可选圆柱演示。[旧专项](../tests/flight/sitl_avoidance_scenarios.py)传 `avoidance_demo=False` 自带扫描 | 复测外部定位与原生定位差异，迁完演示及外部消费者后，删除 `_simulation_workflow`、专属参数、等待逻辑和选择菜单。保留实机连接、被动检测和维护。两链均读取[仿真配置](../config/aircraft/simulation/)，禁止删除共享参数 |
| 圆柱扫描 | [演示启动器](../src/guided_sim/launch/avoidance_demo.launch.py)将[扫描](../src/guided_sim/scripts/simulation_obstacles.py)交给原生规划桥。`/simulation/obstacles` 供[内置预览](../ground_station_core/qt_ui/preview_scene.py)和 [RViz](../src/guided_sim/rviz/quadcopter.rviz)使用。[手册](README-manual.md#航点避障)用 `/simulation/obstacle_enabled` 改变障碍 | 在[隔离场景扫描](../visual_simulation/sitl/lidar.py)验过稳定后自动插入、手动增删、首交点遮挡、未知区与碰撞显示一致，再删旧扫描、演示启动文件及[专属安装项](../src/guided_sim/CMakeLists.txt)。保留模型、TF 和其他预览 |
| 旧链验证 | [独立构建脚本](../visual_simulation/validate_original.sh)调用[端点检查](../visual_simulation/sitl/legacy_gate.py)和旧专项 `straight`。专项另以 `/task38/scan` 验证刹停、移障恢复、绕行、超时降落和接管取消 | 将最小安装、双向端点归属、抓拍及各场景保护断言迁至[隔离检查](../visual_simulation/sitl/isolation.py)及相应回归，再删旧门控、脚本及重复射线测试装置。第一阶段暂缓避障专项 |

## MAVProxy 与部署

- [旧启动器](../ground_station_core/environment.py)通过[路径发现](../ground_station_core/config.py)调用 `sim_vehicle.py`，用 `--streamrate=-1` 让机载端管理频率。[进程监督](../ground_station_core/process_manager.py)保持标准输入以免 EOF 退出，未请求图形控制台或地图。本机 ArduPilot `5390960a9d` 的 `Tools/autotest/sim_vehicle.py` 单实例默认转发 UDP 14550，可按机型启用 RC 端口 5501。WSL 下旧入口附加 `--no-wsl2-network`。仓内未找到依赖该 UDP 输出或 MAVProxy 控制台的业务读者。[BIN 导入测试](../tests/visual_simulation/test_flight.py)显式拒绝 UDP。
- 旧链 TCP 5760 归 MAVProxy，5762 归 MAVROS。旧残留匹配中 MAVProxy 的 5762 字符串不能证明进程归属。[隔离栈](../visual_simulation/sitl/stack.py)直接启动 ArduCopter，以 `Telemetry` 接 5760，MAVROS 接 5762 并关闭 GCS 转发。两端须核对同一 SITL、对端 PID 和临时端口。旧链退出后删除仅服务它的进程匹配、保持输入管道及[启动壳](../scripts/ground/start_ground_station.sh)清理分支，保留按实例收尾。
- [桌面菜单和登录项](../ground_station_core/startup.py)、`start_ground_all.sh`、`start_ground_v5.sh` 最终都进入同一启动壳。[安装脚本](../scripts/ground/setup_ground_station.sh)使用 [GUI 依赖](../requirements-gui.txt)。撤销 `GROUND_STATION_MAVPROXY`、MAVProxy 和专属 `future` 前，显式保障 `pymavlink` 供遥测、[BIN 导入](../visual_simulation/flight.py)、[离线复核](../visual_simulation/sitl/study.py)和[飞控参数测试](../tests/flight/test_priority_parameter_reads.py)使用。保留已有 ArduPilot 根目录配置的解析能力。
- HZ 的 `F:\WSL\HZ-Ground.cmd` 转发到 `HZ-SITL.cmd ground`，再由 `hz_sitl.py` 取得 F 盘预留、加载 WSL 环境并进入 `scripts/ground/start_ground_v5.sh`。后者将参数原样转交公共启动壳。普通命令通过 `-m visual_simulation` 进入 CLI。两条调用链和 `--watch` 参数均须保留。
- mini2 上 `mini2-stability.service` 调用 `~/.local/lib/mini2-stability/exercise.py`，通过 AT-SPI 识别已打开的「环境 · 本地 SITL 仿真」和通讯页，再以 WebSocket 按两份 CSV 重复下发巡检。它不自己启动 MAVProxy。切默认前须迁移环境识别和站点恢复，复验两轮交付和退出归属。此轮仅读取了脚本和服务状态，没有启动该压测。
- 必要消费者迁完后同步[安装说明](ground-station-deployment.md)、[WSL 配置](../config/README.md)和[旧版系统说明](DEPLOY_UBUNTU_2204.md)。当前可用 `--without-mavproxy` 跳过旧依赖，核心环境仍保留 `pymavlink`。
