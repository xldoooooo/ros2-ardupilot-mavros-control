<!-- 按任务定位源码、跨模块边界与验证入口；不维护逐文件摘要或设备状态。 -->
# 代码地图

已知文件、符号或报错时直接定位；不清楚入口时只读下表相关行，再沿调用方、消息生产者/消费者和配置继续查。路径相对仓库根目录；表中入口不是完整改动范围。

## 任务与实现入口

| 任务 | 先读哪里 | 跨模块边界与说明 |
| --- | --- | --- |
| 巡检全程仿真、后台矩阵和故障回放 | [联动与批处理](../visual_simulation/integration.md)、[V5 窗口](../visual_simulation/station.py)、[会话](../visual_simulation/session.py)、[隔离命令端](../visual_simulation/sitl/station_link.py) | [任务自检](../visual_simulation/sitl/mission.py)、[三维](../visual_simulation/rendering.md)、[共享下视](../visual_simulation/shared.md)、[上位机和云台](../visual_simulation/inspection_media/README.md)、[定时扰动](../visual_simulation/disturbances.py)、[点云](../visual_simulation/sitl/lidar.py)、[扫掠评价](../visual_simulation/scanner.py)、[分航次对照](../visual_simulation/fidelity.py)。控制权只归 V5 或一套独立实验 |
| 下视视觉仿真、Tag 闭环实验与回放 | [平台说明](../visual_simulation/README.md)、[科研入口](../visual_simulation/__main__.py)、[13 米示例](../visual_simulation/examples.md) | 场景和相机在 `scene.py`、`camera.py`，实飞 BIN 导入在 [flight.py](../visual_simulation/flight.py)，观测与评价在 `sensors.py`、`metrics.py`，实拍重建、交互与本机隔离飞行分别在 `field/`、`workbench/`、`sitl/`。生产节点不依赖此目录 |
| 地面站版本选择 | [启动入口](../ground_station.py)、[菜单与自启](../ground_station_core/startup.py)、[启动说明](startup-and-logs.md) | `--ui` 默认选[旧版](../ground_station_core/qt_ui/legacy/)（重构前 `cdd8d6e`），`v5` 选新版。相机和校准旧版见 [camera_app](../video_service/camera_app/) 和 [correction_service](../correction_service/correction_service/) 中的 `legacy_*.py` |
| 地面站显示、刷新、窗口 | [V5](../ground_station_core/qt_ui/)、[models.py](../ground_station_core/models.py) | 两版各自的 `main_window.py` 组合面板，共用 `state.py` 投影状态。V5 的[环境标识与模块状态](../ground_station_core/qt_ui/module_status.py)只读已有快照。`_create_tool`、`_show_page` 管理内嵌页。[详细状态](../ground_station_core/qt_ui/flight_details.py)对照飞控和 [Odin 原始读数](../ground_station_core/qt_ui/odin_readout.py)。组件模板见[样板与运行方法](ground-station-ui-style.md)。业务数据继续查 [ros_controller.py](../ground_station_core/ros_controller.py)，媒体查独立服务 |
| 航线预览与航点表 | [工作区](../ground_station_core/qt_ui/route_workspace.py)、[航点编辑](../ground_station_core/qt_ui/waypoint_panel.py)、[预览](../ground_station_core/qt_ui/route_preview.py) | 表格列与规则查 `route_table.py`。V5 的 `route_canvas.py` 处理拾取，`world_camera.py` 维护投影与网格，`world_layers.py` 画机体和执行轨迹。只读数据及坐标转换查 `preview_scene.py` 和 `preview_tags.py`。旧版 RViz2 由 `environment.py` 的 `use_rviz` 控制。见 [V5 验收](ground-station-gui-validation.md) |
| 地面站日志与上位机窗口 | [事件日志](../ground_station_core/qt_ui/log_panel.py)、[原始帧](../ground_station_core/qt_ui/raw_frame_panel.py)、[连接配置](../ground_station_core/qt_ui/upstream_panel.py) | 阅读位置与选区查 `journal_view.py`，历史查询查 `log_history.py`。事件与原始帧的保存、清除边界不同 |
| 命令、权限、飞控状态 | [ros_controller.py](../ground_station_core/ros_controller.py)、[onboard_control_node.cpp](../src/onboard_control/src/onboard_control_node.cpp) | 地面站为薄客户端；机载是唯一飞控权威与姿态 setpoint 输出源；协议在 [guided_interfaces](../src/guided_interfaces/) |
| 起飞前航点检查 | [只读检查](../ground_station_core/qt_ui/waypoint_preflight.py) | 两版主窗口共用。手动只警告，03 巡检在接收和实机倒计时结束时检查执行副本，确定不能执行则拒绝并记录日志 |
| 航点、坐标、参考及跟踪 | [waypoint_io.py](../ground_station_core/waypoint_io.py)、[机载源码](../src/onboard_control/src/)中的 navigation_frame、reference_generator、dob_controller、avoidance_execution | [坐标约定](odom-map.md)；区分任务 odom/map 与 FCU local、参考限额与实测运动；接口变更检查地面、机载、仿真与桥 |
| 自动寻码与下视共享 | [航点工作流](tag-waypoint-workflow.md)、[共享相机](downcam-sharing.md)、[寻码状态机](../src/onboard_control/src/tag_search_execution.cpp) | [时间匹配和边界](../src/onboard_control/src/tag_search.cpp)、[采集与分发](../correction_service/correction_service/shared_camera.py)、[并发回放](../line_follow/bench/shared.py)、[目标预检](../correction_service/correction_service/tag_watch.py)、[两版界面](../ground_station_core/qt_ui/tag_search.py)。隔离对照见 [计划](../visual_simulation/search/plan.py)、[指标](../visual_simulation/search/score.py) 与[结果](../visual_simulation/search/README.md) |
| 巡线与参考修正 | [设计](line-follow.md)、[视觉进程](../line_follow/worker.py)、[同流录像](../line_follow/recording.py)、[航段几何](line-geometry.md)、[台架](line-bench.md)、[闭环对照和回放](../visual_simulation/line/README.md) | [配置读取](../line_follow/config.py)使用逐机 `line_follow.yaml`。图像检测和估计在 `line_follow/`。机载 `line_worker.cpp` 管理巡线读图进程，[line_task_frame.cpp](../src/onboard_control/src/line_task_frame.cpp) 维护任务内直线映射，`line_reference.cpp` 平滑参考并给出到点目标，`line_execution.cpp` 接入执行器。校准仍由原有工作流处理 |
| 悬停误差与 PD+DOB 调参采样 | [手动工具说明](hover-tuning.md)、[诊断脚本](../scripts/diagnostics/) | `tracking_diagnostics.cpp` 仅在诊断话题有订阅时采样；离线分析使用同周期真实参考、增益和 DOB，不接入启动服务 |
| 下视自动与手动录像 | [操作与部署](record-downcam.md)、[机载节点](../video_service/downcam_node.py)、[两版地面页](../video_service/camera_app/downcam_panel.py) | [起降与录制](../video_service/downcam_recorder.py)复用[手动封装器](../scripts/diagnostics/record_downcam.py)，[存储清理](../video_service/downcam_store.py)与[管理接口](../video_service/downcam_api.py)独立于飞控和云台 |
| CPU / FPGA 避障 | [避障桥说明](../src/avoidance_bridge/README.md)、[FPGA说明](../fpga_avoidance/README.md) | CPU 地图/搜索在独立 `dyn_small_obs_avoidance-ros2` 工作区（`AVOIDANCE_WORKSPACE`，默认同级目录）；桥仅适配目标、坐标和结果，机载负责执行。外部算法改动使用该工程自身规则与验证 |
| Odin、点云、安装外参 | [项目驱动](../drivers/odin/README.md)、[驱动源码](../drivers/odin/src/odin_ros_driver/)、[转台校准](odin-turntable-calibration.md) | 以本项目驱动为准；业务 Odometry 为 FCU 中心，下游不重复补偿安装杆臂；配置见 [配置索引](../config/README.md) |
| Tag 采样、估计、定位修正 | [修正服务](../correction_service/README.md)、[Python状态机/滑窗](../correction_service/correction_service/)、[原生接收/采集/检测](../src/correction_native/) | [生产 extnav](../correction_service/extnav_patch/README.md)、[correction_interfaces](../src/correction_interfaces/)；自动航点校准还需查 [waypoint_calibration.cpp](../src/onboard_control/src/waypoint_calibration.cpp)及[工作流](tag-waypoint-workflow.md)。修正 ACK 不等于 EKF 已融合 |
| 上位机业务、航线适配、巡检回执 | [upstream](../ground_station_core/upstream/)、[航线配置](../config/ground/route_profiles/README.md)、[协议说明](websocket/上位机-WebSocket%20对接.md) | `route_adapter.py` 生成03执行副本，[巡检失败](../ground_station_core/upstream/inspection.py)与 `status_projector.py` 分别管理飞行阶段和落地后交付的 08/0D。经ROS客户端到机载；图片/录像结果来自[地面媒体读取](../ground_station_core/ground_media_reader.py)及媒体服务 |
| 视频、录像、媒体交付 | [video_service](../video_service/README.md)、[ground_media_reader.py](../ground_station_core/ground_media_reader.py) | 飞机采集与地面处理为独立进程；公网直播复制转推在 `public_stream.py`，FTP发布在 `remote_ftp.py`，交付调度在 `ground_media.py` |
| 配置、启动、部署、日志 | [配置索引](../config/README.md)、[启动与日志](startup-and-logs.md)、[地面站部署](ground-station-deployment.md)、[机载部署](../src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md) | [onboard脚本](../scripts/onboard/)、[ground脚本](../scripts/ground/)、[共享构建依赖](../scripts/lib/build_dependencies.bash)；按设备核对配置、源码、原生构建与运行产物 |

## 验证与按需资料

- 产品测试以 [测试指南](../tests/README.md)和 [影响映射/专项清单](../tests/impact.py)为准，[执行器](../tests/run.py)负责生成计划，不在地图复制测试组规则。先运行 `bash tests/run.sh --files <本次相关文件...> --list`，再按命中规则及实际消费者验证，避免混入工作区其他任务。共享界面可选专项，定向 Python 用例用 `--tests`。窗口与工具的离线替身见 [qt.py](../tests/support/qt.py) 和 [panel_clients.py](../tests/support/panel_clients.py)。
- 接口/C++ 修改先按测试指南运行 `bash tests/build_native.sh`，不能用旧二进制通过替代新源码验证。FPGA 使用独立 `bash fpga_avoidance/test.sh`；外部 CPU 规划器还有自身验证范围。
- 部署使用 [project-deployment](../.agents/skills/project-deployment/SKILL.md)，故障复盘使用 [project-forensics](../.agents/skills/project-forensics/SKILL.md)；项目级维护才使用 [project-maintenance](../.agents/skills/project-maintenance/SKILL.md)。
- 本机 `MEMORY.md` 存在时，修改前按标题查相关风险；部署前查目标设备、漏同步项及现场保留约束。只有需要历史证据时才查本机 `agent/report/topics/INDEX.md`，再定向读报告。
- MEMORY、报告和根 AGENTS 不随 Git 分发；新检出缺失不妨碍源码定位，但设备基线、当前进程和现场差异须现场核实，不能从仓库版本推断。
- 只在入口或职责变化时更新本表；参数值以配置为准，设备状态留在本机 MEMORY，设计细节留在模块文档。
