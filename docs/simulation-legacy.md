# 仿真旧入口与退役条件

按 [P0～P4 合并方案](simulation-unification.md#冗余删除与回滚)核对 `8caff17a` 的调用关系。下表描述迁移前基线，实际入口见[仿真巡检](simulation-workflow.md)。每项在替代路径通过等价测试后独立删除。

## 首版可移除的旁路

- [隔离子窗](../visual_simulation/station.py)的 `_send_waypoints` 临时改写 [Session.tags](../visual_simulation/session.py)，回调返回后清空。主窗和子窗都改由[航点提交](../ground_station_core/waypoint_submission.py)按请求冻结有效表后，删除临时写入、清空及对应成员。验证指定 CSV 优先级、改线撤销、未绑定表和取消回读。
- [确认快照](../ground_station_core/waypoint_confirmation.py)的 `confirmed_options` 在仿真缺持权代次时跳过确认参数。[ROS 客户端](../ground_station_core/ros_controller.py)与隔离会话都能复核连接和持权代次后，删除旧分支。覆盖人工、上位机、同域重连、同号迟到结果和失权重获，更新[界面替身](../tests/support/qt.py)。

## 有独立调用方的旧实现

| 保留项 | 现有调用方与用途 | 迁移和删除条件 |
| --- | --- | --- |
| 综合手动子窗 | [主窗](../ground_station_core/qt_ui/main_window.py)的顶栏和仿真按钮菜单调用 [choose_session](../visual_simulation/station.py)。[CLI](../visual_simulation/__main__.py) 的 `station` 直接创建同一 `StationWindow`，用 `_Offline` 隔离外部业务 | 原窗验过自定义布局与装配、Tag 表、共享下视、巡线寻码、扰动、独立观察和回放，再移除子窗、父窗隐藏恢复、`_inspection_window` 收尾和替身。保留 `station` 参数和只读 `watch`，迁移[切换](../tests/visual_simulation/test_integration.py)和[布局](../tests/visual_simulation/test_workbench_layout.py)断言 |
| 宿主 SITL | [轻量按钮](../ground_station_core/qt_ui/operations_panel.py)经主窗调用 [EnvironmentInitializer.initialize_simulation](../ground_station_core/environment.py)，沿用原生 GPS、SITL Home、机载定时校准和可选圆柱演示。[旧专项](../tests/flight/sitl_avoidance_scenarios.py)传 `avoidance_demo=False` 自带扫描 | 复测外部定位与原生定位差异，迁完演示及外部消费者后，删除 `_simulation_workflow`、专属参数、等待逻辑和选择菜单。保留实机连接、被动检测和维护。两链均读取[仿真配置](../config/aircraft/simulation/)，禁止删除共享参数 |
| 圆柱扫描 | [演示启动器](../src/guided_sim/launch/avoidance_demo.launch.py)将[扫描](../src/guided_sim/scripts/simulation_obstacles.py)交给原生规划桥。`/simulation/obstacles` 供[内置预览](../ground_station_core/qt_ui/preview_scene.py)和 [RViz](../src/guided_sim/rviz/quadcopter.rviz)使用。[手册](README-manual.md#航点避障)用 `/simulation/obstacle_enabled` 改变障碍 | 在[隔离场景扫描](../visual_simulation/sitl/lidar.py)验过稳定后自动插入、手动增删、首交点遮挡、未知区与碰撞显示一致，再删旧扫描、演示启动文件及[专属安装项](../src/guided_sim/CMakeLists.txt)。保留模型、TF 和其他预览 |
| 旧链验证 | [独立构建脚本](../visual_simulation/validate_original.sh)调用[端点检查](../visual_simulation/sitl/legacy_gate.py)和旧专项 `straight`。专项另以 `/task38/scan` 验证刹停、移障恢复、绕行、超时降落和接管取消 | 将最小安装、双向端点归属、抓拍及各场景保护断言迁至[隔离检查](../visual_simulation/sitl/isolation.py)及相应回归，再删旧门控、脚本及重复射线测试装置。第一阶段暂缓避障专项 |

## MAVProxy 与部署

- [旧启动器](../ground_station_core/environment.py)通过[路径发现](../ground_station_core/config.py)调用 `sim_vehicle.py`，用 `--streamrate=-1` 让机载端管理频率。[进程监督](../ground_station_core/process_manager.py)保持标准输入以免 EOF 退出，未请求图形控制台或地图。本机 ArduPilot `5390960a9d` 的 `Tools/autotest/sim_vehicle.py` 单实例默认转发 UDP 14550，可按机型启用 RC 端口 5501。WSL 下旧入口附加 `--no-wsl2-network`。仓内未找到依赖该 UDP 输出或 MAVProxy 控制台的业务读者。[BIN 导入测试](../tests/visual_simulation/test_flight.py)显式拒绝 UDP。
- 旧链 TCP 5760 归 MAVProxy，5762 归 MAVROS。旧残留匹配中 MAVProxy 的 5762 字符串不能证明进程归属。[隔离栈](../visual_simulation/sitl/stack.py)直接启动 ArduCopter，以 `Telemetry` 接 5760，MAVROS 接 5762 并关闭 GCS 转发。两端须核对同一 SITL、对端 PID 和临时端口。旧链退出后删除仅服务它的进程匹配、保持输入管道及[启动壳](../scripts/ground/start_ground_station.sh)清理分支，保留按实例收尾。
- [桌面菜单和登录项](../ground_station_core/startup.py)、`start_ground_all.sh`、`start_ground_v5.sh` 最终都进入同一启动壳。[安装脚本](../scripts/ground/setup_ground_station.sh)使用 [GUI 依赖](../requirements-gui.txt)。撤销 `GROUND_STATION_MAVPROXY`、MAVProxy 和专属 `future` 前，显式保障 `pymavlink` 供遥测、[BIN 导入](../visual_simulation/flight.py)、[离线复核](../visual_simulation/sitl/study.py)和[飞控参数测试](../tests/flight/test_priority_parameter_reads.py)使用。保留已有 ArduPilot 根目录配置的解析能力。
- 外部入口不在仓内。切默认前需在目标机核对 HZ WSL 的 `HZ-Ground.cmd`、`HZ-SITL.cmd` 及 mini2 的 `mini2-stability.service`，记录实际启动参数、待机会话、遥测与媒体依赖。迁完必要消费者后同步[安装说明](ground-station-deployment.md)、[WSL 配置](../config/README.md)和[旧版系统说明](DEPLOY_UBUNTU_2204.md)，复跑冷启动、连续两轮交付和退出归属检查。
