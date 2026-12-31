# ground_station 隔离仿真与巡检

开发机先按[集成说明](integration.md)准备隔离构建。ground_station 保留实机连接及原有轻量、科研入口。

## 在原窗口启动

右击应用菜单的 ground_station，选择「隔离仿真」。桌面环境不支持快捷操作时运行 `bash scripts/ground/start_ground_station.sh --isolated-simulation`。这一路径从窗口创建前就关闭实机自动连接、现场媒体和上位机自动连接。已有普通窗口可右击「初始化仿真」或顶栏，选「隔离仿真 · 在本窗口启动…」。原会话须已确认落地且空闲。

1. 首次使用选「离线手动」。富阳十点、标准三标记或 13 米直线均可选。默认无图定时校准，每个校准点停留 5 秒。也可关闭校准或使用 OpenCV 视觉多码。点击「预检配置」，核对与上次设置的差异后启动。预检失败不清理原连接。若提示 AppArmor 拒绝，请按[隔离仿真授权](../docs/ground-station-deployment.md#隔离仿真授权)核对桌面用户权限。
2. 就绪后用同一飞行页编辑航点、起飞、键盘控制、空格悬停、发送航点和降落。窄窗口顶栏保留场地和业务模式，打开「仿真详情」可查看成像、校准和可用策略。终止仿真可取消初始化，正常结束后在原窗口恢复空闲状态，实机自动连接保持暂停。仿真设置及分场地草稿单独保存在 `config/ground/isolated-simulation.json`。
3. 在「仿真详情」或启动菜单打开回放。默认记录在 `visual_simulation/local/station/<会话 ID>/`，等归档后选择包含 `manifest.json` 的目录。重新开始会新建会话，同一会话落地后可连续执行任务。

## 原窗口上位机巡检

选择「上位机巡检」和「样例文件」，核对场地、校准方式，再启动。建议用桌面隔离入口，在「上位机通讯」中手动连接测试站点。从普通窗口切入时会沿用已经建立的上位机连接，请先确认连接对象。未连通的现场重试会停止。仿真面板的编辑保存在上位机配置旁的 `upstream.simulation.json`，回到普通窗口不会自动重连已断开的站点。

1. 上位机按[原协议](../docs/websocket/上位机-WebSocket%20对接.md)发送 `type=1` 的 02 和 03。每条命令使用新 UUID，重试沿用原 UUID。02 保存原始点号、照片号和适配文件摘要。编辑后重发 02。没有 02 时可用本地草稿，按顺序编号。
2. 03 冻结本轮副本、持权和样例目录。普通点和纯校准点不发照片，组合点由模拟机载端先触发抓拍再等待。09 按业务点序引用样例图片。07 表示进入降落，收到可靠落地回执且样例齐全才发 08。到达机库并满足待机延时后报 01，可继续新一轮。
3. 样例和回环端口见[媒体与配置](../docs/simulation-workflow.md#媒体与配置)。推流占用只停该路。缺必需样例报 0D。业务模式主动关闭媒体会在起飞前拒绝巡检。空中航点被拒时，按飞行页状态和控制权提示接管或降落。0D 不证明已落地。
4. 断线后以原地址和编号重连。07、09 在进程内补发，08、0D 保存在上位机配置旁的终态文件中。用「仿真详情」和事件日志查看结束状态与归档，`manifest.json` 的 `landed`、`archive_status` 和业务交付分别核对。时间线的 `request` 与 `gimbal_capture` 用于核对原票、站内票、授权、点号和照片号。

## 原有入口

- 单击「初始化仿真」启动[轻量业务演示](../docs/simulation-workflow.md)，校准点等待 5 秒，媒体取自样例目录。
- 在空闲、关闭实机自动连接的 ground_station 右击「初始化仿真」或顶栏，选「综合仿真 · ground_station 手动闭环…」。视觉校准使用仿真图像、标记检测和飞控融合。直接运行 `.venv/bin/python -m visual_simulation station --scene fuyang` 也能打开隔离窗口，使用原十点简化场景。完整的自动巡检、录像与 `08` 交付见[后台实验](integration.md#后台跑一轮)。

### 科研子窗的启动与切换

1. 选择会话能力、场地和科研成像。多廊使用与工作台共用的 [L1 清单](layouts/README.md)，建德 04 默认 r2，保留 r1 对照。可导入自定义布局，旧单廊和原十点入口独立保留。多廊默认 04、EGL 和共享下视采集。切换为本机 UE5 时，标准 04 跟随后端切换曝光。用「导入装配」打开 UE 或 Qt 导出的 `camera_rig.json` 时，ground_station 保留导入时的装配与曝光，预检显示与标准的差异。要恢复自动曝光预设，在机型中重新选择 04。
2. 点「预检」核对场地版本、计划摘要、机型和镜头、控制来源、记录范围、空间估算与资源缺项。更换输入须重新预检，是否自动打开只读工作台可单独选择。取消或预检失败时保留原地面站。点「启动手动闭环」后才停用原上位机，按此次预检快照启动。命令行直接入口先打印预检结果，通过后启动。
3. 工作进程就绪后等待手动操作。ground_station 和自动实验共用隔离 SITL 控制锁。更换场地、科研后端或控制方时，先结束当前会话并等待结算与清理。关闭隔离窗口后恢复原界面，上位机需手动重连。

## 可选组合

| 会话 | 起飞前可选 | 约束 |
| --- | --- | --- |
| 无图 | 直线 | 使用 `station --experiment timed` 开启定时校准。指定 `video.backend: none`、`correction: 'off'` 且不开定时则拒绝显式校准点。均不写 Tag 表、不寻码、不录图 |
| 视觉 | 直线、巡线 | `correction: multi`。普通点不校准，指定校准点按 FIRST / NEXT 处理。可选 refresh 单路对照或 01、03、04 装配，多廊 UE 需要装配 |
| 原生规划 | 遇障悬停、自主避障、直线对照 | 使用带 `world.lidar` 的场景，关闭校准、寻码和巡线。直线须操作者明确选择，无避障保护 |

等待自检完成后在 ground_station 选策略、参考生成器和跟踪器。手动起飞锁定这三项，悬停并取得控制权后再发送 odom 绝对航点。遇障悬停使用连续参考和轨迹 PD+DOB。自主避障用原生规划轨迹，保留梯形参考管理偏航。末点保持后手动降落，确认接地停桨才能改策略再飞。关闭会话重建物理世界。更换视觉与规划后端需新建会话。

视觉模式的「启用寻码协议」用于预检。内置 `fuyang` 和 `multi` 入口预检该协议，自定义实验显式设置 `tag_search: true`。只有在 ground_station 勾选本次自动寻码并发送带校准点的任务才允许寻码，成功提交后复选框清空。默认前方额外净空为 0 m，预览不会扩大搜索范围。标记坐标表取自本轮缓存、航线附表或「仿真选项」指定文件。手工绑定只对当前航线生效，修改航点后撤销。物理标记和算法表分开保存。

## 两个复现入口

从仓库根目录生成下视共享采集、巡线重获与自动寻码的 [8.06 m 用例](search/plan.py)。启动后手动选择巡线并勾选自动寻码。这里的 0.6 m 前方额外净空仅适用于此合成场景。加 `--no-watch` 可以只开 ground_station。

```bash
.venv/bin/python - <<'PY'
from pathlib import Path
import yaml
from visual_simulation.scene import load_scene, save_scene
from visual_simulation.search.plan import plan

out = Path("visual_simulation/local")
case = next(c for c in plan(["extra"], repeats=1)["cases"] if c["name"] == "reacquire")
save_scene(dict(load_scene("tag13"), **case["replace"]), out / "reacquire.yaml")
options = dict(case["experiment"], strategy="straight", correction="multi",
               shared_camera=True, shared_recording=True)
(out / "line-ground_station.yaml").write_text(yaml.safe_dump(options))
PY
.venv/bin/python -m visual_simulation station --scene visual_simulation/local/reacquire.yaml --experiment visual_simulation/local/line-ground_station.yaml
```

原生规划先按[避障桥](../src/avoidance_bridge/README.md)准备 CPU 规划器。下例在无柱通道中使用真实扫描与规划器检查通路。带柱绕行、临时封堵和持续封堵的自动检查见[避障计划](experiments/avoidance.yaml)。

```bash
VISUAL_SIM_AVOIDANCE=1 bash visual_simulation/build_sitl.sh
printf 'native_planner: true\nstrategy: hover_on_obstacle\n' > visual_simulation/local/plan-ground_station.yaml
.venv/bin/python -m visual_simulation station --scene aisle --experiment visual_simulation/local/plan-ground_station.yaml
```

## 复查会话

新手动会话在 `manifest.json` 中写入 `driver: "ground_station"`，读取历史记录时仍识别原来的驱动名。

- [ground_station](station.py)负责界面与标签绑定，[会话](session.py)调用[共用预检](preflight.py)，传递带会话 ID 和递增序号的请求。只有独占的[隔离工作进程](sitl/station_link.py)使用生产地面控制器，起飞前再次自检，提交前复核端点、策略锁和对应服务。工作台无控制通道。ground_station 意外断开时停止续租，由机载失联保护处理。
- 多廊预览计划可在 ground_station 编辑。实际提交时从最新 odom 位姿检查编辑后的航段、校准点及寻码净空。附带标记表时先检查路径，保存回读期间若起点改变则重新检查。查看 `manifest.json` 的 `executions[].path_preflight` 可核对布局摘要、起点、寻码开关与净空结果。
- `draft.json` 与 `view.json` 是同一会话的全量快照，观察窗丢弃旧版本与跨版本组合。多相机状态栏显示各路在途、待写与累计缺失帧数，结束后显示峰值与缺失总数。动态障碍按记录器相对时间刷新。关闭、冻结、重开工作台不改变传感器流或执行任务。
- 查看 `manifest.json` 的 `executions[].request` 和 `task_results`。每次实际提交另存票据、航点、`profile` 三元组与 `search`。策略值 0、1、2、3 依次表示直线、自主避障、遇障悬停、巡线。`experiment.strategy` 仅表示启动预设。巡线使用情况看 `line_counts.adopted`，自动寻码看时间线 `search` 各阶段，各路帧用[共享采集核对](shared.md)。ground_station 手动模式不执行上位机媒体业务。

主动终止按顺序发送 STOP 并关闭控制套接字的写方向。空闲工作进程仍能读到 STOP，待发的起飞、航点请求若还在等待自检或服务回读，会在真正下发前识别关闭并中止。读方向保留用于接收剩余回执。正在飞行时主动停止的会话保留取消状态与清理记录。异常断联单独记录失联保护。可运行 `bash tests/run.sh --tests tests/visual_simulation/test_station.py` 核对关闭时序、断开保护、预览隔离及不支持的配置。

## 历史验证范围

使用独立栈 `4e4382e`，软件离屏 Qt 操作真实 V5 控件，共 5 个隔离会话、7 架次。每次都检查实际执行票据、接地停桨和 `simulation_calibration=false`。窗口测试未启用 GPU 工作台，不能替代三维性能或实飞验证。

| 操作 | 记录结果 |
| --- | --- |
| 直线，勾选自动寻码 | 直接看到目标并完成采样与融合。82 帧预检、44 个正式结果均有录像对应 |
| 直线预设切巡线，勾选自动寻码 | 8.06 m 路线进入后退、制动、停车复核、采样、融合。441 个巡线帧、200 帧预检和 24 个正式结果均可核对录像，机载采纳 137 次 |
| 遇障悬停策略，无柱通道 | 347 帧扫描、79 次规划回复。该例只验证通路正常，不涉及障碍制动 |
| 自主避障，通道中有柱 | 328 帧扫描、49 次回复，含 21 次有效轨迹。机体包络最小净空 0.073 m，无碰撞 |
| 同一会话连续三次起降 | 直线 → 遇障悬停 → 自主避障，逐次反转路线。航点票据 3、6、9，起飞后锁定策略、生成器与跟踪器，停桨后恢复选择 |

最终在独立栈 `90e58b4` 与新版仿真运行器上重测巡线自动寻码。V5 选点、撤选及切换策略前未发飞行命令。正式启动后读回策略 3，巡线图像 442 帧、机载采用 131 次，预检 201 帧、正式结果 24 帧，全部能对应录像。经过后退、制动、复核、采样、融合并落地，关闭后清理报告无残留进程。原五个会话和此次复测分别保留。
