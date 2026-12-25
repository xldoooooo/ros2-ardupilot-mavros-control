<!-- 下视录像的使用、存储边界和机载维护入口。 -->
# 下视直播与录像

## 双路直播

在两版地面站的「摄像头 → 双路直播」中，巡检和下视点击播放后分别自动发现。手填地址及[现场拉流排查](../video_service/README.md#rtsp-测试与现场排查)位于独立的「RTSP 测试」页。下视播放通过同域 `/downcam/status` 发现飞机，核对右上角编号。仅允许一名下视观看者，离开直播、断开或切机时停止本次预览。旧服务仍可管理录像，升级后才支持下视播放。

「巡线」标出独立检测器找到的可见黑线，不跨越遮挡补线。「Tag」显示 36h11 标签四角与编号。两层默认关闭，开关时保持视频连接，关闭立即隐藏标记。未见目标、等待首个结果和检测异常分别显示。只作观测，没有航段方向、控制采纳、位姿融合或校准成功的含义，标记不写入原片。

[机载预览进程](../video_service/downcam_live.py)按需连接同一共享相机。30 Hz 取 JPEG，经 FFmpeg 转 H.264，960×600，目标 1.5 Mbps。优先 Intel VAAPI，失败后尝试单线程 libx264，地面提示软件编码。巡线 15 Hz 和半尺度 Tag 10 Hz 分别读取原始灰度帧。按采集单调时间匹配最近且不晚于该视频帧的结果，超过一个检测周期和半帧容差即隐藏。

[HTTP 服务](../video_service/downcam_api.py)沿用当前会话路径。通告 `live_version=1` 时，GET `/api/live` 在一个响应内连续发送两个网络序 uint32 长度、JSON 坐标及对应 H.264 访问单元。POST `/api/layers` 使用本次响应的 `X-Viewer` 值与开关位。只在可信内网使用。[地面解码与绘图](../video_service/camera_app/live_view.py)按视频显示区域缩放坐标，黑边不参与计算。

## 机载录像

运行 `downcam-recorder.service` 的飞机起飞时自动打开下视相机，直线、巡线、手飞及模式切换期间保持开流，确认落地后释放。相机在飞行期间持续采集，巡线、寻码和 Tag 校准按需取图。正式校准只使用本次作业开始后符合要求的新帧。

两版地面站均从 **摄像头 → 下视录像** 进入。核对飞机编号后可勾选“起飞自动录像”，开关保存在该机，默认关闭。飞行中打开会开始写入，关闭会收尾并保持开流。未录像时可同时看到“录像关闭”和“相机已开流”。关闭面板、退出地面站或断网不改变机载设置。预览与飞行保活分别持有自己的共享采集连接。

页面显示飞机最近上报的写入状态。冷启动需等待相机开流和镜头控制读回，首帧前显示“启动中”。录像时显示首帧以来的时长、近两秒实际写入帧率和原始尺寸。目录按开始时间倒序排列，可标记保护，结束后可下载。删除前需解除保护。展开后能单独保存文件，打开分段时下载到本机临时目录，再交给默认播放器。整架次下载为无损 ZIP，按需流式发送，不占用机载临时空间。

## 机载安装

已有共享下视录像服务的飞机，新增直播只需同步 `video_service/downcam_{node,api,live}.py` 和 `video_service/deploy/start_downcam.sh`。保留现场配置，确认相机空闲、无录制任务后只重启 `downcam-recorder.service`。确认机载已安装 `ffmpeg`，Intel 硬件加速还需要 `intel-media-va-driver` 和渲染设备权限。地面端 PyAV 已在 `requirements-gui.txt` 中。直播不要求更改飞控或 ROS 接口。

维护窗口内先将[共享采集](downcam-sharing.md)、巡线和校准服务统一升级，按[机载部署说明](../src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md)原生重建接口和消费者。地面站和飞机须匹配飞行协议 3.8、校准包 2.1.0。保留逐机标定，核对 `config/aircraft.local.env`。安装器使用本机 Jazzy、项目 Python、PyAV、`v4l2-ctl` 和 `correction_native`。与校准服务使用同一普通用户，在项目根目录执行。

```bash
# 环境尚未安装 PyAV 时执行
.venv/bin/python -m pip install 'av>=14,<17'
video_service/deploy/start_downcam.sh --check
video_service/deploy/install_downcam.sh
systemctl status downcam-recorder.service
```

`--check` 只验证导入和逐机配置，不开相机。安装器默认启用自启并重启独立录像服务，传入 `--install-only` 只安装 unit。安装、停服或重启不会管理飞控、云台或校准服务。录像服务启动并不打开自动录像开关。升级已有 3.8 环境时，结束所有下视消费者并同步更新 `shared_camera.py` 和 `downcam_recorder.py`，旧采集端不接受只取帧头的连接。两版地面站共用 `downcam_panel.py` 显示开流状态。排错查看 `journalctl -u downcam-recorder.service`。

## 触发和分段

[机载节点](../video_service/downcam_node.py)读取所选档案的 MAVROS 前缀，订阅 `extended_state`。TAKEOFF、IN_AIR 或 LANDING 都可触发保活，连续两次 ON_GROUND 收尾。只解锁不会触发。起降状态中断时告警，保活和已开始的录像继续等待落地确认。落地只释放本服务的连接，地面手动校准或独立录像仍可用，最后一个读者退出约 1 秒后停流。不同飞机同网须隔离 ROS 域，现场共用域时只同时运行一架飞机。

[录像线程](../video_service/downcam_recorder.py)只向共享采集端请求最新 JPEG，使用[手动录像器](../scripts/diagnostics/record_downcam.py)的 Video 直接写入 30 秒 MKV。慢盘可跳帧。断流重连沿用本架次，时间轴保留空档。服务重启后，仍在空中会新建目录，旧目录无结束时间时标为中断。异常断电时最后一段可能不完整。

[地面页](../video_service/camera_app/downcam_panel.py)沿用视频 ROS 客户端，每秒接收 `/downcam/status`。文件与设置通过[机载 HTTP](../video_service/downcam_api.py)和现有文件管理客户端传输。动态端口和随机会话路径随状态公布，重启后重新发现。仅用于可信内网，同域客户端可管理录像，不向公网转发。失联或同时发现不同飞机时暂停面板操作。

## 存储与清理

[存储管理](../video_service/downcam_store.py)只管理 `~/recordings/downcam-auto/<飞机编号>/`。配置保存在 `settings.json`。每架次有独立的 `flight-日期-时分秒-随机号/`，包含架次信息 `flight.json`、原片 `down_00000.mkv` 等和 `frames.csv`。CSV 含采集序号、单调及系统采集时间（纳秒）、从零开始的段号和写入时帧龄（毫秒）。每段 PTS 使用相对本段首帧的单调时间，精度为毫秒。

“清理设置”默认开启自动清理，配额 50 GB，保留 **30 天**。每 60 秒重查历史，录制中每秒核对当前增长和磁盘剩余。到期、达到配额或剩余低于 10 GiB 时从最早可删的录像开始清理。跳过当前、保护中、下载中和目录内容异常的架次，不处理手动采集或任务媒体。关闭清理仍执行配额和磁盘保护。空间仍不足时告警并停止写入，异常停写的架次自动保护。需要释放空间时先下载并取消保护，再删除。恢复后可在下一架次启动，或在空中关闭再开启。

## 03 机手动录像

[手动脚本](../scripts/diagnostics/record_downcam.py)仅用于 `uav003`，可与自动录像、巡线、Tag 预检及正式校准同时使用。请勿同时运行其他独占 V4L2 的工具。

在机载项目根目录、与校准服务相同的用户下运行。`--check` 只检查模块、设备权限和录像锁，不开相机。正式采集使用独立终端或临时 systemd 单元，避免断开 SSH 时退出。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
.venv/bin/python scripts/diagnostics/record_downcam.py --check
```

明确开始时去掉 `--check`。默认最长 3600 秒，`--duration` 可改。每次新建 `~/recordings/downcam/年月日-时分秒/`，只写 MKV 视频。确认共享采集帧数持续增加。Ctrl+C、SIGTERM 或在本次目录创建 `STOP` 空文件可收尾，剩余空间低于 10 GiB 时自动停止。

`down_*.mkv` 每 30 秒分段，按实际采集时间直接封装原始 JPEG。共享采集请求 1920×1200@60，独立拉取最新帧，慢盘可丢录像帧。Tag 作业启停不会切流。录像停止只关闭自己的连接，最后一个消费者退出后设备自动释放。若启动采集的 systemd 单元整体退出，连接断开后录像会尝试重连，保留实际时间空档。设备或磁盘错误会停止录制并提示。

## 离线回归

`bash tests/run.sh --group video` 覆盖两版面板、文件管理、配置、起降状态和异常恢复。按[共享下视复跑步骤](downcam-sharing.md#复跑)准备环境及 consumer 后，可用以下命令对比巡线、预检和正式检测同时运行时，关闭与开启录像的处理频率、帧龄、采集序号缺口、CPU、内存、磁盘写入和离线控制消费者抖动。输出目录需为新路径。

```bash
.venv/bin/python -m line_follow.bench.shared "$out/consumer" "$out/auto" --seconds 32 --auto-recording
```
