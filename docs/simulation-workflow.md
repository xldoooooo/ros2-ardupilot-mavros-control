<!-- V2.2 上位机接入与地面站独立 SITL 媒体模拟的使用、维护入口。 -->
# 上位机仿真巡检（V2.2）

[原窗口隔离巡检](../visual_simulation/station.md#原窗口上位机巡检)和手动仿真使用同一套本机 SITL。上位机通信、样例推流和文件交付由宿主地面站负责。后台虚拟双相机和批次实验见[隔离巡检仿真](../visual_simulation/integration.md)。

## 使用

1. 按[安装说明](ground-station-deployment.md#媒体与本地仿真)准备隔离栈和样例媒体，在普通地面站点「启动仿真」。需从启动起禁用实机及上位机自动连接时，使用桌面「隔离仿真」快捷操作或 `--isolated-simulation`。
2. 选择上位机巡检、无图定时校准和样例媒体，核对设置并启动。确认测试站点及媒体路径后连接 WebSocket。起飞按钮可用后上报 `01` 待机。未启动仿真且未连接飞机时忽略控制报文，不发送接收确认。
3. 上位机先发送 `02` 航点，再发送 `03`，两条命令的业务对象均带 `type: 1`。模式不匹配的命令也会被忽略，不会启动或切换飞行环境。
4. 自动执行起飞、巡检、末点降落。默认直线飞行。切换巡线或避障需本轮声明对应能力，预检失败会明确拒绝该请求。仿真不触发低电量返航或迫降。
5. 航点完成、可靠降落且样例可交付后上报 `08`。巡检未完成或明确交付失败时上报 `0D`。待机延时（默认 60 秒）结束且起飞按钮重新可用后，上报 `01`，可继续下一轮，无需重启 SITL。仿真不要求落点位于机库，实机机库门控保持不变。

`02` 按本机航线配置准备 `03` 执行副本。未匹配专用航线时使用 `default.yaml`，匹配 `fuyang` 时使用 `round2.yaml`。`03` 显示并执行最终航线，原始点号和照片编号保持对应。普通点不拍照不校准，巡检兼校准点先触发拍照再校准。无图定时模式每次等待 5 秒，视觉校准按实际融合结果判定。当前规则和坐标见[航线配置说明](../config/ground/route_profiles/README.md)。

`05` 和 `07` 均沿用原地降落，不实现返航；实机仍使用原有确认/倒计时和飞行门控。实机 `0A.uavPower` 保留电压（V），仿真使用百分比。

## 消息格式

外层主题信封保持 `SUBSCRIBE` / `PUBLISH` / `BROADCAST`；数值 `type` 位于内层业务对象，不替换外层字符串 `type`。

```json
{
  "type": "BROADCAST",
  "topic": "drone/UAV01001/command",
  "data": {
    "id": "550e8400-e29b-41d4-a716-446655440000",
    "timestamp": 1793350657000,
    "clientNo": "UAV01001",
    "commandNo": "03",
    "type": 1
  }
}
```

- 所有确认和状态业务对象包含数值 `type`（实机0、仿真1）及标准 Unix 毫秒 `timestamp`。
- 接收确认保留 `commandNo`，状态使用 `uavStatus`，二者回传对应命令的 `id`。`08/09` 始终关联本轮 `03` UUID，延迟发送或切换模式不改变归属。
- `01/0A/0B/0C` 主动状态不带命令 `id`。旧工具可省略 `id/timestamp`；省略 `type` 按实机0，不可控制仿真。
- `01` 单独起飞、`06` 降落扩展命令保留。`02.taskPoints` 字段与单位不变，`cameraAngle` 仍忽略；完整示例见地面站“上位机通讯面板”。

## 媒体与配置

默认从地面媒体配置 `config/ground/media.json` 的 `root/public` 读取资源：

- 视频：`~/Media/ardupilot/public/examples/videos`
- 图片：`~/Media/ardupilot/public/examples/pictures`

起飞后由独立后台线程按文件路径排序循环播放视频，每次仿真从第一个开始，通过 FFmpeg 发布到现有 MediaMTX 的 `rtsp://127.0.0.1:8554/uav002/rectified`，不去畸变。整份列表由同一个 FFmpeg 进程通过 concat 输入连续循环，切换片段时不重建 RTSP 连接。视频需具有相同编码、分辨率及流参数，H.264 直接复制，其他同编码视频转为 H.264。落地或关闭仿真后停止本模块的发布进程。

从其他机器播放或下载时，使用当前地面站 `config/ground/media.json` 的 `public_host`，默认 RTSP 端口为 8554，匿名只读 FTP 端口为 2121。媒体服务的配置及安装入口见[地面站部署指南](ground-station-deployment.md)。

推流仅支持本机发布。发布前通过本机 MediaMTX v3 管理接口检查监听端口、路径空闲和 `overridePublisher: false`。地面媒体服务已提供该配置，管理端口默认 9997。无法确认独占时只告警并停用推流，已有发布者不受影响。

独立测试可用 `SIMULATION_MEDIA_CONFIG` 指定完整 JSON，填写 `root` 或 `public_root`、带端口的回环 `rtsp_url` 和 `mediamtx_api_port`。该文件不会从现场配置补缺。若使用远端 FTP 前缀，还需在该文件设置 `remote_ftp.enabled` 和 `remote_ftp.path_prefix`。自动化验收用[私有回环对端](../tests/support/simulation_peer.py)启动临时目录与服务，详见[测试指南](../tests/README.md)。

巡检点到达后，`09.pointPic` 随机引用 `/examples/pictures/` 下的一张现有图片。可靠落地后，`08.videoPath` 随机引用 `/examples/videos/` 下的一个文件，`JPGPath` 为图片目录。路径均相对于 FTP 虚拟根。缺图时该点不发空路径 09。结算时缺少必需的样例图片或视频会告警并回报 `0D`，已发出的 09 保留。详见[巡检终态](websocket/上位机-WebSocket%20对接.md#巡检终态)。

可复制 `config/ground/simulation_media.example.conf` 为 `config/ground/simulation_media.json`，按需修改 `rtsp_url`、`videos_dir`、`pictures_dir` 或 `root` / `public_root`。默认不用复制模板；本机 JSON 不入 Git，重启地面站加载。依赖复用现有 FFmpeg/ffprobe、地面媒体服务，无新增安装步骤。

## 维护入口

- 协议校验与示例：`ground_station_core/upstream/mapping.py`、`protocol.py`。
- 接收模式过滤及媒体启停：`upstream/service.py`；Qt 二次模式核对和巡检序列：`qt_ui/main_window.py`。
- 命令身份、航点与落地状态：`upstream/status_projector.py`。
- 仿真样例媒体：`upstream/simulation_media.py`，不调用机载视频或去畸变服务。
- [本地 SITL 参数](../visual_simulation/sitl/parameters.py)控制仿真电池模型。实机飞控参数保持不变。
