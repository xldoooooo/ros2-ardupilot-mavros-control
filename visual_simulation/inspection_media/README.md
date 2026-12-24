# 无界面巡检与云台媒体

本入口在开发机的[隔离 SITL](../README.md#本机隔离闭环)运行。先安装项目 `requirements-gui.txt` 中的 websockets 15 和 PyAV，再构建独立副本。无需 Qt、显示服务、物理相机、现场配置或媒体守护进程。建议单机串行执行，避免编译和多套仿真挤占编码资源。下列目录需为空。

```bash
m=visual_simulation/inspection_media
d=visual_simulation/local/inspection
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/short.yaml" --output "$d/short"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/batch.yaml" --output "$d/full"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/faults.yaml" --output "$d/faults"
env -u DISPLAY -u WAYLAND_DISPLAY .venv/bin/python -m visual_simulation batch "$m/search.yaml" --output "$d/search"
.venv/bin/python -m visual_simulation.inspection_media "$d/short/first-two" "$d/full"/round-{one,two}
.venv/bin/python -m visual_simulation.inspection_media --expected 0D "$d/faults"/{hidden-tag,odin-interrupted,downcam-disconnected,hover-takeover,undeliverable-photo,reject-after-takeoff}
.venv/bin/python -m visual_simulation.inspection_media --require-search "$d/search/capture-before-search"
```

- `inspection: true` 要求 `mode: sitl`、`correction: multi`。先验证单独的[两点档案](profiles/short.yaml)。[十点计划](batch.yaml)按原始业务点号套用 [fuyang 适配](../../config/ground/route_profiles/round2.yaml)，每轮独立启动 SITL、WebSocket、编码和媒体库。两轮间允许复用飞控票据数字，03 UUID 和存储目录必须不同。此计划未测同一套常驻飞控连续两轮。
- [异常计划](faults.yaml)先在飞前关闭隔离校准服务，核实无解锁、无曝光与单一 0D，再依次遮挡首码、中断 Odin、切断下视和发出悬停接管。首点由机载端到点时触发一次照片，组合结果应为单一 0D。交付故障给第二点超长照片编号，验证生产媒体库在文件名超长时拒绝入库，航点和降落已完成时也应发 0D。第六例保留物理码和 02，仅在校准表保留 Tag 0。验证起飞后机载端以第 2 点使用未知 Tag 2 拒绝航线，零张照片且最终落地。未到点的预检错误也可生成 0D，须根据 `batch.json` 的原因、采样、融合和照片证据区分。查看 `media/summary.json` 的 landed 可知正常任务是否确认落地，最终保护或清理后是否落地查 `metrics.json` 的 landed。
- [组合寻码](search.yaml)保留前两点和目标位置，第二枚物理码和配置表均沿 +X 移动 0.50 m。机载第一次到达即触发拍照，之后移动寻码、停车复核均不能触发重拍。复核工具加 `--require-search` 检查共享下视、搜索移动、停车复核、拍照时序和每个原始编号的独立归属。
- [复核工具](__main__.py)只读记录，按曝光时间连接动力学真值。它检查 02/03 与照片、抓拍票据、曝光帧、文件摘要及录像逐帧 PTS，报告采集频率、耗时、终态原因和最后的飞控状态。拍摄误差取曝光时 FCU 位置至航点的三维距离。`request_to_09_ms` 从收到机载抓拍请求计到本机对端收到 09。预计终态不符或证据缺失时退出码非零。预期失败另用批次核对具体原因。出现 `dropped` 时，交付可解码但缺段的影片并告警，帧率未达标。

## 数据边界

[Inspection](__init__.py)只在网络、IPC、进程空间隔离且 ROS 域 231、LOCALHOST 校验通过后运行。它监听机载视频控制、抓拍和任务状态。仅原实验驱动提交航点。媒体子进程通过独立队列接收曝光和任务事件，没有 ROS 控制权。任务预检查验 WebSocket 两端的回环地址、端口和本轮子进程 PID。禁用代理和外部传输。观察端查看 `media/public` 下的文件，路径按该目录为虚拟下载根解析。无 FTP、远程上传、RTSP 或现场地址。

- [peer.py](peer.py)在本轮专用回环端口完成订阅和真实 WebSocket 收发。复用地面站解析器与适配器，校验主题、编号、UUID、类型及内容。修改模拟业务输入时，在场景航点填写 `index` 和可选 `photo_no`。编号默认值取 index，文件名对 photoNo 独立转义。模拟上位机只允许本轮 02 和 03，连接断开后允许同端点重连补发一次，不重复执行。此入口没有接入现场端点，也不恢复旧进程的待发终态。
- [gimbal.py](gimbal.py)按 SITL 时间以 30 Hz 生成 1920×1080 相机。使用场景中轴对齐盒体、朝 −Y 的实体标牌和 `world.cameras.gimbal` 外参及水平视场角，独立于下视。曝光只取实际物理样本。目标可见表示标牌中心在图像内且未被前景挡住。当前为固定朝向、无畸变、简化表面遮挡的合成镜头，未标定实机光学、运动模糊或云台响应。沿用协议对 cameraAngle 的处理。
- [storage.py](storage.py)将同一曝光的 MJPEG 包用于抓拍和录像输入。生产 [CPU 中继](../../video_service/relay_cpu.py)从管道编码 H.264。照片走 [MediaStore](../../video_service/media_store.py) 原片哈希核验、入库和校正。处理结果必须可读才交给[状态投影器](../../ground_station_core/upstream/status_projector.py)。未加载样片插件。[worker.py](worker.py)在完成航点、可靠降落、实际照片回执和录像逐帧验证后送出 08，失败走 0D。本批按即时照片处理，未覆盖 FTP 延迟照片、机载补传和超时后重建。

## 证据目录

每轮 `media/` 独立保存 `route.json`、`profile/`、`wire.jsonl`、`terminal.json` 和 `summary.json`。消息按接收端记时。终态先落盘，收到本机对端的观测后标记 delivered，协议没有业务 ACK。`gimbal.jsonl` 保存帧号、真实位姿、FDM 源秒、采样与到达纳秒、编码完成时刻、视频 PTS 和入镜目标。`inventory.json` 把成品与原图、03、飞行票据、抓拍事件和曝光关联。原片在 `internal/`，成品在 `public/`，另保留 `projector.log`、`relay.log` 等诊断文件。
