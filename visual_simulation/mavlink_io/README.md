# 隔离 SITL 的 MAVLink 遥测

当前工作进程用 ROS 2 Jazzy 的 libmavconn 收发 ArduCopter 遥测。部署、运行和协议测试均无需 pymavlink。实飞 BIN 与仿真 BIN 走[离线读取器](../flight_log/README.md)，普通地面站无需加载遥测桥。

## 构建和诊断

首次安装见[地面站与隔离栈](../../docs/ground-station-deployment.md#媒体与本地仿真)。`bash visual_simulation/build_sitl.sh` 和地面站安装器的 `--with-sitl` 都会构建原生桥。已有隔离栈、只更新本模块时，在项目根目录执行以下命令。

```bash
.venv/bin/python -m visual_simulation.mavlink_io.build
.venv/bin/python -B -m visual_simulation.sitl.versions
bash tests/run.sh --tests tests/visual_simulation/test_mavlink_io.py tests/flight/test_priority_parameter_reads.py
```

[构建器](build.py)需要 C++17、`python3-dev`、`pybind11-dev` 与 `ros-jazzy-libmavconn`。扩展存放在 `visual_simulation/local/mavlink_io`，按本机 Python ABI、C++ 源码和构建脚本匹配。更新 Jazzy 的头文件或共享库后请在目标机重建。选取历史飞行栈时，工作进程和遥测桥仍来自当前工作目录。

## 链路和修改入口

- [任务入口](../sitl/mission.py)在私有命名空间内启动本机 ArduCopter。[遥测线程](../sitl/telemetry.py)只接回环 TCP 5760，订阅状态、读回参数、设置仿真原点、注入实验受力。控制仍由 MAVROS 通过 5762 完成。飞前继续核对进程、端口、飞控身份和回读结果。
- [连接层](connection.cpp)继承 `mavconn::MAVConnInterface`，使用 `parse_buffer` 处理分包、校验与方言分派，用 `mavconn::MsgBuffer` 生成 MAVLink 2 帧。遥测线程独占同步收发与关闭，避免异步回调跨越连接生命周期。每批最多读取 16 KiB，等待和解析时释放 Python GIL。开启 `TCP_NODELAY`，避免连续写入受力参数时第二帧等候前一帧的 TCP 确认。这个本地通道未配置签名密钥，拒收带签名的帧。
- [消息层](messages.hpp)使用生成的 C++ 类型。新增观测消息时，更新筛选、解码、Python 消费者和[独立打包测试](../../tests/visual_simulation/test_mavlink_io.py)。只接受飞控组件的有效消息。转发的 MAVROS 伴随组件心跳不会触发订阅或满足飞前检查。
- `SIM_STATE` 的 `arrival_ns` 取原生解析回调时间，`sample_ns` 保持为空。它仅供[离线复核](../sitl/study.py)。模拟 Odin 仍从独立 FDM 产生。电机采样按 FDM 的接收时刻回看最近 250 ms，忽略从未报告过有效转速的全零 ESC 占位值。
- 收尾后在 `manifest.json` 的 `telemetry` 中查看完整样本数、非有限状态数、坏帧数、过滤的其他来源数和单批峰值。缺少遥测桥只影响隔离 SITL。连接断开、飞控身份或关键参数不匹配时终止本轮。

## 依赖边界

libmavconn 随 MAVROS 发布，采用上游提供的 [BSD 选项](https://github.com/mavlink/mavros/blob/2.14.0/LICENSE.md)。分发时请核对[版权和许可条件](https://github.com/mavlink/mavros/blob/2.14.0/LICENSE-BSD.txt)及 [MAVLink 生成代码条款](https://github.com/mavlink/mavlink/blob/master/COPYING)。项目使用 Jazzy 提供的消息头文件，无需运行生成器。外部 ArduPilot 可执行文件、独立工具链和操作系统软件包的许可需分别核对。
