# 离线飞行日志读取器

在项目根目录运行。支持已停止写入、内容稳定的本机 ArduPilot DataFlash `.BIN`。解析只需 Python、NumPy 和本机编译的 C++17 库。构建使用项目的容量预检，运行时无 ROS、图形界面、飞控 SDK 或网络依赖。

```bash
.venv/bin/python -m visual_simulation.flight_log.build
bash tests/run.sh --tests tests/visual_simulation/test_dataflash.py
```

地面站安装器会调用[构建入口](build.py)。修改 [index.cpp](index.cpp) 后重新构建。库名包含源码摘要，生成在 `visual_simulation/local/flight_log/`。构建时需要 `g++`，不要跨机器复制库。打开 BIN 时才加载，缺库会提示构建命令，已生成的回放仍可打开。

## 按列读取

```python
from visual_simulation.flight_log import open_log

with open_log("flight.BIN") as log:
    print(log.message_ids, log.counts)
    if "XKF1" in log.counts:
        print(log.fields("XKF1"), log.metadata("XKF1")["Roll"])
        offsets = log.offsets("XKF1")
        pose = log.read("XKF1", ["TimeUS", "C", "Roll", "PN", "PE", "PD"])
        encoded = log.read("XKF1", "Roll", raw=True)
```

- `message_ids` 包含所有声明的名称与类型号，`counts` 只含实际出现的完整记录。已声明但无记录的类型返回空列。未知名称或列名抛出 `KeyError`。
- `offsets` 是按文件顺序排列的只读帧首字节偏移。文件小于 4 GiB 时用 uint32，达到 4 GiB 起用 uint64。不同消息的同名时钟可能交错，合并时按偏移还原顺序。
- `read` 返回按字段命名的连续数组。列和偏移在退出上下文后仍有效。原始微秒保留整数，`a` 为每行 32 个 int16，`n/N/Z` 为 4、16、64 字节定长数据。`c/C/e/E` 除以 100，`L` 除以 10⁷。`raw=True` 保留存储整数。
- `metadata` 逐字段提供 `code`、`unit_id`、`unit`、`multiplier_id` 和 `multiplier`。从本文件的 [FMTU](https://ardupilot.org/copter/docs/logmessages.html#fmtu)、UNIT、MULT 解析，缺失的映射返回 `None`，`#` 标记实例。倍率描述原始存储值，避免对已解码列重复应用。

## 边界和故障

[原生扫描](index.cpp)从三字节帧头和 89 字节 [FMT](https://ardupilot.org/copter/docs/logmessages.html#fmt) 引导，遇到声明才登记该类型。只按已知帧长前进，不扫描载荷里的同步字。完全相同的重复声明可接受。同步字错误、未声明的类型或冲突声明会在对应字节偏移停止。帧边界可信但字段编码未知时，仅在请求该类型的布局或数据时报告错误。

默认严格拒绝截断。已结束的 SITL 记录可能在最后一帧中间截止。显式选择 `allow_truncated_tail=True` 时，若已读到完整记录且末尾是合法帧头的前缀或已知帧的残片，返回完整前缀、发出警告并在 `truncated_at` 标出第一处未读偏移。完整时为 `None`。回放和离线核验启用该策略。日志映射期间不要覆盖、截短或追加源文件。

修改原生桥或索引宽度后，可单独运行 `.venv/bin/python -B tests/visual_simulation/dataflash_limits.py`。该[压力测试](../../tests/visual_simulation/dataflash_limits.py)用同一类型的 536,870,916 条记录检查超过 2 GiB 和 4 GiB 的偏移表，并读取文件偏移超过 4 GiB 的记录。需约 13 GB 峰值内存，临时文件约 4.30 GB。使用真实容量预检，退出时自动释放。

## 修改入口

- [_native.py](_native.py) 管理 C ABI 和原生内存。只在建索引期间持有原生句柄。[dataflash.py](dataflash.py) 按[公开的存储编码](https://github.com/ArduPilot/ardupilot/blob/Copter-4.6.3/libraries/AP_Logger/LogStructure.h)和文件自己的 FMT 解码。新增编码时同步补充[独立打包用例](../../tests/visual_simulation/test_dataflash.py)。
- [flight_rows.py](../flight_rows.py) 检查本地时钟并按偏移合并所需列。[flight.py](../flight.py) 选择主 EKF、转换坐标并分别维护 ARM 航次和 EV 片段。用法见[命令行](../examples.md#从本机飞控日志生成轨迹和画面)和[工作台](../workbench/README.md)。[SITL 真值核验](../sitl/study.py)直接消费列，用整数 RTimeUS 配对。时钟回退时不自动跨启动拼接，也不从 TimeUS 推算 UTC。
- [open_log](__init__.py) 是文件格式入口。PX4 ULog 仅预留分派位置，选择 `.ulg` 会提示尚未支持。[实时 SITL 遥测](../mavlink_io/README.md)随隔离栈单独构建，读取器无上游日志解析器回退路径。

实测范围和对照方法见[技术路线及验收](../../docs/dataflash-reader-research.md)。
