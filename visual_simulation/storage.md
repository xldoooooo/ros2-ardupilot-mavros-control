# 仿真写入容量预检

以当前开发版为唯一基线。日常回归用 `checkpoints`，画面定位先用短段或 `events`。正式原片核验、特定压力测试和数据集采集可显式选择 `full`，先明确写入规模、验收方式及释放条件。预检不会改变测试参数、删除文件或终止正在运行的任务。

## 同盘预算

| 目标盘 | 最低可用 GB | 临时数据上限 GB | 纳入盘点的目录 |
| --- | ---: | ---: | --- |
| Ubuntu 开发盘 | 150 | 250 | 本仓库 `visual_simulation/local` |
| HZ D 盘 | 180 | 200 | `D:\UE\Benchmarks`、`D:\UE\Exchange` |
| HZ F 盘 | 300 | 400 | `F:\UE\Benchmarks`、`F:\UE\Exchange`、HZ 主仓库 `visual_simulation/local` |

1 GB 为 10⁹ 字节。目录内的所有任务合并计量，包含现有版本和输入。Linux 计分配块并按 inode 去重，Windows 按文件长度保守累计，不遍历目录联接。独立挂载的原片盘按实际设备分别检查，可用空间保底 15%。在更小的工作盘上，固定保底值最多取全盘的四分之一。

1. 同盘新增量求和后增加 25% 余量。磁盘还要能容纳本用户其他进程的预留，并满足最低可用空间。预计总占用超过临时上限或容量无法确定时拒绝启动。
2. 预计占用达到 70% 提醒清理。当前占用与预留达到 85% 后，暂停新增含余量至少 1 GB 的写入。并发任务正在产生的文件与未释放的预留可能同时计入，必要时等上一轮结算后复查。
3. 启动器在本用户目录 `.cache/strawberrysim/storage.sqlite3` 串行登记各盘预留，结束时释放。下次检查忽略已退出的进程。上传由接收端预留，跨 SSH 进程的传输在连接中断且无法确认释放时最多保留 24 小时。仅预检不占额度。
4. 所有大产物放进表中目录。自定义路径也要检查目标盘余量，但表外文件结束后只反映在实际盘余中。裸命令、旧脚本及其他用户的进程不会自动取得预留。这里没有系统配额、清理服务或运行中强制停机。

## 实际入口

- Ubuntu 实验、Qt、ground_station 手动、批次按原入口启动。即使不传 `--preflight` 也会在执行时重新检查。批次按未完成案例累计，已完成案例仍需通过原有复核。原片、录像与同盘分卷归并估算，每个记录根目录另计至少 64 MiB 日志和索引。完整计划按路径与轮次估算，其他时长未知的连续订阅按 1 分钟。长于估算的自动实验须先按实际峰值预留差额。
- 隔离地面站初次预留 30 分钟。无图时间线、BIN 和日志合计按 1.25 MiB/s，视觉另计图像与索引。每 15 秒及下次起飞前复核，余量不足时提前续订，留出至少 120 秒的停止和归档窗口。续订失败会停止接收新任务并收尾。
- Ubuntu 的 UE 状态回放导出按每次曝光 64 KiB 加 64 MiB 估算。离线科研相机回读按选取的状态数、镜头分辨率及 JPEG 经验值估算。具名交接在接收端按文件长度预留，已有同摘要的交付不重复写入。源码同步包含两端暂存和 HZ 解包。
- HZ 的 `run.ps1` 在创建运行目录前检查。游戏捕获按分辨率、机位、帧数与采样间隔估算。打包同时计算展开及归档，程序按 8 GiB 加全场资源，构建盘另留 8 GiB。非标准输出和大型重建须另计峰值。可以只检查而不启动引擎。

```bash
.venv/bin/python -m visual_simulation batch visual_simulation/experiments/preview-matrix.yaml --preflight
```

```powershell
$runner = '.\visual_simulation\ue\StrawberrySim\Source\run.ps1'
& $runner -Preflight -Runs 'F:\UE\Benchmarks\Task10' -Name estimate -Package Win64
```

## 自定义写入

[容量模块](ue/StrawberrySim/Source/storage_guard.py)只依赖 Python 标准库。下例只做检查，同盘多个 `--write 目标路径 字节数` 会相加。实际写入要在 `reserve` 上下文中进行，脚本负责计算未加余量的峰值。已有预留的标准入口无需再为同一批字节重复登记。

```bash
.venv/bin/python visual_simulation/ue/StrawberrySim/Source/storage_guard.py --write visual_simulation/local/runs 10000000000
```

```python
from visual_simulation.ue.StrawberrySim.Source.storage_guard import reserve

with reserve([(output, expanded_bytes), (archive, archive_bytes)]):
    build_and_archive()
```

HZ 自写 PowerShell 脚本使用独立令牌，退出时只释放自己取得的预留。

```powershell
$py = 'F:\UE\Workspace\Env9\Scripts\python.exe'
$guard = '.\visual_simulation\ue\StrawberrySim\Source\storage_guard.py'
$token = [guid]::NewGuid().ToString('N')
& $py -B -X utf8 $guard --claim $token --pid $PID --write $output $peakBytes
if ($LASTEXITCODE) { throw 'Storage preflight failed' }
try {
    # Run the writer here and wait for it to finish.
} finally {
    & $py -B -X utf8 $guard --release $token
}
```

## 回收边界

收到容量提示后先确认由谁写入、是否仍在运行、当前版是否引用以及是否已验收。记录探索方向、结果和复测方法，按授权回收已结束且可再生的旧产物。不得动原始实拍、实机标定、地图、用户改动、当前依赖和未确认交付。实时采集期间禁止并行批量清理。
