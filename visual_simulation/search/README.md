# 航点 Tag 自动寻码对照

开发机隔离 ArduPilot SITL 的验证结果见[实验记录](results.md)。使用同一虚拟下视源、模拟 Odin、生产校准服务、extnav、MAVROS 和控制节点。真值只参与传感器生成和事后评分。实验不连接设备，不使用地面站的模拟等待。

## 固定输入与通过条件

- 主对照用 [02 窄镜头](../cameras/refresh.yaml)，1920×1200 去畸变，四角残差 0.25 px。起点 (0, 0, 0.90)，末点 (5.06, 0, 0.90)，全程机头朝 +X。只有末点选中 15 cm 的 Tag 1，执行 FIRST。沿真实水平路程向 Odin 的世界 X 加入 0、−0.04、+0.08 m/m 偏差，速度仍由独立传感器生成。使用种子 42，每轮新飞控、新会话、空窗口。虚拟源 15 Hz，预检测与正式采样各自选帧。
- [计划](plan.py)把同组输入展开成旧版 `legacy`、新版关闭 `off`、连续 `continuous`、分段 `stops`。新旧关闭组在漂移场景预期保留原 20 s 未见目标保护。自动寻码组要求漂移场景完成停稳复核、正式校准、实际修正、修正样本身份匹配、控制器确认融合及两点任务。无漂移组不得启动搜索移动。每轮同时检查起飞锁定配置、原航点顺序、移动方向、边界、重复进度、过早校准和旧图像。
- 仅在已知空旷的仿真平面显式给出前方 0.60 m 净空。实际限速、边界、停车及时间参数在 `manifest.json` 的 `preflight.onboard` 核对。分段每次最多移动 0.15 m，停稳后观察 0.50 s，持续使用同一参考生成、跟踪器和机载搜索边界。两种方式均先正常入点。在飞控侧保护、最大偏移、正式融合均满足后，优先比较运行稳定性、额外停留时间、制动及恢复瞬态。
- `extra` 包含 [03 广角](../cameras/intel.yaml)、20 m 中途三枚已配置但未勾选的码、相同机头朝向的折返、无黑线及缺线后重获、错误 ID、遮挡、范围外目标、首点、零长度、两码沿窗、人工接管、相机与定位故障。两码异常试验故意让真实移动基线与地图偏差过大，预期第二次正式配准拒绝且不重复搜索。对照使用零漂移，要求两次融合。
- `turn` 在转弯处把前方净空设为零，要求仅后搜。初始位置阶跃的 `restore` 要求下一航点恢复原命令生成器。二阶轨迹跟踪的 `filter-missed` 强制走完第一侧并反向。巡线 `gap` 记录失线后的沿线延长，`reacquire` 使用 8.06 m 航段和 1.1 m 缺口，要求有失线后重新采用的记录。
- `wide-short` 和 `wide-short-off` 以广角镜头、+8 cm/m 同输入核对原位校准的采样余速及融合后的位移。这两项都预期目标直接可见。广角标定使用项目中的 03 参数，安装位姿仍待独立验证。
- `miss_enroute` 在入点前用无 Tag 地面渲染，迫使途中漏检。 `lost_on_stop` 在首次制动到恢复移动之间遮去 Tag。两个故障均改变输入图像，检测与状态机保持生产实现。`search_camera` 入点后中断图像，`search_odin` 搜索中暂停模拟 Odin 2.4 s，`search_cancel` 发送显式悬停。遇障悬停用隔离图内的 CHECK_LINE 协议应答，`blocked` 在机载报告搜索移动后持续返回 NO_PATH。该项只验证许可、制动与超时，不具备点云场景或规划器净空验证能力。

## 复跑

先按[平台依赖](../README.md)构建 ArduPilot，确认正在使用同一提交的工作树。用全新目录保存结果。建议同一时刻只跑一轮精测。每轮约一分钟。以下命令中的旧版栈可选，但比较共享前的基线时须保留。旧版入口只接收旧格式计划。

```bash
set -eo pipefail
root=$PWD
v=$root/visual_simulation
mkdir -p "$v/local"
d=$(mktemp -d "$v/local/search-XXXXXXXX")
py=$root/.venv/bin/python
export ARDUPILOT_ROOT="${ARDUPILOT_ROOT:-$root/../ardupilot}"
unset VISUAL_SIM_STACK

"$py" -m visual_simulation.search.plan legacy > "$d/legacy.yaml"
bash visual_simulation/build_sitl.sh c323013
old=$(realpath "$v/local/stack")
git archive c323013 visual_simulation | tar -xf - -C "$old"
(cd "$old" && VISUAL_SIM_STACK="$old" "$py" -m visual_simulation batch "$d/legacy.yaml" --output "$d/legacy")

bash visual_simulation/build_sitl.sh HEAD --tag-search
"$py" -m visual_simulation.search.plan continuous stops > "$d/pairs.yaml"
"$py" -m visual_simulation batch "$d/pairs.yaml" --output "$d/pairs"

bash visual_simulation/build_sitl.sh HEAD
"$py" -m visual_simulation.search.plan off --repeats 1 > "$d/off.yaml"
"$py" -m visual_simulation.search.plan extra > "$d/extra.yaml"
for name in off extra; do
    "$py" -m visual_simulation batch "$d/$name.yaml" --output "$d/$name"
done
"$py" -m visual_simulation.search.score "$d"/{legacy,pairs,off,extra} --output "$d/trials.csv"
```

使用 `--only short-continuous-1 short-stops-1` 指定主对照子集，或 `extra --only lost missed` 指定异常子集。批处理遇到未达预期的试验会保留记录并返回非零，可单独运行评分命令。普通 `bash visual_simulation/build_sitl.sh` 不包含实验分段逻辑。显式请求分段时若参数无法回读，预检拒绝。完整历史表还包含 [timing](../experiments/timing.yaml) 的 `late-only` 和 [faults](../experiments/faults.yaml) 的 `unsynchronized`，可按[已有批次](../README.md)复跑。

当前脚本按机载 YAML 使用 32 s 搜索总时限、0.12 m 单侧停车余量。实验记录中的 25 s / 0.06 m 和 32 s / 0.06 m 来自中间构建，仅用于解释选型和边界问题。按上述命令重跑得到的是当前配置表现。

已有 `run --mode sitl` 和 `batch` 均可加载自定义实验。下例在已知空旷的水平地面，使用限 jerk S 曲线和轨迹 PD+DOB。场景应包含带 `tag_id` 的校准航点。

```yaml
strategy: straight
generator: jerk_limited_s_curve
tracker: trajectory_pd_dob
correction: single
tag_search: true
search_forward_clearance_m: 0.60
video: {fps: 15}
odin: {drift_m: [-0.04, 0, 0]}
```

`strategy` 可选 `straight`、`line`、`hover_on_obstacle`。`generator` 还可选 `step_position`、`trapezoidal_profile`、`second_order_filter`，`tracker` 还可选 `position_pd_dob`。省略开关保持原到点行为。新端仅在控制及校准端均报告协议 1 时请求自动寻码。不要将此处的仿真净空值写入现场默认配置。

## 读表

[评分入口](score.py)只读已完成的记录，保留失败和中断的行。每行对应一个独立试次。空值表示不适用或缺证据。

- `paired` 为场景、镜头及算法标定、注入、种子、配置、飞控与参数的输入摘要，忽略寻码专用选项。仅在摘要一致时比较。另列控制二进制、预检测摘要以及搜索速度、加速度、步长、停留和边界。比较不同实现时保留这些区别。`profile` 顺序为策略/锁定生成器/锁定跟踪器，`active` 为实际回读生成器/跟踪器，枚举见 [ControlStatus](../../src/guided_interfaces/msg/ControlStatus.msg)。`expected` 对应计划中的终态、错误原因与事务数检查，需要同时看各项动作证据。
- `visited` 为业务航点首次切段序号。`early` 标记途中异常触发正式校准，`wrong_id` 标记出现未勾选目标的预检，`stale_samples` 统计正式作业开始之前或无法关联源帧的接受样本。`enroute` 取机载可靠见码，`seen` 为有效预检至少一次阳性。`rechecks` 是进入停稳复核次数，`rechecked` 是搜索后进入正式作业。`estimated`、`applied`、`fused` 分列正式收敛、extnav 激活及样本身份匹配后融合确认次数。
- 位移和速度沿末个原入点航段投影。计时从原到点成立至终态，另列入点至采样、首次移动至采样、正式作业至融合完成。参考与实测动力学区间从入点至启动正式作业，未启动时止于终态。`search_v_mps` 从首次移动起，`sampling_v_mps` 仅取正式作业到应用前。参考用同周期速度及加速度。FDM 用源时间相邻速度差分计算加速度。两者再差分得到 jerk，不跨越超过 20 ms 的间隙，峰值可能含离散与量化效应。
- `controller_max_m` 为机载 10 Hz 状态回读的最大偏移。`ref_max_m` 以入点原参考为中心，`fdm_max_m` 先按同期姿态及跟踪误差还原物理中心。三者分别与单侧上限比较，任一越界即标 `limit_exceeded=True`。未搜索或缺少足够证据时留空。保护原因符合计划的试次也可能越界。
- `*_brake_m` 从首次收到制动状态记录最大同向续行距离，受状态发布周期影响。`*_overshoot_m` 为超过对应参考停车目标的距离。两项均包含复核期间的滑动，到再次起步、正式作业或终态为止。`cross_m` 取末校准航段真值横向误差峰值。`fusion_m`、`recovery_m` 分别为修正生效至融合确认和任务完成后首秒内真值平面相对位移峰值。
- `fps` 和 `drops` 描述虚拟源。`precheck` 取末校准目标的有效预检，`formal` 取对应正式作业的全部检测回复，`line` 取巡线读者的逐帧响应，包括无黑线或无同步位姿的反馈。`*_hz` 按去重后源帧数量减一除以首末采集时间差。`*_age_p95_ms` 取采集至 ROS 观察者收悉的延迟 P95，巡线用本地回复就绪时间。正式鉴别可包含未被采纳的帧。该指标与算法耗时、物理 UVC 吞吐分别记录。
