# 线与 Tag 的成像退化试验

在工作台的「黑线」或「Tag」表中选中一行，点击「外观退化」。轻度和重度按钮填入一组可继续编辑的区域。可逐行添加或删除，点击「应用」后再保存场景。「干净」清空当前对象的退化，「还原本次编辑」回到打开对话框时的值。胶带小窗将折线展开，聚焦退化区并放大宽度。请在下视预览和原始 JPEG 中复核实际位置、留白、曝光和相对运动。

## 布设与材质

`lines` 和 `tags` 的元素可带 `defects` 列表，省略或空列表表示干净。示例给一条 15 mm 的胶带增加灰尘、局部覆盖和局部磨损。Tag 的实物比独立校准表向东偏 20 mm，左边缘有磨损。

```yaml
lines:
  - start: [0.2, 0]
    end: [3.8, 0]
    width: 0.015
    color: [12, 12, 12]
    defects:
      - {kind: dust, rect: [0.35, 0, 0.75, 1], strength: 0.22, seed: 42}
      - {kind: occlusion, rect: [0.50, 0, 0.53, 0.70], strength: 1, seed: 44}
      - {kind: wear, rect: [0.55, 0.7, 0.71, 1], strength: 0.45, seed: 43}
tags:
  - id: 1
    x: 4.02
    y: 0
    size: 0.15
    yaw_deg: 0
    defects:
      - {kind: wear, rect: [0, 0.2, 0.15, 0.8], strength: 0.35, seed: 43}
configured_tags:
  - {id: 1, x: 4.0, y: 0, size: 0.15, yaw_deg: 0}
```

| 字段 | 约定 |
| --- | --- |
| `kind` | 必填。`dust` 降低对比度，`occlusion` 覆盖局部，`wear` 使胶带露出地面、码面露出底纸 |
| `rect` | 默认 `[0,0,1,1]`。依次为 U 起、V 起、U 止、V 止，均在 0～1 内，起点应小于终点 |
| `strength` | 默认 1，范围 0～1。0 无作用。遮挡强度表示不透明度。灰尘强度按局部噪声调制，磨损强度为切除阈值，均未经现场材料标定 |
| `seed` | 默认 0，非负整数。固定灰尘和缺口图案。均匀遮挡无需随机采样 |

胶带的 U 从起点沿折线弧长到终点，V 从前进方向的左缘到右缘。Tag 的 U 从左到右，V 从上到下，相对官方图案的编码黑框，外部留白不计入。胶带按每米 1600 个纹素分块，每块最长 8192 个纹素。区域按纹素中心取整，小于一个纹素的区域可能未覆盖采样点。

预设以 U = 0.55 附近的 3.6 m 试验段为基准。长胶带的轻度遮挡长 108 mm、重度长 1.08 m，灰尘和磨损区长 1.44 m。更短的胶带等比例缩小。保存后按显式 U、V 解释，读档不会再次缩放。调整整条线长度后若想保持缺陷物理大小，请重新选预设或修改范围。

多项按列表顺序叠加。几何和遮挡继续使用 ENU 米制坐标，Tag 朝向用度，颜色用 BGR 0～255。旧 `occlusion` 从整张纸的右侧覆盖，世界坐标的 `occluders` 绘制在标记上方。仅清除 `defects` 会保留这些独立遮挡。省略 `configured_tags` 时从物理位置生成校准表，显式列表可独立指定 ID、位置、尺寸和朝向。校准表不接收退化参数。

[材质生成](defects.py)在相机投影前写入物理纹理。[地面](ground.py)、OpenCV、EGL 和 UE 原生导出共用这一层。实拍镶嵌需有去除原标记的 `editable_texture`。EGL 需要已构建的厂房资产。UE 必须按修订后的布局重新导出并加载匹配的原生包，旧单廊实时传感器会拒绝与库存原生层不符的编辑。原有录像保留当时的曝光。

## 同位姿原片与检测

先按[仿真构建说明](README.md)准备本地隔离栈。以下命令在仓库根目录运行。只在离线子进程加载检测器，不启动 ROS 节点。

```bash
p=.venv/bin/python
d=visual_simulation/local/defect-study
mkdir -p "$d"
(
    source /opt/ros/jazzy/setup.bash
    source visual_simulation/local/stack/install/local_setup.bash
    export PYTHONPATH="$PWD/visual_simulation/local/stack/correction_service:$PYTHONPATH"
    "$p" -m visual_simulation.defect_study samples --output "$d/samples"
)
```

默认生成 20 组，每组胶带和 Tag 各 5 个位姿。每种材料独立测试轻重两档，再分别组合到胶带、Tag 及两者。最后清除缺陷并复核全部 JPEG 的 SHA-256。输出目录须为新目录。`manifest.json` 记录种子、相机和位姿。每组的 `scene.json`、`down_*.jpg` 和 `frames.json` 可按帧复核。`metrics.json` 汇总结果。

指定 `--scene visual_simulation/layouts/three.json --line-id A01-L2 --tag-id 0 --line-u 0.55` 可选择布局和采样位置。附加 `--changed 编辑后.json` 时逐帧比较两份原件，保留各自所有布设。位姿按第一份固定。可追加 `--backend egl` 单独采样已构建的场景。默认镜头为 1920×1200 的 refresh 校正图，Tag 识别使用 tag36h11。检测器只接收原片、标定和服务所需的配置，位姿和标签在检测后用于评分。

| 离线量 | 分母及限制 |
| --- | --- |
| `line.detected` | 巡线检测有效的帧数。未经过控制器，无法说明实际采用率 |
| `line.visible_ratio` | 各位姿无遮挡中心线总长与首组之比。相同布设才可直接比较 |
| `line.error_px` 与 `lateral_error_px` | 检测支撑段中点到最近可见线段的距离与横向分量。跨越间隙时两者可能不同 |
| `tags.detected / full` | 同 ID 检出数除以完整投影数，遮挡漏检保留在分母。局部入画单列。角点和机体位姿误差只统计有测量的样本 |
| `tags.visible_fraction` | 黑框内未被不透明遮挡覆盖的面积比例，按 256 × 256 网格取并集 |
| `print_weight` | 各受损对象全表面的原印刷层平均保留权重，按列表下标记录，计入灰尘和磨损。它与几何可见率及检出率分别计算 |
| `changed_pixels`、`mae_gray` | 解码灰度相对首组同位姿的变化像素数及全幅平均绝对差，含 JPEG 编码影响 |
| `unexpected_ids_all_frames`、`unconfigured_ids_all_frames` | 在全部曝光中分别计数。前者未出现在物理投影中，后者未列入服务配置。真实印错的 ID 可以被正确解码，但缺少配置时没有位姿估计 |

### 离线复测

2026-12-26，Ubuntu 开发机，OpenCV，种子 42。默认 5.4 m 场景、富阳和建德各 20 组，每组 10 帧。两厂指定 `--line-id A05-L2 --tag-id 4 --line-u 0.55`。三处恢复后的 JPEG 均与各自基线 10/10 一致，600 帧中物理投影之外的 ID 共 0 个。表中误差取默认场景的中位数。

| 场景 | 线可见长度比 | 巡线检出 | 横向偏差 px | 码面可见 | 同 ID 检出 | 角点 px | 机体位置 mm | 方向 ° |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 干净 | 100% | 5/5 | 0.047 | 100% | 5/5 | 0.115 | 6.59 | 0.293 |
| 轻度组合 | 83.5% | 5/5 | 0.095 | 99.5% | 5/5 | 0.119 | 6.24 | 0.277 |
| 重度组合 | 0% | 0/5 | 无 | 44.9% | 0/5 | 无 | 无 | 无 |
| 恢复 | 100% | 5/5 | 0.047 | 100% | 5/5 | 0.115 | 6.59 | 0.293 |

初版轻度遮挡宽度取全长的 3%，在两厂长胶带上分别达到 0.94 m 和 1.24 m。固定 U = 0.529 的相机和遮挡右边界，仅将遮挡长度缩到 108 mm 后，两厂巡线均由 0/5 恢复到 5/5。调整后的预设在两厂的轻度组合可见长度比均约 83.6%。另将默认场景中配置表的 X 单独增加 20 mm，10 张原片未变，机体位置误差中位数增至 16.21 mm。

## 5.4 m 软件闭环

使用原[共享下视批处理](shared.md)，只在本机隔离 SITL 会话运行。下列批次串行执行 9 个条件，使用相同的航点、镜头、种子、搜索参数和漂移。策略为巡线，未启用原生避障和巡检后台。仿真共享下视仅服务于本次独立的网络和 IPC 命名空间。避免与其他闭环会话并发。

```bash
"$p" -m visual_simulation.defect_study plan --only clean line-light line-heavy tag-light tag-heavy \
    both-light both-heavy wrong-id restored > "$d/plan.yaml"
env -u DISPLAY -u WAYLAND_DISPLAY "$p" -m visual_simulation batch "$d/plan.yaml" --output "$d/batch"
"$p" -m visual_simulation.shared verify "$d/batch"
"$p" -m visual_simulation.defect_study score "$d/batch" --output "$d/score.json"
```

`plan --only clean line-heavy tag-heavy restored` 可挑选子集。省略 `--only` 时生成 8 个外观对照，跳过仅改物理 ID 的 `wrong-id`。重度码面和错码条件要求原系统因搜索耗尽停止、没有正式校准或融合。重度线段要求同一航段确有丢线并重新采用。批次判据列在 `batch.json`，保护符合预期也保留实际失败状态。复测换新目录，续跑遵循原批次的 `--resume` 规则。

[闭环评分](defect_score.py)读取选中的航次记录，按 `stamp_ns` 对齐原片，按 `sample_ns` 对齐曝光时刻的 FDM。V5 的表切换以原片交付前确认的 `tag_cache` 回读为准。未能配对、局部入画、无目标和误认分列。预检仅有请求 ID 的可见标志。正式检测另有全部已读 ID 和首个解算结果，可核对角点误差、机体位置与方向误差。空样本输出 `null`。

巡线采用率按控制器实际采用数除以已对齐的巡线输入数。`visible_input_rate` 按有几何标注的巡线输入统计含可见中心线的比例，`groups` 中的横向偏差取自 FDM。`losses` 是退出观察的时间，`reacquisitions` 只记同航段、同修订且有明确失线原因的重获。另核对校准应用、融合、相机释放与落地。
