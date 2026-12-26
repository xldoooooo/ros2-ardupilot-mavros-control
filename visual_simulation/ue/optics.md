# UE 与 EGL 原片离线核验

在仓库根目录执行。输入为一份回放状态和各档的原片目录。完整结果写入 JSON，包含每帧的源时刻、相机变换、图像摘要、检出结果和误差。只需项目 Python，无需启动 UE、ROS、显示服务或 GPU。

```bash
p=.venv/bin/python
# 旧版 PNG 或双路 JPEG。若每两个状态曝光一次，加 --step 2
"$p" -m visual_simulation.ue.optics samples/flight.jsonl native \
    --reconstructed tsr --output optics.json
# 04 的同源逐路比较。从第 2000 行起取 600 个状态，包含未曝光的状态
"$p" -m visual_simulation.ue.optics samples/flight.jsonl ue-flight \
    --start 2000 --count 600 --egl egl-flight --output pair.json
# 多廊静态验收。以首份清单的光学位姿为投影依据
"$p" -m visual_simulation.ue.optics egl-static/delivery.jsonl egl-static \
    --layout visual_simulation/layouts/fuyang.json --output static.json
# 少量代表帧无损解码另存
"$p" -m visual_simulation.ue.optics samples/flight.jsonl ue-tag0 \
    --start 1513 --count 6 --decoded tag0-png --output tag0.json
bash tests/run.sh --tests tests/visual_simulation/test_ue_optics.py
```

## 采集身份与分母

- 每档单独一个目录，保留无标注的原图。UE 旧格式接受 `down_002623.png` 和 `gimbal_002623.jpg`，新格式为 `<camera_id>_<frame:06d>.jpg`。有 `delivery.jsonl` 时按相机 ID 和源 `frame` 联接，核验 `path`。EGL 文件的七位数表示相机独立的 `seq`，需要对应清单。并发乱序按源号还原。同一档混用会话、重复曝光、摘要错配、时间或光轴不符、尺寸变化、JPEG 长度或 SHA-256 不符会报错。只在原始记录提供相应字段时执行该项交叉核验。
- 默认读原图目录中的 `camera_rig.json`，也可用 `--camera-rig 04` 或指定冻结装配文件。没有装配时兼容原 03 双路。可用 `--sensors down,gimbal_left` 限定相机。旧单廊默认富阳，建德加 `--farm jiande`。多廊须用 `--layout` 指定采集时的布局。实例的 `role` 决定下视 Tag、侧视读号或普通监视评分。
- 报告的 `denominator` 标明曝光集合的来源。有 `captures` 的请求文件沿用其计划。普通回放请传采集时的 `--start`、`--stride`、`--count`，从零计行、按源行取样，装配时钟为每路重建独立序号与纳秒曝光时刻，预滚动从文件开头推进云台。旧双路按每个选中状态曝光。直接用含 `pose`、`t`、`T_world_camera` 的 `delivery.jsonl` 可核对静态点，此时只覆盖清单列出的槽位。
- 对无独立曝光表、未指定采集范围的散图，`archive_union` 只取所有档清单和文件中已知的同镜头源号并集。所有档都未存、且无记录的曝光无法推断。已知缺图计入 `expected` 和 `missing`，其完整入镜标记仍进入检出率分母。`frames` 只计实际解码图像。`paired` 对比原生和第二档，`paired_egl` 单独对照 EGL。每对都列出单侧缺失和双侧缺失。
- `--decoded` 需要新目录。原位读取 JPEG 或 PNG，按源号另存无损彩色或灰度 PNG，`manifest.jsonl` 记录原文件名、编码、来源档和前后摘要。解码副本保留 JPEG 已有损失，不能作为未压缩的渲染原图。

## 如何读光学结果

[评分入口](optics.py) 按实例记录有效 `K`、`D` 和原始物理、算法标定。原始模式使用镜头畸变，校正模式使用有效零畸变。全程直接读取交付像素，不做二次畸变、去畸变或有损编码。[索引与核验](optics_capture.py) 在全帧测量之外校验来源。图像检测不接收真值位姿、投影区域、仿真可见标志或目标编号提示。

- 下视复用[全帧 36h11 亚像素检测](../field/survey.py)，用算法标定和 `configured_tags` 做 OpenCV 迭代 PnP，去除相机安装偏移后得到 FCU 位姿。无配置表时沿用物理表。独立的[几何模型](../camera.py) 才使用真实曝光变换和物理纸面。角点按印刷左上、右上、右下、左下依次计算像素距离，不拟合排列。位置误差为 FCU 三维距离（mm），姿态误差为相对旋转角（°）。近正视平面 PnP 可能有歧义。
- 侧视采用[标牌读号器](../inspection_media/gimbal.py) 在整张图的半分辨率副本上找四边形和数字，再映射回交付像素。多廊投影取光心所在通道的两个架面，依照实测镜头朝向和牌面法向判断正反面，兼容倒飞调头。白色数字框位于蓝色标题下方，故 `panel_error_px` 对比白框四角平均位置，另列实体面中心 `face_center_px`、牌面四角和投影宽度。小于一个像素的掠视投影仍保留，结合 `missed_face_width_px` 区分远侧影和近距大牌。
- `full` 计四角都在画幅内的物理标记次数，`partial` 计局部入镜。`detected` 按完整入镜且编号吻合计次。漏检和遮挡保留在 `full` 中。`box_occluded` 仅为下视包围盒近似。`unexpected_ids` 为无对应物理投影的解码结果，`unconfigured_ids` 为配置表缺少的解码编号。`id_coverage` 分母是完整入镜的不同编号数，整条任务覆盖还需对照巡检清单。无有效样本的误差或比例为 `null`。
- 配对的 `matched_delta_px` 统计双方同号完整标记角点或数字框中心的像素差。`mae_gray` 为整幅 8 位灰度平均绝对差。若源状态有 `phase`，另给出静置、转动和单侧云台动作等各段结果。
- `detail_rms_gray` 为每个不重叠 2×2 像素块的对角 Haar 差分 RMS，系数为（左上 − 右上 − 左下 + 右下）/ 2。`frame_change_rms_gray` 与 `detail_change_rms_gray` 分别统计相邻整帧和相邻高频分量的变化。纹理、光照、运动与 JPEG 都有贡献。对同源不同渲染设置，应同时看起始帧与全段分布。
- `history_fraction` 用原生前帧减当前帧得到变化 D，第二档当前帧减原生当前帧得到残差 E。分别去均值后计算 Σ(E×D)/Σ(D²)。理想混合 25% 前帧时得 0.25。结果保留符号、无截断。仅在相同渲染设置、只改变时域重建时适合辅助判断残影。跨引擎、改变光照、噪声或材质都会改变该值。断号、丢图、时间未前进或变化为零时跳过。有曝光序号按序号判断连续性，散图用 `--step` 的源帧号差。

富阳旧单廊 `demo.jsonl` 的第 192 帧适合查果叶，全部 661 帧都没有完整入镜的地面 Tag。`flight.jsonl` 可选 1513、2623、4235 帧分别查看 Tag 0、2、4，6918–6925 帧连续穿过 Tag 2 上方。重建档应按源序播放使时域历史生效。独立离线评分不评价生产校准调度、融合或飞行闭环。
