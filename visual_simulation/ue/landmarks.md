# 两厂固定机位原片核对

`visual_simulation.ue.landmarks` 把 Qt 工作台审计的同名点组织为 04 静止机位，交给 UE 科研相机和 EGL 独立曝光。最终对比的是原片中读出的坐标、工作台投影、UE 坐标模型投影和科研针孔投影。Qt 平面图坐标只用于地图回查。运动回放、畸变档和标记姿态误差另见[原片光学核验](optics.md)。

## 复跑

在仓库根目录执行。先准备[多廊资产](../factory/README.md)、EGL 和支持协议 2 的 Linux UE 程序。环境变量 `VISUAL_SIM_UE` 指向可执行文件，`VISUAL_SIM_UE_DATA` 指向本次导出的两厂原生数据根，内有 `fuyang/scene.json` 和 `jiande/scene.json`。每次使用新输出目录。只复查已采集的档案时直接执行最后的 `score`，只用 CPU。

```bash
p=.venv/bin/python
run="$PWD/visual_simulation/local/landmarks-$(date +%Y%m%d-%H%M%S)"
for farm in fuyang jiande; do
    layout="visual_simulation/layouts/$farm.json"
    out="$run/$farm"
    QT_QPA_PLATFORM=offscreen "$p" -m visual_simulation.workbench.projection "$layout" --output "$out/qt"
    "$p" -m visual_simulation.ue.landmarks prepare "$out/qt" "$layout" "$out/probes"
    q="$out/probes"
    env -u DISPLAY -u WAYLAND_DISPLAY "$p" -m visual_simulation.egl --scene "$layout" \
        --camera-rig "$q/camera_rig.json" --sensors all --replay "$q/fixed.jsonl" --output "$q/egl"
    "$p" -m visual_simulation.ue.sensor --farm "$farm" --camera-rig "$q/camera_rig.json" \
        --sensors all --mega 1 --replay "$q/fixed.jsonl" --output "$q/ue"
    "$p" -m visual_simulation.ue.landmarks score "$q" --ue "$q/ue" --egl "$q/egl" \
        --native "$VISUAL_SIM_UE_DATA/$farm/scene.json" --output "$q/score"
done
bash tests/run.sh --tests tests/visual_simulation/test_ue_landmarks.py
```

默认每厂 540 点合为 95 个独立姿态，左右各 70 张，下视 25 张。跨机位瞬移只用于静态标定。不要把这段序列当作可飞路线或用它测动态时延。两组都读取 `fixed.jsonl`、`fixed.bin` 和 `camera_rig.json`。请求只含姿态、物理状态和相机时隙，空载荷表示没有植株形变。参考坐标单独写入 `points.csv`，不传入像素检测器。采集保留完整输出目录。

复测旧网格时，给 `workbench.projection`、`egl` 和 `ue.export` 的多廊命令加相同的 `--mesh-version`，并指向该次烘焙的数据根目录。保持原装配、采集帧和曝光参数不变。新版多廊 UE 在本机采集时写入 `native.json`。评分会核对它与原生场景的摘要。旧记录缺此文件时，`verified_capture` 为假，需要外部交接清单核对。

## 怎么读结果

- `plan.json` 记录工作台表、装配、布局、GLB、回放和独立点表的摘要。`score` 核对两份交付清单、原片、UE 返回码、布局版本及 EGL 使用的 GLB 摘要，同时记录指定原生场景的文件与几何摘要。原生资产本身的完整性按[导出核验](../factory/README.md)检查。
- `score/observations.jsonl` 逐曝光保存原片名、摘要、时隙、检测器直接读数和可复核的边框。只解码 JPEG 或 PNG，不重新压缩。`score/audit.csv` 保留全部 Qt 字段，增加源帧、测量方式、原片读数和各组二维欧氏误差，单位为像素。缺图、不可见或歧义点留空并注明原因。
- `score/summary.json` 按 `kind` 和 `method` 分层统计。每厂直接观测 520 点，另有 20 个架端间接定位。每档独立给出计划数、命中数和缺测数，互差仅在双方均有读数的 `paired` 点上统计。误差分布只含成功测量，零样本写为 `null`。不按误差大小剔除异常点。

## 静态读数的适用条件

1. 120 个标牌共 480 角，覆盖 5 廊的 6 层、两端和两侧。用全厂同一套数字模板对整幅图读号。先把解码灰度图按面积缩小一半，未读出任何编号时再按原分辨率读取。`half_ids` 和 `read_ids` 分别统计首读和复核后的命中。[抓拍读号](../inspection_media/README.md)直接半尺寸解码 JPEG，两种缩小路径存在舍入差别，业务复核请对原始字节调用 `PlateReader.detect`。离线测角共用读号器的三种分割方式，优先在中间亮度层确定白纸边界，减少标题栏连入。按可见白框及印刷版式确定黑边搜索带，再对原片逐条扫描线计算亮度跃变，取绝对值后平均，避免背景明暗相反时抵消。只对水平正视的标牌使用，反光和遮挡仍会带来误差。
2. 5 个 Tag 共 20 角。用项目 AprilTag 36h11 检测器读取印刷框，以 TL、TR、BR、BL 排列，按解码 ID 匹配。编号命中和角点精度分别评价。
3. 10 段线共 20 个端点。机头朝 +X，胶带在图像中纵向延伸。用局部地坪亮度和整幅形态筛出暗色长条，排除检出的 Tag。终止边和起始边按跃变方向区分。重复候选和低对比位置保留缺测。此读数针对标准宽度直线和固定下视高度。
4. 20 个架端位于无纹理的 1.6 m 高立柱面。用[立柱模型](../factory/grow.py)上两处真实可见的 7 × 14 mm 槽孔作量尺。首层架唇 235 mm、层距 500 mm 时，孔心高 1761 和 1525 mm。先在图中找唯一共线孔对，按两孔像素间距插值至 1600 mm，再按标定焦距校正孔面比立柱面后退的 2 mm。检测不到唯一孔对时不回填投影。此项单列为 `slot_interpolation`，不计入直接读数。
