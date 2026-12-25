# UE 双相机离线核验

先保留两档相同源帧号的无叠加原图。文件名中的六位数字是回放 JSONL 的 `frame`，不是磁盘写入顺序。每档单独一个目录。下视用 `down_002623.png`（1920×1200），云台用 `gimbal_002623.png`（1920×1080）。从仓库根目录运行，路径按本机回传位置替换。

```bash
.venv/bin/python -m visual_simulation.ue.optics samples/flight.jsonl native \
    --reconstructed tsr --output optics.json
bash tests/run.sh --tests tests/visual_simulation/test_ue_optics.py
```

默认富阳。建德使用 `--farm jiande` 和对应源状态。单档省略 `--reconstructed`。30 Hz 采集若确实每两个源帧曝光一次，用 `--step 2`。脚本只读源状态和整张原图，无需启动 UE、ROS 或显示服务。

富阳 `demo.jsonl` 的第 192 帧适合查果叶，全部 661 帧都没有完整入镜的地面 Tag。`flight.jsonl` 可选 1513、2623、4235 帧分别查看 Tag 0、2、4。6918–6925 帧连续穿过 Tag 2 上方，适合运动对照。重建档先按源序播放，让时域历史生效，避免把离散跳转当作连续运动。

## 如何解读报告

- [optics.py](optics.py) 的 `_observations` 复用[全帧 36h11 亚像素检测](../field/survey.py)和项目的印刷角点顺序。用 [refresh](../cameras/refresh.yaml) 的内参、零残余畸变、机械安装矩阵及 `configured_tags` 做 OpenCV 迭代 PnP，反算 FCU 位姿。全程无真值初值或检索区域。这是独立离线检查，不评价生产校准调度和融合。
- `_score` 才使用 `pose`、物理 `tags` 和[投影模型](../camera.py)。`full` 为黑框四角都在画幅内的 Tag 次数。检出率按同 ID 命中数除以 `full`，遮挡和漏检都留在分母。局部入镜另计 `partial`。`box_occluded` 来自简化包围盒，不能证明每个像素可见，也不改变任务 7 的导轨净空告警。角点按纸面左上、右上、右下、左下逐一计算像素距离。位姿误差为 FCU 三维位置距离（mm）及两姿态相对旋转角（°）。单个近正视平面标记求解可能有歧义，应同时检查角点和位姿。
- 两档各自统计实际保存的图像。`paired` 按源帧号取交集，单边缺失在 `native_only`、`reconstructed_only` 列出。集合不一致时两档检出率分母可能不同。未保存的曝光和传输延迟应另查采集日志。
- `mae_gray` 表示同帧两档 8 位灰度平均绝对差。`_history` 以原生前帧减当前帧为变化量 D，重建当前帧减原生当前帧为残差 E。两者去全图均值后，`history_fraction` 为 Σ(E×D)/Σ(D²)。理想混合 25% 前帧时得 0.25。结果有符号且不截断，受曝光、边缘重采样和噪声影响，只作为上一帧残影的代理指标。结合 `change_rms_gray` 判断运动强度。配对中断、时间倒退或变化量为零时不估算。没有可用样本的汇总值为 `null`。
