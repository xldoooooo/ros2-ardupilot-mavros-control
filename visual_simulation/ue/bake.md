# 科研原生几何的静态顶点遮蔽

[bake.py](bake.py) 在 Ubuntu 离线追踪原始三角面，给实时材质提供每个静态顶点的线性可见度。它只计算环境遮蔽和条灯直射遮蔽，未求解全局多次反弹，也未调用 Lightmass。动态阴影仍由运行时负责。

## 生成和复核

在仓库根目录执行。CPU 求交使用 [EmbreeX](https://github.com/trimesh/embreex)，近邻查询使用 SciPy。只有离线烘焙需要这两项依赖。用现有仿真环境安装，保留已安装的 NumPy 和 OpenCV。

```bash
p=.venv/bin/python
$p -m pip install --only-binary=:all: embreex==4.4.0.post1 scipy
root="$PWD/visual_simulation/local/ue-farm"
$p -m visual_simulation.ue.export --farm fuyang --output "$root"
$p -m visual_simulation.ue.bake --folder "$root/fuyang" \
    --output "$root/fuyang/static.bin" > "$root/fuyang/bake.json"
bash tests/run.sh --tests tests/visual_simulation/test_ue_bake.py
```

建德换用 `jiande` 并单独生成。切换布局、重新导出模型或改动静态光源后复烘。保留 JSON 返回的 `scene_sha256`、`geometry_sha256` 和结果 `sha256` 以便逐份核验。两地文件即使字节数相同，也不能混用。

UE 启动时加 `-Baked`，[导入代码](StrawberrySim/Plugins/Strawberry/Source/Strawberry/Private/FarmGeometry.cpp) 从所选场地的贴图目录读取 `static.bin`，日志输出 `Baked rigid vertices=632276`。省略 `-Baked` 可在同机位对照。展示模式 `-Sample` 和 `-Detail` 不读取这张表，使用[按灯组线性合成](README.md#画面光照和运动)的 `-Bounce`。

## 数据边界

- [导出器](export.py) 提供 `scene.json` 和 `geometry.bin`。按 `parts` 原顺序遍历，仅在 `body == false` 且 `count == 0` 时消费 `meshes[part.mesh].vertices` 字节。每个实例单独计算，顶点顺序与其源网格相同。无文件头、对齐填充或索引重排。材质读取一字节并除以 255，1 表示无遮挡，不做 sRGB 转换。纹理 UV0 与器官绑定 UV1 保持原值。
- 植株和机体不进入加速结构，也不占输出字节。为防止风扇转动部件留下固定投影，整组风机模型都排除，保留对应全 255 的字节。印刷层同样保持 255 并忽略遮挡，实际支架保留。发光面保留 255，可以遮挡其他光源。
- `_ambient` 在法线半球按余弦分布发射 32 条射线，半径为层距的 45%，按命中距离平方衰减遮挡。起点沿法线外移 0.3 mm，减少自遮挡。
- `_shadows` 从实际向下的发光三角形提取中心和面积，在接收点上方半层处查询最近 16 个中心。光源投影面积、接收面入射角和距离决定权重。遮挡占比按权重求和，并加入弱漫射补光项，避免掠射时过暗。环境遮蔽与直射损失分别占 65% 和 35%，为合成场景的视觉参数。

提高材质贴图分辨率不会增加顶点插值密度。地坪仅有四个顶点，长板和地面上的细小投影需依赖实时阴影。静态烘焙成本与游戏帧率需分开测量。

## 本机复测

开发机 i5-12600KF、Python 3.12、NumPy 1.26.4、SciPy 1.11.4 和 EmbreeX 4.4.0.post1，富阳有 302,826 个静态遮挡三角形、2,740 个向下发光三角形、572,772 个接收顶点。输出 632,276 字节。重复烘焙逐字节一致，总计约 5.13 秒，环境遮蔽 4.09 秒，条灯 0.73 秒，进程峰值约 148 MiB。建德单独生成同等长度文件，哈希不同。

## 多廊原生回放的反射诊断

用[双厂复跑](../multihall.md)的 `$work/layout.json`、原生目录、`$work/record` 和 `$run/camera_rig.json`。以下以建德为例。在新的目录复制场地，避免覆盖已有烘焙或将试验设置带回闭环。需使用包含相应材质和反射支持的本机 Linux UE 包。

```bash
p=.venv/bin/python
probe="$(mktemp -d "$work/lighting-XXXXXX")"
cp -R "$VISUAL_SIM_UE_DATA/jiande" "$probe/jiande"
"$p" -m visual_simulation.ue.bounce --folder "$probe/jiande" \
    --layout "$work/layout.json" --canopy
VISUAL_SIM_UE_DATA="$probe" "$p" -m visual_simulation.ue.sensor \
    --replay "$work/record" --farm jiande --camera-rig "$run/camera_rig.json" \
    --sensors all --mega 2 --bounce --start 3220 --count 17 --output "$probe/lenses"
```

`--start` 和 `--count` 选择源状态。改看其他时段时使用新的输出目录。去掉 `--bounce` 可在同一机位比较原有照明。此选项同时启用反射、床面和地面遮挡，不能用于 SITL、远程端口或观察连接。回放校验 `bounce.json` 的布局、场景、几何和反射面，并记录摘要。UE 日志如提示退回纯直射则报错。无日志的打包版仍需用机位对照确认实际生效。

[回光计算](bounce.py)支持等宽、纵向对齐的直廊与等层距的六层平行架。共享架按物理排计一次，保留十三路灯组。平均冠层近似截获和二次散射，不读取逐株姿态。计算出的反射面适用于排查架底照明，不能替代实测反射率。额外渲染耗时需单列，正式闭环与冻结对照继续使用原配置。
