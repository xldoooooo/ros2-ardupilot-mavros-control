# 双厂巡检布局 L1

UE 交换文件是 UTF-8 JSON，Qt 和批处理也接受等价 YAML。入口为 [layout.py](../layout.py) 和 [scene.py](../scene.py)。旧版 [富阳](../scenes/strawberry_fuyang.yaml)、[建德](../scenes/strawberry_jiande.yaml) 仍按原 32 m 单廊载入。新布局不沿用旧十点航线或旧器官编号。

## 选图与新增模板

工作台、ground_station 的内置多廊菜单和 Windows 打包均读 [catalog.yaml](catalog.yaml)。菜单从 L1 读取实际修订号。建德 04 的默认项是 [r2](jiande-04.json)，[r1](jiande.json) 仅作对照。Windows 旧菜单保留文件名 `data/layouts/jiande.json`，打包时按清单映射到 `jiande-04.json`，核对布局 ID、修订及完整工程摘要。旧单廊仍走场景 YAML，UE 六米样板仍走独立样板入口。

临时方案只需一份 L1。在工作台选择「打开布局或草稿」，ground_station 选择「导入布局」。UE 可在本地编辑器载入同一 JSON，或用 `Explore.cmd -LayoutFile=<绝对路径>` 预选布局后从菜单启动。自定义布局没有同源器官表和记录时只可做静态探索。要加到常用模板，保存为本目录的 `basil.json`，再向清单添加一行。

```yaml
- {source: basil, title: 罗勒, publish: new-basil}
```

`source` 是本目录内的 JSON 文件名，不写扩展名。省略 `publish` 就只供工程菜单使用。声明 `publish` 时打包模板名为 `data/layouts/new-basil.json`，可用上述命令预选。需要打包对应回放时另声明 `fields: [new-basil]`，按[场地包说明](../ue/full-site.md#windows-场地包与分卷回放)准备具名目录。HZ 自有模板可以只写发布名及配套目录，由构建目录提供原文件。各名称仅限小写字母、数字、短横线和下划线，首字符为字母或数字。

## 复跑

在仓库根目录执行。布局校验、重读与锚点输出只依赖 Python、NumPy 和 PyYAML。第二步生成任务及标牌，用实际 04 标定检查目标投影，并检查起降、寻码、换层与转廊航段的五球扫掠净空。两步均不启动飞行。

```bash
p=.venv/bin/python
d=visual_simulation/local/layout-check
src=visual_simulation/layouts/two.json
"$p" -m visual_simulation.layout "$src" --output "$d/copy.json" --anchors "$d/anchors.json"
"$p" -m visual_simulation.inspection_plan "$d/copy.json" --output "$d/plan.json"
"$p" -m visual_simulation workbench --scene "$d/copy.json"
```

- [富阳](fuyang.json) 架长 30 m，5 道各宽 1.00 m。[建德](jiande-04.json) 架长 40 m，5 道各宽 0.90 m。单遍中心线分别为 150 m、200 m。每廊换层往返、联络、校准和返程计入实际航程。
- [建德 04 修订 2](jiande-04.json) 保留修订 1 的架宽、植物、标记、检查站和通行顺序。廊内机头固定朝东，向西倒飞时左云台仍朝北，右云台仍朝南。入口校准按进场方向执行。切换修订须重生成计划并按布局摘要核对原生数据，旧记录继续用原修订。
- [两廊](two.json)、[三廊](three.json)、[生菜](lettuce.json) 为 3 跨 × 2 m 的短布局。可用 `"$p" -m visual_simulation.layout --farm jiande --aisles 3 --bays 4 --species tomato --output "$d/new.json"` 创建副本。尺寸和廊数来自任务估算及旧模型初值，端部为推定值，模板的 `sources.measured` 为空。
- [反向生菜](pair-reverse-lettuce.json) 和 [东端封闭](pair-closed.json) 均为富阳两廊两跨，仅巡检第 2 层。前者机头反向，经东端换廊，后者沿草莓架折回西端换廊。两者各有 4 个检查点、8 个拍摄目标。
- 用 [错版样例](wrong-version.json) 替换 `$src` 应拒绝并指明 `schema_version`。草稿可用 `save_layout(layout, path, draft=True)` 另存。编辑器以 `load_layout(path, draft=True)` 读回，修复后去除 `draft` 并重新校验。草稿不能派发。

## 交换字段

世界坐标为 ENU，距离用米。米制坐标只在 UE 边界变换一次。数组顺序保留，标识符在同类中唯一。

| 字段 | 约定 |
| --- | --- |
| 身份 | `schema_version=1`、`generator_version="farm-layout-v1"`、`farm` 取 `fuyang` 或 `jiande`、字符串 `layout_id`、正整数 `revision`、非负整数 `seed`、`units="m"`、`origin=[0,0,0]`。改已有方案应递增修订号 |
| `hall`、`pad` | `west_x_m/east_x_m/south_y_m/north_y_m` 是不可穿越的外墙内表面，`height_m` 为净高。起降区圆心 `x,y` 和半径 `radius_m` 须容纳位于世界原点的整机。默认两端各留 4 m，西侧横移通道位于起降区一侧 |
| `racks[]` | 行 ID 为字符串。`x,y` 是架排西端中心，仅支持沿 +X 的平行等长架排，`yaw_deg=0`。总长为 `bays × bay_length_m`，架深 `depth_m`，从 1 起的第 i 层槽唇高为 `first_lip_m + (i−1) × pitch_m`，共 `levels` 层。改一排可同时影响两侧走廊 |
| `aisles[]` | 字符串 `id`、相邻 `south_rack/north_rack`。N 道共用 N+1 排。净宽由两架相向边缘坐标相减得到，中心为两边均值。首版起降区和入口码在西侧，`west_open=true`。`east_open=false` 时架端外 1.5 m 设置封板，须经原廊折返。开放的东端若供转廊使用，下一廊需另有东端码 |
| `crop`、`racks[].crop` | `species` 支持 `strawberry`、`lettuce`、`basil`、`tomato` 幼苗。`height_m` 为槽唇以上高度，最多为层距减 0.16 m。`plants_per_m` 为每米 1 到 20 株，`encroachment_m` 为向廊内外伸的最小、最大值。架排可覆盖任意部分作物字段。非草莓材质与动力学尚未标定 |
| `lights`、`rails` | 控制实际灯架和导轨几何。仅供观察的 `presentation` 对象可保存密度、蜂、花瓣等选项，不影响科研输入 |
| `lines[]` | 字符串 `id`、`aisle_id`，`start/end` 两个 XY 点或 `points` 折线。`width` 默认 0.015 m，`offset` 和 `bend` 沿有向线左侧为正，`color` 为 BGR 三分量 0 至 255。地面层另可放 `occluders[].points` 多边形 |
| `tags[]`、`configured_tags[]` | 地面中心 `x,y`，`z=0`，`size` 是编码黑框边长，`family` 默认 `tag36h11`，该族整数 ID 为 0 到 586。图案上方 `yaw_deg=0` 朝 +X，90° 朝 +Y。每廊按 `aisle_id` 关联入口码。省略 `configured_tags` 表示随实物更新，显式数组表示独立校准表，允许坐标不同 |
| `route` | `version=1`，按 `aisle_ids` 访问每廊一次，`levels` 省略时使用全部层位。`direction` 取 `forward`（机头随通行方向）、`reverse`（机头反向）或 `fixed_east`（廊内机头固定朝 ENU +X，向西时倒飞）。`calibration` 取 `continue/first`。可从计划导入完整 `waypoints`，只改 `x,y,z,yaw_deg`，保留顺序、身份、检查点和校准引用 |
| `targets[]` | 可选。用正整数 `id` 覆盖生成标牌的 `center=[x,y,z]` 或 `size=[长,厚,高]`。默认每层首末跨中心各有一对标牌，单跨只设一对。每个拍摄事件对应两块 45 × 6 × 45 mm 的标牌。生成后的 `face=north/south` 按架排位于走廊的哪一侧定义，`normal_y` 指向廊内，机体转向后重新选择相机 |

实物线、码、配置表和地面多边形可用 `anchor="world"`（默认）保持绝对坐标，也可将 `anchor` 设成架排或走廊 ID，按西端中心的局部偏移存储。现场布设、配置表和外观损伤彼此独立。物理标签保留原 `occlusion` 比例。线和码都可加 `"defects": [{"kind":"wear","rect":[0.1,0.2,0.6,0.8],"strength":0.4,"seed":9}]`。类型为 `dust`、`occlusion` 或 `wear`。矩形每轴归一化到 0 至 1，线按起点至终点、左至右，码按黑框左至右、上至下。作用范围及实现见 [defects.py](../defects.py)。

## 复核与冻结

`anchors.json` 给出架排首尾、各层槽唇、走廊中心、线段世界坐标和 Tag 官方左上、右上、右下、左下角。布局宽度初筛以原桨毂偏置和半径计算，每侧需留出 `hypot(0.16,0.16) + 0.14` m 及该廊最大冠层外伸。正式派发另用 [inspection_plan.py](../inspection_plan.py) 核对标牌、绑定、视场与整条计划。实飞和闭环运行结果均不能由静态预检推断。

[load_scene](../scene.py) 进入布局时展开 `world.layout`、`world.boxes`、`world.targets`、`inspection_plan` 和地面层。编辑器的世界坐标改动由 `scene_layout` 反算到原锚点，`save_scene` 只保存可移植输入。两端传送布局文件及摘要，生成资产由 [multihall.py](../factory/multihall.py) 在本机生成。

独立的 L1 文件按当前网格版本展开。复跑历史航次时将 `scene.yaml` 与同目录的 `manifest.json` 一起保留。加载器核对布局摘要并沿用当时的网格版本。Qt 启动实验时把已预检场景直接交给子进程。要编辑下一次运行的布局，请在原航次外另存一份。

`layout_hash` 是去除顶层 `sources`、`presentation` 后的 UTF-8 JSON SHA-256。键排序、整数值统一成整数、数组顺序不变、无额外空白。另记录 `binding_hash`（结构与植株）、`appearance_hash`（印刷层）、`sensor_hash`（场地科研输入）和 `route_hash`（任务依赖）。Qt 布局对话框仅改展示选项或来源说明时保留原修订。改磨损后重建印刷层并重新评分。移动架排后复核锚点、净空、视场和航线。完整运行还要核对相机 `rig_hash`、生成任务 `plan_hash` 和原生资产清单。每次运行冻结独立快照，编辑后的布局重新生成相关数据。
