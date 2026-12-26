# 整厂作物网格

在仓库根目录使用安装了 [requirements-art.txt](requirements-art.txt) 的 Python 环境。下例生成一簇草莓，输出四级三角面数、根数与单面叶面积（m²）。

```powershell
$py = 'F:\UE\Workspace\Env9\Scripts\python.exe'
@'
from visual_simulation.ue.crops import crop_patch
levels, meta = crop_patch('strawberry', density=0.65, seed=3)
print([i.size // 3 for v, i in levels], len(meta['plants']), meta['leaf_area_m2'])
'@ | & $py -B -
& $py -B -m pytest -q -p no:cacheprovider tests/visual_simulation/test_ue_crops.py
```

## 布置

[crops.py](crops.py) 为每个单面半米槽段生成局部网格。坐标沿用 ENU 米制，X 原点居中，Y 从廊边向架内，Z 以槽唇为零，基质顶面为 −6 mm。默认深 0.35 m，最大向通道外伸 55 mm。植物叶缘允许跨相邻拼缝。安装另一面时绕 Z 轴转半圈。

| 键 | 默认间距 | 根数及布置 |
| --- | --- | --- |
| strawberry | 0.20 m | 偶数种子 2 株、奇数 3 株，拼接交替奇偶以保持 5 株/m |
| lettuce | 0.25 m | 两株叶用生菜，叶丛由外层下垂叶过渡到内层卷叶 |
| tomato | 0.25 m | 两株番茄苗，各占九穴盘中央孔，空孔只画基质 |

作物场景参考公开的[草莓](https://4d-bios.com/solutions/strawberry-plant-factory)、[叶菜](https://4d-bios.com/solutions/leafy-greens-plant-factory)和[育苗](https://4d-bios.com/solutions/nursery-plant-factory)案例。尺寸、颜色、叶序和孔盘属于本项目的建模参数。

密度 `density` 取 0 到 1。同一种子的根、花、果和器官编号固定。稀疏草莓保留贴近槽边的外叶，长势增至 0.5 后保留已展开的三出叶，并在同一组叶柄关节上增加新叶。整厂库预烘焙 0、0.5、1 三档，每档有六种半米簇和三种单株。自定义株距时用单株对齐根位。种植密度和茂盛度分别控制株数与冠形。几何变化不修改物理时钟。

## 渲染和绑定

四档依次为近、中、远、极远。顶点每行 14 个 float32，依次存位置、法线、UV、局部关节号、权重、扭转臂和材质号。索引为 uint32 三角形列表。近中档封闭叶缘，叶背采用反向法线及材质号 13，正面与叶缘用 3，果实用 4。远两档简化为单层叶片。整厂草莓叶片沿弯曲主脉展开，起伏的叶面、圆齿和近景背脉使用网格描述。叶缘厚 0.16 mm，中脉最厚处 0.256 mm。截面方向随整片叶的压缩变换，避免窄槽里叶柄端的侧面翻折。传 `detailed_edges=False` 可对照较粗的近中档叶缘并去掉近档背脉，远两档维持不变。低垂肩部在中档保留中脉与左右各两个采样点。叶缘齿错开，叶肩沿四张叶片纹理的主要脉槽起伏。修改叶纹图集时需同步核对 `crops.py` 的 `_RIBS` 控制点。果皮用原图集，省略逐粒瘦果网格。原六米样板保留微距生成方式。

`meta['joints']` 给出局部关节类型、根和末端，扭转臂为单位轴与相对根位置的叉积。`flowers` 的中心在花蕊表面，法线、关节号、权重和扭转臂供停靠点随花移动。同一果串上的伴花另列于 `decorative_flowers`，共用果梗关节，不新增蜂的停靠目标。花托与枝条分叉端采用实际连接面。场景实例负责把局部编号映射到仿真状态，托盘顶点权重为零。

草莓先生成花果串，再用 Embree 检查各细节级的叶片边线，绕叶柄择取与花果干涉较少的姿态。该检查只覆盖单簇静态姿态。细果梗、跨段叶片及动态摆动仍可能穿插。装配时还需核对槽边、灯具、立柱和管线间隙。

整厂富阳纯草莓展示按四张固有色样本分别调整叶片反射率，并将较浅的第 50 格图块透射增益乘以 0.88。可用 `-LeafPaleScatter=1` 单独还原透射，或用 `-LeafPalette=0` 同时还原两项。两者仅在对应展示材质中使用。每米株数、灯功率、科学相机的标定和原生数据均不变。
