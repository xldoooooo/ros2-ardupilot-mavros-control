# UE 材质扫描样本

仓库只保留导出需要的四张小图。[ambientCG](https://docs.ambientcg.com/license/) 和 [Poly Haven](https://polyhaven.com/license) 的贴图均按 [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) 发布，允许修改和再分发。另有一份用于提取锌晶边界的照片由作者 [Splarka 公开放入公有领域](https://commons.wikimedia.org/wiki/File:Galvanized_surface.jpg)。巡检录像、项目厂房照片、画质参考图和网站预览渲染图均未进入材质。

| 样本 | 原始资料与标称尺寸 | 处理和用途 |
| --- | --- | --- |
| 0–3 | ambientCG [Leaf Set 024](https://ambientcg.com/view?id=LeafSet024)，摄影测量，40 × 40 cm | 选取四片叶的颜色、位移和粗糙度，用不透明度图定位边缘，沿中脉展开，供 8–14 cm 的小叶及萼片使用 |
| 4 | ambientCG [Leaf Set 022](https://ambientcg.com/view?id=LeafSet022)，光度立体，25 × 25 cm | 取一片有黄化和斑点的叶，映射到衰老叶片 |
| 5 | Amal Kumar / Poly Haven [Farm Soil](https://polyhaven.com/a/farm_soil)，2 × 2 m | 从 4K 原图取 640 像素见方的田土，约 31.25 × 31.25 cm，调整明度用作栽培基质 |
| 6 | Rob Tuytel / Poly Haven [Rusty Metal 02](https://polyhaven.com/a/rusty_metal_02)，1 × 1 m | 从 4K 原图取 512 像素见方的氧化细节，约 12.5 × 12.5 cm，根据立柱、折边与螺栓所在位置调节覆盖度 |
| 7 | ambientCG [Ground 048](https://ambientcg.com/view?id=Ground048)，摄影测量，1.4 × 1.4 m | 从 2K 原图取 457 像素见方的棕色土壤，约 31.2 cm，保留细碎的纤维状结构 |
| 8 | eye-candy.xyz / Poly Haven [Wood Chips](https://polyhaven.com/a/wood_chips)，2 × 2 m | 从 4K 原图取 492 像素见方的木屑，约 24 cm。与两种土壤混合，按基质高度减小低处湿润区域的粗糙度 |
| 镀锌板 | Sergej Majboroda 摄影、Jenelle van Heerden 处理 / Poly Haven [Corrugated Iron 02](https://polyhaven.com/a/corrugated_iron_02)，2.7 × 2.7 m | 从 8K 原图取三块约 107 × 133 mm 的区域，逐列去除瓦楞轮廓。将晶花缩至原来的 75%，贴合 80 × 100 mm 的立柱单元。另取 220 × 100 mm 的一块用作喷涂梁 |
| 晶界 | Splarka / Wikimedia Commons [Galvanized surface](https://commons.wikimedia.org/wiki/File:Galvanized_surface.jpg)，900 × 600 像素，原作者标注晶粒约 5 mm | 取无孔区，抑制高光后提取局部晶界，仅调整起伏和粗糙度。照片未给整板尺寸，按局部晶粒约 40 像素估计尺度 |
| 槽壁 | Amal Kumar / Poly Haven [Weathered PVC Tank](https://polyhaven.com/a/weathered_pvc_tank)，约 985.43 × 985.43 mm | 从 2K 原图的两道加强筋之间取两块 499 × 177 像素的样本，保留水流痕、风化细纹和细小起伏 |
| 地坪 | Dimitrios Savva / Poly Haven [Smooth Concrete Floor](https://polyhaven.com/a/smooth_concrete_floor)，2 × 2 m | 将 4K 扫描降采样至 672 像素见方。统计每个采样区内的灰度方差，保留细小颗粒对粗糙度的影响。旋转、平移并交叠相邻图块 |

叶面使用上述植物扫描的细脉和表皮，来源没有标注为草莓。三出叶轮廓、锯齿、下垂和叶柄由几何模型决定。[surface.py](../surface.py) 重新配色，去掉与几何重叠的低频曲率。48–51 格的绿叶从位移图中提取脉间约 2–10 mm 的起伏，再从粗糙度图中定位细脉，降低厚脉的透光量。叶尖和叶基的高度变化逐渐收敛，避免多条纹路挤到同一顶点。

果皮、花、梗、机体材料、LED 和印刷贴纸由程序生成。64 mm 碳纤维单元包括约 2.8 mm 宽的斜纹束，加工金属的纹路沿 120 mm 单元的 U 轴排列。所有线性高度图均在 UE 中按世界位置梯度生成法线。

常规巡检使用 `hall` 图集中每个成熟度 512 × 512 像素的果皮。样板和全厂展示档额外导出 8192 × 4096 的 `berries` 图集，每种成熟度占 4096 × 2048 像素。运行时仅在指定 `-FruitRelief` 或镜头列表包含果实特写时自动加载这组大图和高精度果实。两档的籽窝和瘦果均与 [fruit.py](../fruit.py) 共用坐标。

展示档从原 `slab.jpg` 边缘取得各地的蓝灰色，降低漆面明度，去掉旧图中的灯带亮斑和阴影，保留 2.8 m 间距的 9 mm 分缝以及通道中心两侧 19 cm 处的轮迹。靠近槽沿的局部湿痕降低粗糙度。整张地坪为 12288 × 1344，约每像素 3 mm。标线、纸质标记和科研档地面图均保持原样。

## 导出约定

`hall` 和 `aircraft` 都沿用 8 × 8 排列的 4096² 图集，各格内保留 2.5% 边距。`-fine.png` 存 sRGB 基础色，`-relief.png` 的线性 R 和 G 分别存高度、粗糙度。B 在植物上存透光或散射量，在生长灯面上存透镜覆盖率。下表的坐标指格内未加边距的 UV。

| 图集 | 格名 | 用途 |
| --- | --- | --- |
| hall | `stalk` | U 沿长度、V 绕杆身一周，茸毛共享左上角 (0, 0) 的浅色样本 |
| hall | `ply`、`pallet` | 展示档将原厂房模型闲置的第 18、19 格用于深色长萼片和浅色短萼片。保留扫描叶肉的细小起伏、粗糙度和色差，按萼片宽度重新生成网脉。U 中点是主脉，V 从尖端的 0 过渡至果梗处的 1 |
| hall | `board` | 直径 44 mm 的白色托果管。U 约 333 mm，V 为 138 mm 周长 |
| hall | `grow` | 200 × 22 mm 灯面含 14 颗白色芯片、2 颗粉色芯片，B 仅控制点亮时的发光区，实际照明由 UE 光源生成 |
| hall | `window` | 681 × 819 mm 门上观察窗，保留原门板边界，反射由 UE 计算 |
| hall | `post`、`enamel`、`panel` | 80 × 100 mm 的两种冲孔面和无孔侧面。两排冲孔以 50 mm 为间距，孔位和孔缘磨痕与 [industrial.py](../industrial.py) 中的几何对齐 |
| hall | `shutter` | 220 × 100 mm 的冷灰色喷粉梁 |
| hall | `shell`、`carton5` | 240 × 85 mm 的两种 PVC 槽壁。V 自槽口至底部，供液处水痕较深 |
| hall | `earth`、`wood` | 约 31 cm 的湿润栽培基质和 24 cm 的木屑 |
| hall | `wrap`、`bin` | 32 mm 黄褐纤维和 12 mm 灰褐珍珠岩单元，由程序生成 |
| hall | `carton4` 至 `carton7` | 分别用于孔壁氧化、槽壁水痕、折边磨损和局部掉漆 |
| aircraft | `label`、`gate` | 38 × 12.5 mm 模拟序列号、46 × 18 mm 无品牌电池标记 |
| berries | 原格号 52、53、54、24 | 依次映射到 2 × 2 图集的成熟、转色、青果、白果。运动绑定沿用 UV1 |

## 复核和重新取样

[color.jpg](color.jpg) 由九幅 512 × 512 的 sRGB 样本纵向排列。[physical.png](physical.png) 左半存线性位移，右半存粗糙度，样本顺序相同。[equipment.png](equipment.png) 的 RGB 依次存放位移、粗糙度和灰度相对 128 的偏差，上半区按行排列三个镀锌单元和一块喷粉梁，下半区为上下两条 PVC 样本。[epoxy.png](epoxy.png) 的 RGB 分别存放地坪灰度、粗糙度、位移。

[pack.py](pack.py) 只在更改扫描样本时需要，正常导出和运行不访问网络。将下列原始文件按链接原名置于同一目录，核对 SHA-256 后，从项目根目录运行 `.venv/bin/python visual_simulation/ue/scans/pack.py 原件目录 空输出目录` 即可复核。上游改包后应先比对版本、尺寸和许可，再调整取样坐标。

| 首次核对的原始文件 | SHA-256 |
| --- | --- |
| [LeafSet022_2K-JPG.zip](https://ambientcg.com/get?file=LeafSet022_2K-JPG.zip) | `2af6b5d525c16b32dd8574ae07f37a78a42b198327500777a6512e041644f9c7` |
| [LeafSet024_2K-JPG.zip](https://ambientcg.com/get?file=LeafSet024_2K-JPG.zip) | `5e750c97b02717b94284128704039563acdd40e3b01a2b4a852c08eff61f5621` |
| [rusty_metal_02_diff_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/rusty_metal_02/rusty_metal_02_diff_4k.jpg) | `0110d6bf4a7a233968047cccf7bb366927278f625de6299821f6b4a9cb441d75` |
| [rusty_metal_02_rough_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/rusty_metal_02/rusty_metal_02_rough_4k.jpg) | `8a8f90dcedf66ddbdf9365c1baa01e3a67811ae796833aeff93e5f0fb744ea2e` |
| [rusty_metal_02_disp_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/rusty_metal_02/rusty_metal_02_disp_4k.jpg) | `0b51bd54f16c6d8797ed619dc2a086f6df386d6d45a34a9269214601a6152f5a` |
| [farm_soil_diff_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/farm_soil/farm_soil_diff_4k.jpg) | `0f6e1bfcacc7601580fe878eb98fb7c0b21974d9f640cc5dfb37d6b8eefc8ff2` |
| [farm_soil_rough_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/farm_soil/farm_soil_rough_4k.jpg) | `a769344d3b65c0c7b9673f79f44f5e881ca886c2e411520313211b53beacbee4` |
| [farm_soil_disp_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/farm_soil/farm_soil_disp_4k.jpg) | `b7fdfb412e529e36b346893b0bc16d44c230093793895f7ed378d8695dd67b34` |
| [Ground048_2K-JPG.zip](https://ambientcg.com/get?file=Ground048_2K-JPG.zip) | `8219d18b030f1b930002b35e719432997ac6356f7e100d9d5c3474d3a2965272` |
| [Galvanized_surface.jpg](https://upload.wikimedia.org/wikipedia/commons/0/03/Galvanized_surface.jpg) | `2df38309572f96ce1a2c772c3d542935d43bf3d44e1994316858b8f17e6f42bf` |
| [corrugated_iron_02_diff_8k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/8k/corrugated_iron_02/corrugated_iron_02_diff_8k.jpg) | `c2cbed1e844bc422b71a91954124016af743cfc427c116c25aa2c6c1ee3ac2d4` |
| [corrugated_iron_02_rough_8k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/8k/corrugated_iron_02/corrugated_iron_02_rough_8k.jpg) | `7619bcca1b8bc542fd4095b2c5dd8c0b3934035388aaab78573e88b87289e53d` |
| [corrugated_iron_02_disp_8k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/8k/corrugated_iron_02/corrugated_iron_02_disp_8k.jpg) | `2356f8f11807f9ffb7b2aaa6e4e9f1c37c6b90c1761419174207801ad731c04b` |
| [weathered_pvc_tank_diff_2k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/weathered_pvc_tank/weathered_pvc_tank_diff_2k.jpg) | `061fbffe353a58feb4a14f5bd838367ec414d2ee3105da9be68b8d65985bb940` |
| [weathered_pvc_tank_rough_2k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/weathered_pvc_tank/weathered_pvc_tank_rough_2k.jpg) | `047e1f6481f0b9f183b83185facf78289143c7e8a853eacce8d5d8c65b7325e3` |
| [weathered_pvc_tank_disp_2k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/2k/weathered_pvc_tank/weathered_pvc_tank_disp_2k.jpg) | `c56dcc63a405487e67072da0fd182464683a4aaff7a9e68eec25eef9fd364943` |
| [wood_chips_diff_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/wood_chips/wood_chips_diff_4k.jpg) | `6835128a639127995358ec63a7dd8f227e7980fa4ea0d832e7b30c5263df89bb` |
| [wood_chips_rough_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/wood_chips/wood_chips_rough_4k.jpg) | `beb944b8c49ad6c14dfd40e8554007abfb5ab0b79f7c9b7f263c6e5bcb43877c` |
| [wood_chips_disp_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/wood_chips/wood_chips_disp_4k.jpg) | `a8486b9fd0fb59b26764244307b5a67516dc7c1328f34ca67c7a91a8348ccf74` |
| [smooth_concrete_floor_diff_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/smooth_concrete_floor/smooth_concrete_floor_diff_4k.jpg) | `bb93c409d7908ee0bf4e97f6d02a028ffa4b06d3345138ebc38e4c7d38591ff1` |
| [smooth_concrete_floor_rough_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/smooth_concrete_floor/smooth_concrete_floor_rough_4k.jpg) | `17aff6ecc395cde218d21730c6225f121816c80ee571b76a8167909c4096a0b6` |
| [smooth_concrete_floor_disp_4k.jpg](https://dl.polyhaven.org/file/ph-assets/Textures/jpg/4k/smooth_concrete_floor/smooth_concrete_floor_disp_4k.jpg) | `8ab4c9c1c56454933091631729442dd27c32d012fa8c97a7bf97fa53fceda0d7` |
