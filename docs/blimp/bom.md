# 巡检艇物料清单

[调研结论](README.md) · [三球实验](phase-1.md) · [实测记录](test-sheet.md)

预算上限 **1000 元**，仅计飞艇新增开支。沿用 2026-12-23 调研时的公开参考价和暂估价，尚未下单。商品索引可能需要转到淘宝或京东选择规格，库存、运费和优惠以结算页为准。实验室已有螺丝、线材、焊接工具、打印机、通用耗材和充电器按 0 元计。装机件即使免费也要称重。

## 第一阶段采购顺序

| 批次 | 买什么 | 本批预算 | 累计 |
| --- | --- | ---: | ---: |
| A，先买球 | [闪亮 18 寸乳胶球](https://www.yiwugo.com/product/detail/924027329.html?loc=17) 10 个，1.20 元/个。用空气试装 3 个，另取 3 个称重充氦，余 4 个备用 | 12.00 | 12.00 |
| B，空气试装合格后 | [球用氦气询价](https://www.zxryqiti.com/9.html)，气体和配送暂估。实验室有合规气源时只计增量费用 | 130.00 | **142.00** |
| C，静态实验通过后 | 轻质碳杆暂留 20 元。若已有合适轻杆可跳过 | 20.00 | 162.00 |
| D，动力台架 | 下表的电机桨组 8 套和驱动板 3 块，假设实验室可借限流电源、控制器和测量仪表 | 51.58 | **213.58** |
| E，验证后补齐 | 两块相机板、姿态和定高模块、电池 4 块、配套插头 | 346.10 | **559.68** |

首轮只需 A、B。若只借到秤和手机，仍可完成配平、保气和被动下沉实验。自购专用工具、额外用气和未含的运费另计。若已有电源不适合驱动测试，先停在 C。

三球直径 40 cm 理论共需常压气体约 101 L。首次建议确认可释放量至少约 130 L，留出充装和微调余量。两套完整充填另按约 250～300 L 询价。**130 元是预算，130 L 是气量**，没有确认两者对应。要求商家说明氦含量、常压可释放量和配套充气嘴。钢瓶水容积、标注的可充球数均不能直接作为气量。

低价球的实际单重未知。[另一家 18 寸商品](https://en.yiwugo.com/product/detail/938192629.html)标称约 8 g、充盈直径约 45 cm，只作为计算参考。选同批次、单层、无额外装饰的圆球。备选 [Tuftex T17 17 寸](https://tao.hooos.com/goods_AjGJ9vOTzt4Xk3PpmrcmX9Cvtn-RWRNNzuVVg502RdiO.html)索引价约 4.50 元/个，先核实计价单位。

## 完整吊舱的重量和采购价

下表含上面的 C、D、E，**不要再次相加**。采购 8 套电机桨组只装 6 套，4 块电池轮换使用。无厂商重量的项目均为设计额度。

| 器件及购买入口 | 采购量 × 参考单价（元） | 小计（元） | 装机质量（g） | 依据和检查项 |
| --- | ---: | ---: | ---: | --- |
| [TaoTimeClub 716 + 46 mm AB 桨](https://item.jd.com/10023957283433.html) | 8 × 3.86 | 30.88 | 18.6 | [京东规格](https://dir.jd.com/guide/jd-geo-guide-kong-xin-bei-dian-ji-v1)每套 1 电机、1 对桨，轴径 0.8 mm。每台暂计 2.8 g，装一片桨 0.3 g |
| [Seeed XIAO ESP32-S3 Sense 113991115](https://www.element14.cn/en-CN/seeed-studio/113991115/development-board-32bit-xtensa/dp/4200197) | 2 × 114.85 | 229.70 | 12.0 | 下视控制和侧视巡检各一套，含相机、天线。核实摄像头版本和含税到手价 |
| [双路 DRV8833](https://www.taouq.com/id-k6j0KVzhYtaYrVd4Q6sGg6TPtJ-mOZQQNu7490dOewu0/) | 3 × 6.90 | 20.70 | 4.5 | 每块两路，核对芯片封装、板级散热和启动电流 |
| [GY-521 / MPU6050](https://www.spotpear.cn/index.php/index/product/detail/id/839.html) | 1 × 9.90 | 9.90 | 1.5 | 测角速度和倾角，核对坐标轴 |
| [CJMCU-531 / VL53L1X](https://tao.hooos.com/goods_D0ZpkBQCDt5Q7RYoZauQq3ijtn-bWZ332uB8GwYJwJcZ.html) | 1 × 16.50 | 16.50 | 1.5 | 下视定高，测试黑线、裸地和棚内日照 |
| [BETAFPV BT2.0 450 mAh 1S 30C 四块装](https://www.taouq.com/id-djy3YD6yUZt3vZO5O5ktjD7Het3-yz622osmyrqP770Uy/) | 1 × 80 | 80.00 | 12.7 | [厂家单块重量](https://betafpv.com/products/bt2-0-450mah-1s-30c-battery-4pcs)，含接头 |
| [1～1.5 mm 碳杆](https://s.taobao.com/search?q=1.5mm碳纤维实心杆航模)、吊舱、电机座、桨罩 | 暂估 | 20.00 | 11.0 | 尽量只打印连接件和护圈，装好实称 |
| [BT2.0 机身端插头](https://s.taobao.com/search?q=BT2.0机身端插头)、线材、滤波件 | 暂估 | 10.00 | 5.0 | 利用现有线材，核对正负极 |
| 通用固定件及配平 | 实验室 | 0.00 | 3.0 | 三球专用连接带在空艇提力中另扣 |
| **总计** | | **417.68** | **69.8** | 不含气囊、气体和三球专用绑带 |

### 采购前需要核对

- [同尺寸电机](https://www.bitcraze.io/documentation/hardware/motor_7mm/motor_7mm-datasheet.pdf)为 2.7 g，[相近桨叶](https://www.bitcraze.io/documentation/hardware/propellers_47_17_green/propellers_47_17_green-datasheet.pdf)为 0.3 g。对照件和采购件不同，716 只说明尺寸，不能确定绕组、额定电压和推力。先看所购件标称值，再测。按 [TI DRV8833 规格](https://www.ti.com/product/DRV8833)，PW 封装每桥 0.5 A RMS，PWP/RTY 为 1.5 A RMS，峰值不能用作连续额定值。
- [Seeed 相机应用](https://wiki.seeedstudio.com/xiao_esp32s3_getting_started/)在 3.8 V 电池下单板平均约 155 mA、抓拍峰值约 366 mA。核对[电池端允许输入](https://files.seeedstudio.com/wiki/XIAO/Seeed_Studio_XIAO_ESP32-S3_Series_Datasheet-26.11.3.pdf#page=43)。直连 BAT 时上限 4.2 V，实验室充电器需支持 1S、4.20 V 终止及匹配接口，接线前测电压。禁止将 4.35 V 满电直接接至 BAT。未确认供电路径前不要同时接两板 USB 和共用电池。
- [LAVA II 580 / 680 mAh](https://betafpv.com/products/lava-ii-1s-battery)厂商重量 14.1 / 16.2 g。先在 450 mAh 的基础上分别加 1.4 / 3.5 g 假载复测，价格未计入首批。

## 单囊备选和总预算

假设吊舱物料 417.68 元、首批气体 130 元。以下各路线独立计算，试完三球再追加单囊时保留已经花掉的球款和补气费。

| 气囊 | 整批器材预计（元） | 采购判断 |
| --- | ---: | --- |
| 18 寸乳胶球 10 个，装 3 个 | 559.68 | 优先验证，剩余 440.32 元可用于复验、气囊和补气 |
| [Cattex GL500 国内印花款](https://tao.hooos.com/goods_235pWemsotgVrYaKmQfaaKuDtD-4RDrrQF8xVKK5yJIOz.html)，按 85 元一只 | 632.68 | [GPF/8 素色原厂参数](https://www.cattex.com/en-gb/67-banner-balloon.html)为 170 × 30 cm、120 L、40 g，18 ℃ 室内浮空约 2 天。[印花参考](https://balloons-united.com/en/product/cattex-zeppelinballon-67inch-170cm-gl500-party/)约 43 g。按含夹具共 45 g，120 L 可提 69 g，110 L 仅 59.5 g。核实国内实物，尤其是实际充盈量和保气 |
| 130 × 40 cm 定制复合膜，暂留 180 元 | 727.68 | 预算允许提高到 350～400 元，整批相应为 897.68～947.68 元。厂家尚未确认单件、重量、报价 |
| [1.38 m 基洛夫](https://item.jd.com/10224394997109.html) / [华云小飞艇](https://item.jd.com/10194899839015.html) | 待询 | 先问能否单卖气囊、充气横径和拆掉原装动力后的净提力。整机额外载重无法代替裸囊数据 |

可向[昆山公允](https://www.foilballoon.cn/contact/)询现有模具，向[无锡太平洋](https://cn.pacificpack.cn/product/industry-packaging/balloon-film.html)询可热封膜。目标椭球表面积约 1.33 m²，成品复合膜 22 g/m² 时膜重约 29.3 g，封边、阀和补强只余约 5.7 g。[10 μm BOPA](https://www.changsufilm.com/product-10-microns-ultra-thin-bopa-film-for-balloons.html)是基膜，需核对最终复合克重。

**可复制的询价内容**

> 想先买 1 只温室巡检用氦气囊，优先现货或已有模具，无印刷、无尾翼、可补气。充气后目标长 130 cm、宽高各 40 cm，含封边最大宽 42 cm，空囊含阀和补强希望 ≤35 g。请提供充气后长宽高、空囊称重照片、充氦后实际能提起的外物重量（目标至少 68 g）及 24 小时后复测值，注明氦气纯度。请分别报单件含运价、开模费、起订量和交期。暂无实测的项目请注明。
