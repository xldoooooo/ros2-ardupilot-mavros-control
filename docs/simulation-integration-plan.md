# 巡检仿真平台整合计划（历史对照）

**后续开发统一按[地面站与仿真系统合并方案及开发计划](simulation-unification.md)执行。** 新版[第一阶段](simulation-unification.md#开发计划)在原地面站接入隔离 SITL，交付无图定时校准和上位机样例巡检。[删除清单](simulation-unification.md#冗余删除与回滚)规定旧链退出条件。

旧计划以富阳十点视觉闭环、科研回环巡检和保真度验证为目标。下表保留[历史验收报告](../visual_simulation/phase2-results.md#对照实施计划)使用的原编号，仅供追溯。旧阶段与新计划同号时含义不同，历史结果不能直接算作合并验收。

| 旧编号 | 保留的验收依据 | 复核入口 |
| --- | --- | --- |
| P0～P2 | 固定输入和环境，单一控制方，观察端重开不改变飞行。草稿、执行副本、场景真值和算法配置分开 | [基线](../visual_simulation/baseline.md)、[手动会话](../visual_simulation/station.md)、[工作台](../visual_simulation/workbench/README.md) |
| P3～P4 | 十点任务验证 Tag 0、2、4 三次真实融合。共享下视按同一曝光核对寻码、巡线和录像，错时与丢帧单列 | [闭环实验](../visual_simulation/integration.md)、[共享下视](../visual_simulation/shared.md)、[时空约定](../visual_simulation/contract.md) |
| P5 | 本机回环 02/03、抓拍与媒体交付，分开判定业务终态、实际落地及目标入镜。外部上位机互通另验 | [媒体验证](../visual_simulation/inspection_media/README.md)、[协议](websocket/上位机-WebSocket%20对接.md) |
| P6～P8 | 独立复核真实机体扫掠净空、实测航次对照、证据完整性和批次续跑。保留动态横穿与曝光错时反例 | [问题与复测](../visual_simulation/phase2-results.md#可独立复核的问题)、[保真度](../visual_simulation/fidelity.md)、[批次与证据](../visual_simulation/integration.md#批次与证据) |

需要核对原始提案时，可在仓库根目录运行 `git show 33238aa8:docs/simulation-integration-plan.md`。
