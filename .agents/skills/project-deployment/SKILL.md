---
name: project-deployment
description: 同步或部署本 ROS 2–ArduPilot 项目的飞机、地面站，核对现场差异、原生构建和运行版本。适用于新机安装、局部升级和部署验收，不用于单纯 Git 推送或本地开发。
---

# 多设备部署

**实机解锁和起飞只能由用户手动操作。** 普通部署不改变导航模式、飞控参数或执行任务。

## 识别目标和差异

- 按项目 AGENTS 选择设备，未指定飞机默认翻新机，不可达询问用户，不自行换机。查 MEMORY 的逐机基线和相关漏项，连接后核对主机、架构、仓库根、分支和所选档案。不同飞机可能共用 uav002，接口版本号相同也可能有不兼容的本地扩展。
- 两端检查暂存、未暂存、未跟踪文件及仅本地提交。稀疏检出和按文件部署另查实际文件。按本次功能追踪接口生产者、消费者和独立 overlay，只纳入相关漏项。
- 按[配置索引](../../../config/README.md)核对本机选择、逐机标定、地图、媒体与上位机配置。受 Git 跟踪的参数也可能有现场修改。涉及校准航线时，对照[航线规则](../../../config/ground/route_profiles/README.md)核实目标机 Tag 表、尺寸和布局。

## 同步与构建

- 公共源码优先走 Git。遇到本地分叉、未提交交付或稀疏副本，先比对提交和文件，保护唯一现场改动，明确要合入的内容。逐文件同步后核对源清单与目标内容。禁止整仓 reset/clean、无差别覆盖或跨机复制 build/install。
- 根据目标机的 ROS、MAVROS、OpenCV 和 overlay 原生构建。沿用现有入口，按变更选读下表。核对安装、启动、启用自启的实际副作用，只按授权处理受影响服务，调试后不默认恢复或开启自启。

| 目标 | 入口与注意事项 |
| --- | --- |
| 机载控制 | [部署指南](../../../src/onboard_control/deploy/ONBOARD_DEPLOYMENT.md)。[构建脚本](../../../src/onboard_control/deploy/build_onboard_control.sh)的 `--verify` 含构建、单测和隔离 smoke。[安装脚本](../../../src/onboard_control/deploy/install_onboard_service.sh)的 `--install-only` 仍执行验证并安装 unit 和 udev 规则。省略该选项还会检查硬件路径和 ROS 包，再执行 `systemctl enable --now`。 |
| 地面站 | [部署指南](../../../docs/ground-station-deployment.md)和[安装脚本](../../../scripts/ground/setup_ground_station.sh)。独立媒体服务、SITL 和规划器分别核对。局部升级无需重装全套。 |
| 独立模块 | [Odin](../../../drivers/odin/README.md)、[extnav](../../../correction_service/extnav_patch/README.md)、[避障桥](../../../src/avoidance_bridge/README.md)、[FPGA](../../../fpga_avoidance/README.md)、[视频](../../../video_service/README.md) |

## 验证与交付

按[部署验证](references/verification.md)分别说明源码同步、产物构建、运行加载和功能验证结果。列明保留的现场差异、待加载项及未验证范围。更新 MEMORY 中目标机基线和其他设备相关漏项。需要报告时按[报告工作流](../project-maintenance/references/report-workflow.md)执行。
