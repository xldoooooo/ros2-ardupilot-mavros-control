# ground_station 地面站组件样板

在仓库根目录运行以下命令。样板只创建 Qt 控件和本地示例日志，不读取连接偏好，不启动 ROS、相机、上位机或飞行服务。

```bash
.venv/bin/python -m ground_station_core.qt_ui.style_gallery
```

[样板代码](../ground_station_core/qt_ui/style_gallery.py)与主窗共用[主题](../ground_station_core/qt_ui/theme.py)及[通用控件](../ground_station_core/qt_ui/widgets.py)。可用鼠标悬停、按下、切换选项，用 Tab 查看焦点，用「锁定输入」检查禁用状态。点示例按钮后，底部可试选中整行、拖选、按级别与来源筛选、暂停跟随和复制原文。

## 复用规则

| 场景 | 样式和约束 |
| --- | --- |
| 基础 | 应用创建后调用 `apply_theme(app)` 一次。内嵌页继承主窗主题，保留独立入口时按本进程版本选择主题。 |
| 字体 | 正文 13、标题 14 个逻辑像素，优先 Noto Sans CJK SC。实际位姿用等宽数字。窄屏先压缩低频内容，保留完整坐标和单位。 |
| 尺寸 | 常规控件外高用 `CONTROL_HEIGHT`，默认 28。QSS 内容高度为 `FIELD_HEIGHT`，上下边框各 1。尺寸均为 Qt 逻辑像素。 |
| 飞行动作 | 起飞、制动并悬停、降落设置 `flightAction`，窄屏高 40。操作区宽度达到 1210 时，`OperationsPanel._arrange_flight_actions` 让按钮占用动态条和遥测行右侧，高度可达 84，详情入口移到遥测旁。按钮位置只随窗口尺寸变化。Z 输入框保留单位和坐标系提示。 |
| 圆角 | 窗口、弹窗和手动操纵区用 `WINDOW_RADIUS`（4），卡片、按钮、输入框和状态条用 `CONTROL_RADIUS`（3），表格外框和内嵌标签用 `SMALL_RADIUS`（2）。手绘轮廓、阴影与对应控件共用半径。 |
| 环境 | `ENVIRONMENT_THEMES` 按会话区分未连接（灰）、SITL 仿真（蓝）、实机（橙）。环境色限顶部导航栏，涵盖菜单标题、环境标签、页签和最小化/最大化按钮。悬停用浅色，按下和选中用实色，退出和关闭保留危险色。工作区和日志使用统一底色。预览的 REAL / SIMULATION 水印为灰色，未连接时隐藏。 |
| 分区 | `Card` 提供标题、帮助和内容区。`ActivityBanner.set_status` 更新全局状态与目标，`set_message` 显示短时反馈，保护原因始终保留。较长的单行动态内容用 `ElidedLabel` 并保留完整提示。 |
| 航点 | `RouteWorkspace.update_status` 向表格和预览分发进度。`RouteCell` 按执行状态绘制整行，序号列绘制图标，表格最后叠加选中虚线框。巡检与校准属性只用复选框或任务文字表达。 |
| 操作 | 普通操作用默认色，`role` 取 `primary`、`success`、`danger` 分别表示主操作、确认、危险动作。「终止仿真」和「断开实机连接」共用危险按钮样式，正常为红底白字，悬停为深红，禁用为灰色。紧凑按钮设置 `compact`，页签设置 `viewTab`。 |
| 状态 | 标签 `readiness` 的 `tone` 取 `neutral`、`active`、`good`、`warn`、`bad`。在 `ACTIVITY_COLORS` 中成组维护文字、底色和动效色。扫光随 `displayTone` 换色，中性底上的成功回执单闪绿色。始终写明状态和原因。属性变化才调用 `repolish`，避免遥测刷新时反复排版。 |
| 输入 | 数值和枚举优先用 `NoWheelDoubleSpinBox` 及 `DownwardComboBox`。坐标系切换用 `NavigationModeSwitch`，真实状态跟随机载回读。 |
| 日志 | `JournalBar` 按可用宽度收纳筛选项。`JournalView` 区分选中记录、拖选文本与完整原文。不同视图各自保存过滤、暂停和滚动位置。 |

## 窗口接入

[主窗](../ground_station_core/qt_ui/main_window.py)的 `_create_tool` 按需创建工具页。`_show_page` 只切换工作区，切回后继续使用原客户端和草稿。嵌入时传入 `embedded=True`，跳过独立窗标题和最小桌面尺寸。切出工具页时不能把迟到的确认弹窗留在飞行页。关闭时只释放本窗口创建的客户端。

飞行快捷键仅在飞行工作区且焦点允许时生效。设置可用性先使用原门控结果，再更新说明和快捷键提示。不要从标签文字反推是否可以发命令。

改动主题后运行 `bash tests/run.sh --group gui`，再对照[验收记录](ground-station-gui-validation.md)检查 1280×720 展开日志、911×512 逻辑桌面、长坐标、断连、任务只读和输入焦点。
