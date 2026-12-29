"""本地完整 SITL 编排与远端机载服务连接工作流。"""

from __future__ import annotations

import os
import socket
import threading
import time
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

from .config import (
    HARDWARE_DISCOVERY_RANGE,
    HARDWARE_DOMAIN_ID,
    INTERFACE_VERSION,
    ONBOARD_PARAM_FILE,
    PROJECT_ROOT,
    SIMULATION_DISCOVERY_RANGE,
    SIMULATION_DOMAIN_ID,
    ardupilot_root,
    find_mavproxy,
    find_sim_vehicle,
    mavros_apm_config,
    ros_setup_files,
    ros_discovery_environment,
)
from .event_log import EventLog, LogLevel
from .models import VehicleSnapshot
from .process_manager import CleanupReport, ManagedProcess, ProcessSupervisor
from .ros_controller import GroundStationRosController


StatusCallback = Callable[[LogLevel, str], None]
DoneCallback = Callable[[bool, str], None]

# 机载 ControlStatus 默认 10 Hz；诊断要求至少 5 Hz 且最长断流不超过 0.5 秒。
_COMMUNICATION_OBSERVATION_SECONDS = 3.0
_COMMUNICATION_MIN_RATE_HZ = 5.0
_COMMUNICATION_MAX_GAP_SECONDS = 0.5
_CLEANUP_JOIN_TIMEOUT_SECONDS = 15.0

# RViz launch 只管理地面本机模型/TF/窗口，并以较低调度优先级运行。
_WAYPOINT_PREVIEW_COMMAND = (
    "nice",
    "-n",
    "5",
    "ros2",
    "launch",
    "guided_sim",
    "visualize.launch.py",
)
_SIMULATION_PREVIEW_POSE_TOPIC = "/mavros/local_position/pose"
_HARDWARE_PREVIEW_POSE_TOPIC = "/ground_station/vehicle_pose"
_WAYPOINT_PREVIEW_STABILITY_SECONDS = 0.35
# 与 visualize.launch.py 中 RViz 的 ROS 节点名同步，排除仍在收尾的辅助节点。
_RVIZ_NODE_ARGUMENT = "__node:=ground_station_waypoint_preview_rviz"


@dataclass(frozen=True)
class _CommunicationMetrics:
    """一次纯订阅通讯检测的状态样本、速率、最大间隔与最终快照。"""

    snapshot: VehicleSnapshot
    samples: int
    rate_hz: float
    max_gap_seconds: float


class _WorkflowCancelled(RuntimeError):
    """内部异常：用户请求断开/清理时中断当前初始化。"""


class _PreflightFailed(RuntimeError):
    """内部异常：依赖检查失败且尚未改变外部环境。"""


class EnvironmentInitializer:
    """管理本地 SITL、实机连接、零命令检测及旧版地面 RViz 预览。"""

    def __init__(
        self,
        ros_controller: GroundStationRosController,
        supervisor: ProcessSupervisor | None = None,
        event_log: EventLog | None = None,
        *,
        use_rviz: bool = True,
    ) -> None:
        """默认保留旧版外部预览，内置预览界面显式关闭它。"""
        self._ros = ros_controller
        self._events = event_log or ros_controller.event_log
        self._supervisor = supervisor or ProcessSupervisor(self._events)
        self._use_rviz = use_rviz
        self._state_lock = threading.RLock()
        self._cleanup_condition = threading.Condition()
        self._cleanup_running = False
        self._last_cleanup_report = CleanupReport()
        self._workflow_thread: threading.Thread | None = None
        self._workflow_name: str | None = None
        self._cancel_event = threading.Event()

    @property
    def supervisor(self) -> ProcessSupervisor:
        """暴露本地仿真进程管理器以便显示日志与测试。"""
        return self._supervisor

    @property
    def busy(self) -> bool:
        """指示连接/初始化线程是否仍在执行。"""
        with self._state_lock:
            thread = self._workflow_thread
            return thread is not None and thread.is_alive()

    def initialize_simulation(
        self, status: StatusCallback, done: DoneCallback, *, avoidance_demo: bool = True
    ) -> bool:
        """异步启动 SITL、控制及默认避障演示；自带扫描的测试可显式关闭演示。
        仿真使用 SITL Home 建立 EKF 原点，写入其他原点会使本地位姿偏移数百万米。
        """
        return self._start_workflow(
            "simulation",
            lambda: self._simulation_workflow(status, avoidance_demo=avoidance_demo),
            status,
            done,
        )

    def initialize_hardware(
        self,
        origin: tuple[float, float, float],
        status: StatusCallback,
        done: DoneCallback,
    ) -> bool:
        """异步完整连接局域网机载服务，不远程管理无人机进程。"""
        return self._start_workflow(
            "hardware",
            lambda: self._hardware_workflow(origin, status),
            status,
            done,
        )

    def test_hardware_communication(
        self,
        status: StatusCallback,
        done: DoneCallback,
    ) -> bool:
        """异步检测实机状态/日志链路，不申请租约、发命令或管理进程。"""
        return self._start_workflow(
            "communication",
            lambda: self._communication_workflow(status),
            status,
            done,
            cleanup_on_failure=False,
            operation_label="通讯检测",
        )

    def maintain_hardware_connection(
        self,
        origin: tuple[float, float, float],
        status: StatusCallback,
        done: DoneCallback,
        *,
        restart_preview: bool = False,
    ) -> bool:
        """补齐已有实机会话；掉线恢复可重开已用的 RViz 以清理设备时间缓存。"""
        return self._start_workflow(
            "hardware-maintenance",
            lambda: self._hardware_maintenance_workflow(origin, restart_preview=restart_preview),
            status,
            done,
            cleanup_on_failure=False,
            preserve_session_on_failure=True,
            operation_label="实机连接维护",
        )

    def cancel_hardware_communication_test(self) -> bool:
        """只请求结束纯订阅检测，不释放租约或触碰任何受管进程。"""
        with self._state_lock:
            thread = self._workflow_thread
            if (
                self._workflow_name != "communication"
                or thread is None
                or not thread.is_alive()
            ):
                return False
            self._cancel_event.set()
        self._events.warn("environment", "操作者请求终止实机通讯检测")
        return True

    def _start_workflow(
        self,
        name: str,
        workflow: Callable[[], str],
        status: StatusCallback,
        done: DoneCallback,
        *,
        cleanup_on_failure: bool = True,
        preserve_session_on_failure: bool = False,
        operation_label: str = "初始化/连接",
    ) -> bool:
        """保证工作流互斥；诊断与已有会话维护各自保留原有生命周期。"""
        with self._state_lock:
            if self._workflow_thread is not None and self._workflow_thread.is_alive():
                self._events.warn("environment", "已有初始化/连接流程正在执行")
                done(False, "已有初始化/连接流程正在执行")
                return False
            self._cancel_event = threading.Event()
            self._workflow_name = name

            def runner() -> None:
                try:
                    message = workflow()
                except _PreflightFailed as exc:
                    if preserve_session_on_failure:
                        message = f"{operation_label}前检查失败: {exc}；保留当前会话"
                    elif cleanup_on_failure:
                        report = self._terminate_environment_session()
                        message = (
                            f"{operation_label}前检查失败: {exc}"
                            f"{self._cleanup_suffix(report)}"
                        )
                    else:
                        self._ros.disable_remote_logs()
                        message = f"{operation_label}前检查失败: {exc}"
                    self._events.error("environment", message)
                    done(False, message)
                except _WorkflowCancelled:
                    if preserve_session_on_failure:
                        message = f"{operation_label}已取消；保留当前会话"
                        level = LogLevel.WARN
                    elif cleanup_on_failure:
                        report = self._terminate_environment_session()
                        message = (
                            "操作已取消，本地 ROS 连接、仿真进程与控制租约已清理"
                            if report.success
                            else "操作已取消，但本地清理仍有残留: "
                            f"{report.remaining}"
                        )
                        level = LogLevel.WARN if report.success else LogLevel.ERROR
                    else:
                        self._ros.disable_remote_logs()
                        message = (
                            f"{operation_label}已取消；未申请控制权、未发送命令，"
                            "未管理任何进程"
                        )
                        level = LogLevel.WARN
                    self._events.emit(level, "environment", message)
                    done(False, message)
                except Exception as exc:
                    if preserve_session_on_failure:
                        message = f"{operation_label}失败: {exc}；保留当前会话，稍后重试"
                    elif cleanup_on_failure:
                        self._publish_status(
                            status,
                            LogLevel.WARN,
                            f"{operation_label}失败，正在清理本地环境: {exc}",
                        )
                        report = self._terminate_environment_session()
                        message = (
                            f"{operation_label}失败: {exc}"
                            f"{self._cleanup_suffix(report)}"
                        )
                    else:
                        self._ros.disable_remote_logs()
                        message = (
                            f"{operation_label}失败: {exc}；未申请控制权、"
                            "未发送命令，未启动/停止任何进程"
                        )
                    self._events.error("environment", message)
                    done(False, message)
                else:
                    self._events.info("environment", message)
                    done(True, message)
                finally:
                    with self._state_lock:
                        if self._workflow_thread is threading.current_thread():
                            self._workflow_name = None

            self._workflow_thread = threading.Thread(
                target=runner,
                name=f"ground-station-{name}-init",
                daemon=True,
            )
            self._workflow_thread.start()
            return True

    def cleanup(self) -> CleanupReport:
        """释放租约、结束本机仿真/预览并销毁当前 DDS context。"""
        session = "本地仿真/RViz 会话" if self._use_rviz else "本地仿真会话"
        self._events.info("environment", f"请求断开并清理{session}进程")
        with self._state_lock:
            self._cancel_event.set()
            workflow_thread = self._workflow_thread
        if (
            workflow_thread is not None
            and workflow_thread.is_alive()
            and workflow_thread is not threading.current_thread()
        ):
            workflow_thread.join(timeout=6.0)
        return self._terminate_environment_session()

    def ensure_waypoint_preview(self, connection_mode: str) -> str:
        """复用仿真 RViz；实机会话只启动一个同域的地面独立窗口。"""
        if not self._use_rviz:
            return "请在地面站内查看航点预览"
        mode = str(connection_mode or "none").strip().lower()
        transports = {
            "simulation": (
                SIMULATION_DOMAIN_ID,
                SIMULATION_DISCOVERY_RANGE,
                "rviz",
                _SIMULATION_PREVIEW_POSE_TOPIC,
            ),
            "hardware": (
                HARDWARE_DOMAIN_ID,
                HARDWARE_DISCOVERY_RANGE,
                "rviz_hardware_preview",
                _HARDWARE_PREVIEW_POSE_TOPIC,
            ),
        }
        if mode not in transports:
            raise RuntimeError("航点预览要求已建立仿真或实机会话")
        domain_id, discovery_range, process_name, pose_topic = transports[mode]

        with self._state_lock:
            workflow_thread = self._workflow_thread
            if (workflow_thread is not None and workflow_thread.is_alive()
                    and workflow_thread is not threading.current_thread()):
                raise RuntimeError("环境工作流仍在执行，暂不能启动航点预览")
        with self._cleanup_condition:
            if self._cleanup_running:
                raise RuntimeError("本地会话正在清理，暂不能启动航点预览")

        active_domain = getattr(self._ros, "domain_id", None)
        active_discovery = str(
            getattr(self._ros, "discovery_range", "") or ""
        ).upper()
        if not self._ros.ready or active_domain != domain_id:
            raise RuntimeError(
                f"预览拒绝跨域启动：期望 domain {domain_id}，"
                f"实际 {active_domain if active_domain is not None else 'IDLE'}"
            )
        if active_discovery != discovery_range:
            raise RuntimeError(
                f"预览发现范围不匹配：期望 {discovery_range}，"
                f"实际 {active_discovery or '--'}"
            )

        existing = self._supervisor.get(process_name)
        # 用户关窗后立即点预览时，旧 launch 可能尚未收完其余三个节点。
        deadline = time.monotonic() + _WAYPOINT_PREVIEW_STABILITY_SECONDS
        while (existing is not None and existing.running
               and not existing.has_child_argument(_RVIZ_NODE_ARGUMENT)):
            if time.monotonic() >= deadline:
                raise RuntimeError("RViz 启动器仍在运行，尚未确认窗口进程，请稍后重试")
            time.sleep(0.05)
        if existing is not None and existing.running:
            message = (
                "已复用仿真会话中的 RViz 窗口"
                if mode == "simulation"
                else "已复用地面端实机 RViz 预览窗口"
            )
            self._events.info("visualization", message)
            return message

        # 确保 launch 与 RViz 本体在当前 overlay 可用，再以控制器已核验的域启动。
        setup_files = ros_setup_files()
        self._verify_ros_packages_parallel(("guided_sim", "rviz2"), setup_files)
        preview_environment = {
            "ROS_DOMAIN_ID": str(domain_id),
            **ros_discovery_environment(discovery_range),
        }
        process = self._supervisor.start(
            process_name,
            (*_WAYPOINT_PREVIEW_COMMAND, f"pose_topic:={pose_topic}"),
            setup_files=setup_files,
            extra_environment=preview_environment,
        )
        deadline = time.monotonic() + _WAYPOINT_PREVIEW_STABILITY_SECONDS
        while time.monotonic() < deadline:
            self._check_process(process)
            time.sleep(0.05)

        if mode == "simulation":
            message = "仿真 RViz 已在原受管窗口位置恢复"
        else:
            message = "已启动地面端独立实机 RViz 预览窗口"
        self._events.info(
            "visualization",
            f"{message}（domain={domain_id}，发现={discovery_range}）",
        )
        return message

    def restart_hardware_preview(self) -> None:
        """恢复远端连接后仅重开已有硬件预览，清空 RViz 与位姿桥的原生 TF 缓存。"""
        if not self._use_rviz:
            return
        process = self._supervisor.get("rviz_hardware_preview")
        if process is None or not process.running:
            return
        self._check_cancelled()
        self._supervisor.terminate("rviz_hardware_preview")
        self._check_cancelled()
        self.ensure_waypoint_preview("hardware")
        self._events.info("visualization", "远端连接已恢复，已重开原有 RViz 预览并清除旧设备时间缓存")

    def _simulation_workflow(self, status: StatusCallback, *, avoidance_demo: bool = True) -> str:
        """执行可取消的完整闭环仿真初始化（不写 GPS 原点，沿用 SITL Home）。"""
        try:
            self._ensure_ros_ready(
                SIMULATION_DOMAIN_ID, SIMULATION_DISCOVERY_RANGE
            )
            sim_vehicle = find_sim_vehicle()
            if sim_vehicle is None:
                raise FileNotFoundError("未找到 sim_vehicle.py，请配置 ArduPilot PATH")
            mavproxy = find_mavproxy()
            if mavproxy is None:
                setup = "scripts/ground/setup_ground_station.sh"
                if not self._use_rviz:
                    setup += " --ui v5"
                raise FileNotFoundError(
                    f"未找到 mavproxy.py；请重新执行 {setup}，或设置 GROUND_STATION_MAVPROXY"
                )
            mavproxy_probe = self._supervisor.run_checked(
                (str(mavproxy), "--version"), timeout=10.0
            )
            if mavproxy_probe.returncode != 0:
                detail = mavproxy_probe.stdout.strip() or "无输出"
                raise RuntimeError(f"MAVProxy 运行检查失败: {detail}")
            apm_config = mavros_apm_config()
            if not apm_config.is_file():
                raise FileNotFoundError(f"MAVROS 参数文件不存在: {apm_config}")
            if not ONBOARD_PARAM_FILE.is_file():
                raise FileNotFoundError(f"机载控制参数不存在: {ONBOARD_PARAM_FILE}")
            self._verify_ros_packages_parallel(
                ("mavros", "guided_interfaces", "onboard_control", "guided_sim"),
                ros_setup_files(),
            )
        except Exception as exc:
            raise _PreflightFailed(str(exc)) from exc

        self._publish_status(
            status, LogLevel.INFO, "正在释放旧租约并清理本地仿真环境..."
        )
        cleanup = self._terminate_local_processes()
        if not cleanup.success:
            raise RuntimeError(
                f"旧进程清理不完整: 残留={cleanup.remaining}，错误={cleanup.errors}"
            )
        self._ros.enable_control()
        self._check_cancelled()
        simulation_environment = {
            "ROS_DOMAIN_ID": str(SIMULATION_DOMAIN_ID),
            **ros_discovery_environment(SIMULATION_DISCOVERY_RANGE),
            # sim_vehicle.py 内部按命令名启动 MAVProxy；只给仿真子进程补入
            # 已验证的入口目录，不污染地面站或实机 domain 的全局环境。
            "PATH": os.pathsep.join(
                (str(mavproxy.parent), os.environ.get("PATH", ""))
            ),
        }

        self._publish_status(status, LogLevel.INFO, "1/5 正在启动 ArduPilot SITL...")
        sitl_root = ardupilot_root(sim_vehicle)
        sitl_command = [
            str(sim_vehicle),
            "-v",
            "ArduCopter",
            "--param",
            "GUID_OPTIONS=8",
            # Only local SITL ignores battery exhaustion, allowing repeated inspections.
            "--param", "BATT_FS_LOW_ACT=0",
            "--param", "BATT_FS_CRT_ACT=0",
            "--param", "BATT_LOW_MAH=0",
            "--param", "BATT_CRT_MAH=0",
            "--param", "BATT_ARM_MAH=0",
            "--param", "BATT_ARM_VOLT=0",
            "--param", "SIM_BATT_CAP_AH=0",
            # Let onboard_control own telemetry rates, including MAVProxy's UDP output.
            "--mavproxy-args=--streamrate=-1",
        ]
        # 镜像网络下 WSL 的默认网关是局域网路由器，仿真遥测应和原生 Linux 一样发往本机。
        if os.environ.get("WSL_DISTRO_NAME"):
            sitl_command.append("--no-wsl2-network")
        # 已有有效二进制时跳过每次启动前的重复 waf 构建；首次安装仍自动构建。
        if (sitl_root / "build" / "sitl" / "bin" / "arducopter").is_file():
            sitl_command.append("--no-rebuild")
            self._events.debug("environment", "复用已有 ArduPilot SITL 二进制")
        sitl = self._supervisor.start(
            "sitl",
            sitl_command,
            cwd=sitl_root,
            extra_environment=simulation_environment,
            keep_stdin_open=True,
        )

        rviz = None
        if self._use_rviz:
            # 旧版静态模型和 TF 订阅者可在端口等待期间预热。
            self._publish_status(status, LogLevel.INFO, "2/5 正在并行预热 RViz...")
            rviz = self._supervisor.start(
                "rviz",
                (
                    *_WAYPOINT_PREVIEW_COMMAND,
                    f"pose_topic:={_SIMULATION_PREVIEW_POSE_TOPIC}",
                ),
                setup_files=ros_setup_files(),
                extra_environment=simulation_environment,
            )
        else:
            self._publish_status(status, LogLevel.INFO, "2/5 正在等待 SITL 开放本机端口...")
        if not self._wait_tcp("127.0.0.1", 5762, 35.0, sitl):
            raise RuntimeError(f"SITL 未开放 TCP 5762；日志: {sitl.log_path}")

        self._publish_status(
            status, LogLevel.INFO, "3/5 正在并行启动仿真 MAVROS 与机载控制服务..."
        )
        self._events.info(
            "environment", f"仿真配置: MAVROS={apm_config}；控制器={ONBOARD_PARAM_FILE}"
        )
        mavros = self._supervisor.start(
            "mavros_sim",
            [
                "ros2",
                "run",
                "mavros",
                "mavros_node",
                "--ros-args",
                "-p",
                "fcu_url:=tcp://127.0.0.1:5762",
                "--params-file",
                str(apm_config),
            ],
            setup_files=ros_setup_files(),
            extra_environment=simulation_environment,
        )
        onboard = self._supervisor.start(
            "onboard_control",
            [
                "ros2",
                "run",
                "onboard_control",
                "onboard_control_node",
                "--ros-args",
                "--params-file",
                str(ONBOARD_PARAM_FILE),
                "-p",
                "fcu_parameter_check_initial_delay_seconds:=2.0",
                "-p",
                "simulation_calibration:=true",
            ],
            setup_files=ros_setup_files(),
            extra_environment=simulation_environment,
        )
        # 两个进程互相通过 ROS 异步发现；无需让机载服务等待 MAVROS 稳定窗结束。
        self._wait_process_stable(mavros, 1.0)
        self._wait_onboard(20.0, onboard)
        self._wait_connected(35.0, onboard)
        # MAVROS pulls the complete ArduPilot parameter table before these two
        # values exist.
        self._wait_thrust_mode(60.0, onboard)
        self._wait_control_authority(12.0, onboard)

        self._publish_status(
            status, LogLevel.INFO, "4/5 正在由机载服务配置消息频率并等待 EKF..."
        )
        self._configure_simulation_rates(status)
        # 故意不调用 set_gp_origin：SITL Home 与 GUI 缓存经纬高通常不一致，
        # 写入错误原点会使 /mavros/local_position 偏移数百万米。
        self._wait_local_position(45.0, onboard)

        if rviz is not None:
            self._publish_status(status, LogLevel.INFO, "5/5 正在验证已预热的 RViz...")
            try:
                self._wait_process_stable(rviz, 0.2)
            except _WorkflowCancelled:
                raise
            except RuntimeError as exc:
                if rviz.running:
                    raise
                # 预热期间关闭窗口也会结束独立 launch，不能因此清理主仿真会话。
                self._publish_status(status, LogLevel.WARN,
                                     f"RViz 预览已退出，仿真继续，可用航点预览重新打开。{exc}")
                rviz = None
        else:
            self._publish_status(status, LogLevel.INFO, "5/5 仿真定位已就绪")
        # GUI simulation includes perception/planning. Dedicated tests may supply their own scene.
        avoidance_ready = avoidance_demo and self._start_simulation_avoidance_demo(status)
        message = "仿真闭环初始化完成：SITL/MAVROS/机载 C++ 控制"
        message += "/RViz；" if rviz is not None else "；"
        if avoidance_ready:
            message += "避障演示已就绪；"
        return message + f"日志目录: {self._supervisor.log_directory}"

    def _configure_simulation_rates(self, status: StatusCallback) -> None:
        """仿真并行启动时，飞控连接可能早于 MAVROS 服务发现。"""
        deadline = time.monotonic() + 25.0  # 所有请求和重试间隔共用原超时。
        ticket = None
        retrying = False
        while (remaining := deadline - time.monotonic()) > 0:
            self._check_cancelled()
            if ticket is None:
                ticket = self._ros.request_set_rates()
                continue
            result = self._ros.wait_for_result(ticket, timeout=min(0.2, remaining))
            if result is None:
                continue
            if result.success:
                return
            if result.message != "MAVROS 消息频率服务尚未就绪":
                raise RuntimeError(result.message)
            if not retrying:
                self._publish_status(
                    status, LogLevel.WARN, f"{result.message}，仿真启动将自动重试"
                )
                retrying = True
            ticket = None
            remaining = deadline - time.monotonic()
            if remaining > 0:
                self._cancel_event.wait(min(0.5, remaining))
        raise RuntimeError("消息频率配置等待超时")

    def _start_simulation_avoidance_demo(self, status: StatusCallback) -> bool:
        """自动准备本地几何扫描和真实规划服务；组件缺失不阻断原直线仿真。"""
        if self._ros.domain_id != SIMULATION_DOMAIN_ID or self._ros.discovery_range != SIMULATION_DISCOVERY_RANGE:
            raise RuntimeError("禁止在实机或非LOCALHOST会话启动合成避障场景")
        process = None
        try:
            planner_root = Path(os.environ.get('AVOIDANCE_WORKSPACE',
                                             str(PROJECT_ROOT.parent / 'dyn_small_obs_avoidance-ros2')))
            planner_setup = planner_root / 'install/setup.bash'
            if not planner_setup.is_file():
                raise FileNotFoundError(f"本地规划库尚未安装：{planner_setup}")
            setups = (*ros_setup_files(), planner_setup, PROJECT_ROOT / 'install/setup.bash')
            self._verify_ros_packages_parallel(('path_planning', 'avoidance_bridge'), setups)
            self._publish_status(status, LogLevel.INFO, "正在自动准备仿真避障扫描、地图和规划服务...")
            process = self._supervisor.start(
                'simulation_avoidance',
                ('ros2', 'launch', 'guided_sim', 'avoidance_demo.launch.py'),
                setup_files=setups,
                extra_environment={'ROS_DOMAIN_ID': str(SIMULATION_DOMAIN_ID),
                                   **ros_discovery_environment(SIMULATION_DISCOVERY_RANGE)},
            )
            deadline = time.monotonic()+12.
            while time.monotonic() < deadline:
                self._check_cancelled()
                self._check_process(process)
                if self._ros.snapshot().avoidance_ready:
                    message = "仿真避障已就绪；起飞稳定2秒后在前方1.5m加入圆柱"
                    if self._use_rviz:
                        message += "，RViz显示红色障碍"
                    self._publish_status(status, LogLevel.INFO, message)
                    return True
                self._cancel_event.wait(.1)
            raise RuntimeError("仿真避障扫描/地图/规划器未在12秒内就绪")
        except _WorkflowCancelled:
            raise
        except Exception as exc:
            # Leave a slow-starting component managed so it can become ready or be cleaned normally.
            self._publish_status(status, LogLevel.WARN,
                                 f"仿真避障暂不可用：{exc}；直线仿真可继续。依赖缺失时请运行build_avoidance.sh。"
                                 + (f" 日志：{process.log_path}" if process is not None else ""))
            return False

    def _hardware_workflow(
        self, origin: tuple[float, float, float], status: StatusCallback
    ) -> str:
        """完整连接远端机载服务，校验租约/飞控并执行连接维护命令。"""
        try:
            self._ensure_ros_ready(
                HARDWARE_DOMAIN_ID, HARDWARE_DISCOVERY_RANGE
            )
            self._verify_ros_package("guided_interfaces", ros_setup_files())
        except Exception as exc:
            raise _PreflightFailed(str(exc)) from exc

        self._publish_status(
            status,
            LogLevel.INFO,
            "正在停止本地仿真；远端无人机进程不会被地面站终止...",
        )
        cleanup = self._terminate_local_processes()
        if not cleanup.success:
            raise RuntimeError(
                f"本地仿真清理不完整: 残留={cleanup.remaining}，"
                f"错误={cleanup.errors}"
            )
        self._ros.enable_remote_logs()
        self._ros.enable_control()
        self._check_cancelled()

        self._publish_status(
            status, LogLevel.INFO, "1/4 正在等待局域网机载控制服务..."
        )
        self._wait_onboard(30.0)
        snapshot = self._ros.snapshot()
        if snapshot.interface_version != INTERFACE_VERSION:
            raise RuntimeError(
                f"接口版本不兼容：地面站 {INTERFACE_VERSION} / "
                f"机载端 {snapshot.interface_version or '--'}"
            )

        self._publish_status(
            status, LogLevel.INFO, "2/4 正在申请单一控制权并等待飞控连接..."
        )
        self._wait_control_authority(15.0)
        self._wait_connected(35.0)
        # Real FCUs can need more than 35 seconds to finish the MAVROS parameter pull.
        self._wait_thrust_mode(60.0)

        self._publish_status(
            status,
            LogLevel.INFO,
            "3/4 正在由机载 MAVROS 配置消息频率并写入飞控原点...",
        )
        rate_result = self._wait_ticket(self._ros.request_set_rates(), 25.0)
        if rate_result is None or not rate_result.success:
            raise RuntimeError(
                rate_result.message if rate_result is not None else "消息频率配置超时"
            )
        origin_result = self._wait_ticket(
            self._ros.request_set_gp_origin(*origin), 10.0
        )
        if origin_result is None or not origin_result.success:
            raise RuntimeError(
                origin_result.message
                if origin_result is not None
                else "飞控原点设置超时"
            )

        self._publish_status(
            status, LogLevel.INFO, "4/4 正在等待远端本地位置就绪..."
        )
        self._wait_local_position(40.0)
        return (
            "实机机载服务连接完成；地面站已持有高层命令租约，"
            "MAVROS/驱动/控制循环均在无人机上运行"
        )

    def _check_hardware_maintenance_ready(self) -> None:
        """每次维护请求前重新确认当前实机会话在线、持权且未解锁落地。"""
        self._check_cancelled()
        snapshot = self._ros.snapshot()
        if (
            not self._ros.ready or self._ros.domain_id != HARDWARE_DOMAIN_ID
            or not snapshot.onboard_available or not snapshot.connected
            or not snapshot.control_authority or snapshot.interface_version != INTERFACE_VERSION
            or snapshot.armed or not snapshot.on_ground or snapshot.controller_active
            or snapshot.reboot_in_progress
        ):
            raise RuntimeError("等待实机会话在线、持权、未解锁且落地后再维护")

    def _hardware_maintenance_workflow(
        self, origin: tuple[float, float, float], *, restart_preview: bool = False,
    ) -> str:
        """维护控制连接；只有已识别的掉线恢复才重开既有预览窗口。"""
        self._check_hardware_maintenance_ready()
        self._wait_thrust_mode(60.0)
        self._check_hardware_maintenance_ready()
        rate_result = self._wait_ticket(self._ros.request_set_rates(), 25.0)
        if rate_result is None or not rate_result.success:
            raise RuntimeError(rate_result.message if rate_result is not None else "消息频率配置超时")
        self._check_hardware_maintenance_ready()
        origin_result = self._wait_ticket(self._ros.request_set_gp_origin(*origin), 10.0)
        if origin_result is None or not origin_result.success:
            raise RuntimeError(origin_result.message if origin_result is not None else "飞控原点设置超时")
        self._wait_local_position(40.0)
        if self._use_rviz and restart_preview:
            try:
                self.restart_hardware_preview()
            except _WorkflowCancelled:
                raise
            except Exception as exc:
                self._events.warn("visualization", f"连接已恢复，RViz 预览重开失败：{exc}")
        return "实机连接维护完成；原 ROS 会话与控制租约保持"

    def _communication_workflow(self, status: StatusCallback) -> str:
        """仅订阅并测量实机状态/日志链路，禁止任何控制或进程生命周期调用。"""
        try:
            self._ensure_ros_ready(
                HARDWARE_DOMAIN_ID, HARDWARE_DISCOVERY_RANGE
            )
            snapshot = self._ros.snapshot()
            if self._ros.control_enabled or snapshot.control_authority:
                raise RuntimeError("当前客户端已有控制会话，请先正常断开后再检测")
        except Exception as exc:
            raise _PreflightFailed(str(exc)) from exc

        existing_events = self._events.snapshot()
        starting_log_sequence = existing_events[-1].sequence if existing_events else 0
        self._ros.enable_remote_logs()
        try:
            self._publish_status(
                status,
                LogLevel.INFO,
                "1/2 正在被动等待机载 ControlStatus；不申请租约或发送命令...",
            )
            self._wait_onboard(15.0)
            snapshot = self._ros.snapshot()
            if snapshot.interface_version != INTERFACE_VERSION:
                raise RuntimeError(
                    f"接口版本不兼容：地面站 {INTERFACE_VERSION} / "
                    f"机载端 {snapshot.interface_version or '--'}"
                )

            self._publish_status(
                status,
                LogLevel.INFO,
                "2/2 正在测量 3 秒状态流并接收远端日志；全程零控制命令...",
            )
            metrics = self._observe_communication_link(
                _COMMUNICATION_OBSERVATION_SECONDS
            )
            remote_log_count = sum(
                event.source.startswith("remote-rosout:")
                for event in self._events.events_after(starting_log_sequence)
            )
            armed_state = "已武装（仅观测）" if metrics.snapshot.armed else "未武装"
            fcu_state = "已连接" if metrics.snapshot.connected else "未连接"
            lease_state = metrics.snapshot.lease_owner or "无"
            return (
                "实机通讯链路检测通过："
                f"ControlStatus {metrics.samples} 条 / {metrics.rate_hz:.2f} Hz，"
                f"最大接收间隔 {metrics.max_gap_seconds * 1000.0:.1f} ms；"
                f"飞控{fcu_state}、{armed_state}，租约持有者 {lease_state}，"
                f"检测窗收到远端日志 {remote_log_count} 条；"
                "未申请控制权、未发送心跳/维护/飞行指令，未管理任何进程"
            )
        finally:
            self._ros.disable_remote_logs()

    def _ensure_ros_ready(self, domain_id: int, discovery_range: str) -> None:
        """按环境重建 ROS context，避免仿真与真机共享任何 DDS 端点。"""
        current_domain = getattr(self._ros, "domain_id", None)
        if not self._ros.ready or current_domain != domain_id:
            self._events.info(
                "ros",
                f"正在按需启动 ROS 2 客户端：domain={domain_id}，"
                f"发现={discovery_range}",
            )
            self._ros.start(
                domain_id=domain_id,
                discovery_range=discovery_range,
            )
        if not self._ros.ready:
            raise RuntimeError(
                f"地面站 ROS 客户端未就绪: {self._ros.error or '未知原因'}"
            )
        active_domain = getattr(self._ros, "domain_id", domain_id)
        if active_domain != domain_id:
            raise RuntimeError(
                f"ROS context domain 错误：期望 {domain_id}，实际 {active_domain}"
            )

    def _observe_communication_link(self, duration: float) -> _CommunicationMetrics:
        """在有界窗口内只读统计新状态样本，持续验证未进入本客户端控制态。"""
        start_count, _ = self._ros.status_observation()
        started_at = time.monotonic()
        deadline = started_at + duration
        latest = self._ros.snapshot()
        while time.monotonic() < deadline:
            self._check_cancelled()
            latest = self._ros.snapshot()
            self._raise_on_endpoint_conflict(latest)
            if not latest.onboard_available:
                raise RuntimeError("检测期间机载 ControlStatus 中断")
            if self._ros.control_enabled or latest.control_authority:
                raise RuntimeError("通讯检测期间客户端意外进入控制态，已立即中止")
            self._cancel_event.wait(0.05)

        ended_at = time.monotonic()
        end_count, receive_times = self._ros.status_observation()
        samples = max(0, end_count - start_count)
        elapsed = max(ended_at - started_at, 1e-6)
        window_times = [
            stamp for stamp in receive_times if started_at <= stamp <= ended_at
        ]
        gap_points = [started_at, *window_times, ended_at]
        max_gap = max(
            later - earlier for earlier, later in zip(gap_points, gap_points[1:])
        )
        rate_hz = samples / elapsed
        minimum_samples = max(3, int(elapsed * _COMMUNICATION_MIN_RATE_HZ + 0.999))
        if samples < minimum_samples:
            raise RuntimeError(
                f"状态接收频率过低：{samples} 条/{elapsed:.2f}s "
                f"({rate_hz:.2f} Hz)，要求至少 {_COMMUNICATION_MIN_RATE_HZ:.1f} Hz"
            )
        if max_gap > _COMMUNICATION_MAX_GAP_SECONDS:
            raise RuntimeError(
                f"状态接收出现 {max_gap * 1000.0:.1f} ms 断流，"
                f"上限 {_COMMUNICATION_MAX_GAP_SECONDS * 1000.0:.0f} ms"
            )
        return _CommunicationMetrics(latest, samples, rate_hz, max_gap)

    def _verify_ros_package(self, package: str, setup_files: tuple[Path, ...]) -> None:
        """在指定 overlay 中验证所需 ROS 包。"""
        result = self._supervisor.run_checked(
            ["ros2", "pkg", "prefix", package], setup_files=setup_files
        )
        if result.returncode != 0:
            detail = result.stdout.strip() or "package not found"
            raise RuntimeError(f"ROS 包 {package} 不可用: {detail}")

    def _verify_ros_packages_parallel(
        self, packages: tuple[str, ...], setup_files: tuple[Path, ...]
    ) -> None:
        """并行验证仿真的独立 ROS 包依赖，缩短重复 shell 启动的墙钟时间。"""
        if not packages:
            return
        with ThreadPoolExecutor(
            max_workers=min(4, len(packages)),
            thread_name_prefix="simulation-preflight",
        ) as executor:
            futures = [
                executor.submit(self._verify_ros_package, package, setup_files)
                for package in packages
            ]
            # 按输入顺序传播异常，保持依赖错误提示稳定可复现。
            for future in futures:
                future.result()

    def _wait_onboard(
        self, timeout: float, process: ManagedProcess | None = None
    ) -> None:
        """等待新鲜且版本明确的机载聚合状态。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            self._check_process(process)
            snapshot = self._ros.snapshot()
            self._raise_on_endpoint_conflict(snapshot)
            if snapshot.onboard_available:
                return
            self._cancel_event.wait(0.1)
        suffix = f"；日志: {process.log_path}" if process is not None else ""
        raise RuntimeError(f"等待机载控制服务超时{suffix}")

    def _wait_connected(
        self, timeout: float, process: ManagedProcess | None = None
    ) -> None:
        """等待机载状态确认飞控连接。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            self._check_process(process)
            snapshot = self._ros.snapshot()
            self._raise_on_endpoint_conflict(snapshot)
            if snapshot.connected:
                return
            self._cancel_event.wait(0.1)
        raise RuntimeError("等待机载飞控连接超时")

    def _wait_control_authority(
        self, timeout: float, process: ManagedProcess | None = None
    ) -> None:
        """等待本客户端获得机载端唯一控制租约。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            self._check_process(process)
            snapshot = self._ros.snapshot()
            self._raise_on_endpoint_conflict(snapshot)
            if snapshot.control_authority:
                return
            self._cancel_event.wait(0.1)
        snapshot = self._ros.snapshot()
        detail = self._ros.lease_error or f"当前持有者: {snapshot.lease_owner or '无'}"
        raise RuntimeError(f"无法获得机载控制权: {detail}")

    def _wait_local_position(
        self, timeout: float, process: ManagedProcess | None = None
    ) -> None:
        """等待机载状态确认本地位姿新鲜。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            self._check_process(process)
            snapshot = self._ros.snapshot()
            self._raise_on_endpoint_conflict(snapshot)
            if snapshot.local_position_valid:
                return
            self._cancel_event.wait(0.1)
        raise RuntimeError("等待机载本地位置超时")

    def _wait_thrust_mode(
        self, timeout: float, process: ManagedProcess | None = None
    ) -> None:
        """确认 ArduPilot 将 SET_ATTITUDE_TARGET.thrust 解释为真实推力。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            self._check_process(process)
            snapshot = self._ros.snapshot()
            self._raise_on_endpoint_conflict(snapshot)
            if snapshot.thrust_mode_verified:
                return
            self._cancel_event.wait(0.1)
        raise RuntimeError(
            "未确认 ArduPilot GUID_OPTIONS bit 3；请在飞控设置 GUID_OPTIONS=8"
        )

    def _wait_ticket(self, ticket: int, timeout: float):
        """可取消地等待机载命令结果。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            result = self._ros.wait_for_result(ticket, timeout=0.2)
            if result is not None:
                return result
        return None

    def _wait_tcp(
        self,
        host: str,
        port: int,
        timeout: float,
        process: ManagedProcess,
    ) -> bool:
        """等待 SITL TCP 端口并监视其进程存活。"""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._check_cancelled()
            self._check_process(process)
            try:
                with socket.create_connection((host, port), timeout=0.25):
                    return True
            except OSError:
                self._cancel_event.wait(0.15)
        return False

    def _wait_process_stable(self, process: ManagedProcess, duration: float) -> None:
        """要求新进程在观察窗内持续存活。"""
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self._check_cancelled()
            self._check_process(process)
            self._cancel_event.wait(0.1)

    @staticmethod
    def _check_process(process: ManagedProcess | None) -> None:
        """若受管进程提前退出则给出日志位置。"""
        if process is not None and not process.running:
            raise RuntimeError(
                f"{process.name} 提前退出 (code={process.process.returncode})；"
                f"日志: {process.log_path}"
            )

    @staticmethod
    def _raise_on_endpoint_conflict(snapshot: VehicleSnapshot) -> None:
        """重复机载状态发布者意味着环境混合，所有连接工作流必须失败关闭。"""
        if snapshot.endpoint_conflict:
            raise RuntimeError(
                "检测到多个 /onboard_control/status 发布者，已禁止控制传输"
            )

    def _check_cancelled(self) -> None:
        """在每个可取消等待点抛出内部取消异常。"""
        if self._cancel_event.is_set():
            raise _WorkflowCancelled()

    def _terminate_local_processes(self) -> CleanupReport:
        """合并本地仿真/预览清理；任何调用者都不会无限等待。"""
        with self._cleanup_condition:
            if self._cleanup_running:
                deadline = time.monotonic() + _CLEANUP_JOIN_TIMEOUT_SECONDS
                while self._cleanup_running:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        return CleanupReport(
                            errors=("等待正在执行的本地清理超时",)
                        )
                    self._cleanup_condition.wait(timeout=remaining)
                return self._last_cleanup_report
            self._cleanup_running = True

        errors: list[str] = []
        process_report = CleanupReport()
        report = CleanupReport(errors=("本地清理未生成结果",))
        try:
            self._ros.disable_remote_logs()
            try:
                if not self._ros.release_control(timeout=1.0):
                    errors.append("控制租约释放确认超时")
            except Exception as exc:
                errors.append(f"释放控制租约异常: {exc}")
            try:
                process_report = self._supervisor.terminate_all()
            except Exception as exc:
                errors.append(f"本地进程清理异常: {exc}")
            try:
                self._ros.mark_environment_stopped()
            except Exception as exc:
                errors.append(f"清除本地环境状态异常: {exc}")
            report = CleanupReport(
                managed_stopped=process_report.managed_stopped,
                stale_stopped=process_report.stale_stopped,
                remaining=process_report.remaining,
                errors=(*process_report.errors, *errors),
            )
        finally:
            with self._cleanup_condition:
                self._last_cleanup_report = report
                self._cleanup_running = False
                self._cleanup_condition.notify_all()
        return self._last_cleanup_report

    def _terminate_environment_session(self) -> CleanupReport:
        """释放租约/进程并销毁 DDS context，使失败与主动断开都回到 IDLE。"""
        report = self._terminate_local_processes()
        try:
            # 任何完整环境工作流的终点都是会话边界。失败时同样必须销毁
            # participant，否则远端状态会继续刷新并制造“失败后又连接”的假象。
            self._ros.stop()
        except Exception as exc:
            report = CleanupReport(
                managed_stopped=report.managed_stopped,
                stale_stopped=report.stale_stopped,
                remaining=report.remaining,
                errors=(*report.errors, f"停止 ROS 客户端异常: {exc}"),
            )
        return report

    def _publish_status(
        self, callback: StatusCallback, level: LogLevel, message: str
    ) -> None:
        """由环境源端同步生成等级，再把同一事件转交界面状态栏。"""
        self._events.emit(level, "environment", message)
        callback(level, message)

    @staticmethod
    def _cleanup_suffix(report: CleanupReport) -> str:
        """将本地清理结果压缩为错误消息后缀。"""
        if report.success:
            return "；本地 ROS 连接与仿真进程已清理，远端机载端未受影响"
        return f"；本地清理仍有残留: {report.remaining or report.errors}"
