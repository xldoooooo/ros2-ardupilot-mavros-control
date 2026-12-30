"""Build the driver against an in-memory SDK and replay exits without OS signals or USB."""
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

import pytest

pytestmark = pytest.mark.integration

# Probe replacements and the SDK share the actual driver's translation unit.
USB = """
static const std::string scenario = std::getenv("ODIN_TEST_CASE");
// An admitted callback can be preempted before it reaches the odometry publisher.
static std::function<void()> before_odometry_dispatch;
// Simulate the USB version check inside the attach callback.
bool isUsb3OrHigher(const std::string&, const std::string&) {
    if (scenario == "probe_error") throw std::runtime_error("unreadable USB version");
    if (scenario == "signal_probe") signal_handler(SIGTERM);
    return scenario != "usb2";
}
// Never inspect host devices.
bool isUsbDevicePresent(const std::string&, const std::string&) { return false; }
"""

# Use the real main, callbacks and worker threads. Intercept shell commands at link time.
SDK = r"""
// Record the sequence even if the driver exits in the middle of a callback.
static void event(const char* text) { std::fprintf(stderr, "SDK:%s\n", text); }
// A process command is a test failure. Never execute it.
extern "C" int __wrap_system(const char* cmd) { event(cmd); return -1; }
// No process signals should be sent, including direct calls.
extern "C" int __wrap_kill(pid_t, int) { event("kill"); return -1; }
// Real ROS clients drive the service callbacks while all USB work stays in this fake SDK.
static std::thread service_client;
// Verify the SDK error on an in-flight call and the driver error on the next call.
template<class Service>
static bool service_error(const rclcpp::Node::SharedPtr& node, const char* name, int rc) {
    const auto timeout = std::chrono::seconds(3);
    auto client = node->create_client<Service>(name);
    if (!client->wait_for_service(timeout)) return false;
    auto request = client->async_send_request(std::make_shared<typename Service::Request>());
    if (rclcpp::spin_until_future_complete(node, request, timeout) != rclcpp::FutureReturnCode::SUCCESS)
        return false;
    const auto response = request.get();
    return !response->success && response->rc == rc;
}
// Hold a callback copy to model a delivery after a fast disconnect/reconnect.
static lidar_data_callback_info_t stream_slot{};

// Feed the actual SDK callback without loading a map or opening a device.
static void replay_transforms(lidar_device_callback_t callback, lidar_device_info_t& device) {
    const auto reader = std::make_shared<rclcpp::Node>("odin_tf_monitor");
    std::vector<double> translations;
    const auto subscription = reader->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf", 32, [&](tf2_msgs::msg::TFMessage::ConstSharedPtr batch) {
            for (const auto& frame : batch->transforms)
                if (frame.header.frame_id == "odom" && frame.child_frame_id == "map")
                    translations.push_back(frame.transform.translation.x);
        });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (!subscription->get_publisher_count() && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

    // Only the map-mode acknowledgement is synthetic. Source time stays independent of host time.
    g_custom_map_mode = 2;
    navigation_device_mode.store(2);
    g_use_host_ros_time = 1;
    const auto original = stream_slot;
    // Stamp and position independently identify the accepted packet on the status and TF paths.
    auto send = [](const char* name, auto callback_info, auto payload, int seconds, int x,
                   bool valid_rotation = true, int missing_bytes = 0, unsigned image_count = 1) {
        payload.timestamp_ns = seconds * 1000000000ULL;
        payload.pos[0] = x * 1000000;
        payload.orient[3] = valid_rotation ? 1000000 : 0;
        lidar_data_t data{};
        data.type = LIDAR_DT_SLAM_ODOMETRY_TF;
        data.stream.imageCount = image_count;
        data.stream.imageList[0].pAddr = &payload;
        data.stream.imageList[0].length = sizeof(payload) - missing_bytes;
        const auto before = navigation_last_tf;
        callback_info.data_callback(&data, callback_info.user_data);
        std::cout << "K7 " << name << " " << (before != navigation_last_tf)
                  << " " << navigation_status_message().data << std::endl;
    };
    send("unknown", original, ros2_odom_convert_t{}, 5, 1, true, 1);
    send("zero_rotation", original, ros_odom_convert_complete_t{}, 6, 2, false);
    send("zero_stamp", original, ros2_odom_convert_t{}, 0, 3);
    send("overflow", original, ros_odom_convert_complete_t{}, -1, 88);
    send("compact", original, ros2_odom_convert_t{}, 10, 4);
    send("full", original, ros_odom_convert_complete_t{}, 11, 5);
    send("duplicate", original, ros2_odom_convert_t{}, 11, 6);
    send("out_of_order", original, ros_odom_convert_complete_t{}, 9, 7);
    // A residual slot is readable in both cases, but neither describes an odometry packet.
    send("empty", original, ros2_odom_convert_t{}, 12, 77, true, 0, 0);
    send("extra", original, ros_odom_convert_complete_t{}, 13, 78, true, 0, 2);
    // The same SDK handle is reused. No old callback may qualify the new connection.
    before_odometry_dispatch = [&]() {
        callback(&device, false);
        g_custom_map_mode = 0;
        callback(&device, true);
        g_custom_map_mode = 2;
        navigation_device_mode.store(2);
    };
    send("inflight", original, ros2_odom_convert_t{}, 14, 13);
    before_odometry_dispatch = {};
    send("retired", original, ros2_odom_convert_t{}, 12, 8);
    send("reconnected", stream_slot, ros2_odom_convert_t{}, 1, 9);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(reader);
    const auto drain = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
    while (std::chrono::steady_clock::now() < drain)
        executor.spin_once(std::chrono::milliseconds(10));
    for (const auto x : translations) std::cout << "MAP " << x << std::endl;
}

// Drive standard, IMU diagnostic and high-rate topics through the real registration callback.
static void replay_odometry(lidar_device_callback_t callback, lidar_device_info_t& device) {
    const auto reader = std::make_shared<rclcpp::Node>("odin_order_monitor");
    auto listen = [&](const char* topic) {
        return reader->create_subscription<ros::Odometry>(topic, 32,
            [topic](ros::Odometry::ConstSharedPtr msg) {
                std::cout << "ODOM " << topic << " " << msg->child_frame_id << " "
                          << msg->pose.pose.position.x << std::endl;
            });
    };
    auto standard = listen("odin1/odometry");
    auto high = listen("odin1/odometry_highfreq");
    auto imu = listen("odin1/odometry_imu");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while ((!g_ros_object->odom_publisher_->get_subscription_count() ||
            !g_ros_object->odom_highfreq_publisher_->get_subscription_count() ||
            !g_ros_object->odom_imu_publisher_->get_subscription_count()) &&
           std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(reader);
    CloudDownsampleConfig down;
    down.enabled = true;
    g_ros_object->configureCloudDownsample(down);
    const auto original = stream_slot;
    auto send = [&](auto slot, auto type, auto payload, uint64_t seconds, int x, bool valid = true) {
        payload.timestamp_ns = seconds * 1000000000ULL;
        payload.pos[0] = x * 1000000;
        payload.orient[3] = valid ? 1000000 : 0;
        lidar_data_t data{};
        data.type = type;
        data.stream.imageCount = 1;
        data.stream.imageList[0].pAddr = &payload;
        data.stream.imageList[0].length = sizeof(payload);
        slot.data_callback(&data, slot.user_data);
        executor.spin_some();
    };
    // Both channels may legitimately carry the same stamp; wire layouts may alternate.
    for (auto type : {LIDAR_DT_SLAM_ODOMETRY, LIDAR_DT_SLAM_ODOMETRY_HIGHFREQ}) {
        g_use_host_ros_time = 1;
        send(original, type, ros2_odom_convert_t{}, 0, 90);
        // This would narrow to a plausible positive ROS second and poison a uint64 watermark.
        send(original, type, ros2_odom_convert_t{}, (1ULL << 32) + 1, 98);
        send(original, type, ros_odom_convert_complete_t{}, 10, 1);
        send(original, type, ros2_odom_convert_t{}, 10, 91);
        send(original, type, ros_odom_convert_complete_t{}, 9, 92);
        send(original, type, ros_odom_convert_complete_t{}, 15, 93, false);
        send(original, type, ros2_odom_convert_t{}, 11, 2);
        // No valid ROS stamp yet. The same source sample remains usable after alignment.
        g_use_host_ros_time = 2;
        g_ptp_offset_smooth.store(12.);
        send(original, type, ros2_odom_convert_t{}, 12, 94);
        g_ptp_offset_smooth.store(-4294967296.);
        send(original, type, ros_odom_convert_complete_t{}, 12, 99);
        g_ptp_offset_smooth.store(-10.);
        send(original, type, ros_odom_convert_complete_t{}, 12, 3);
    }
    // A suspended old callback must not prime the new connection's smaller source clock.
    before_odometry_dispatch = [&]() {callback(&device, false); callback(&device, true);};
    send(original, LIDAR_DT_SLAM_ODOMETRY_HIGHFREQ, ros2_odom_convert_t{}, 25, 95);
    before_odometry_dispatch = {};
    g_use_host_ros_time = 1;
    for (auto type : {LIDAR_DT_SLAM_ODOMETRY, LIDAR_DT_SLAM_ODOMETRY_HIGHFREQ}) {
        send(stream_slot, type, ros2_odom_convert_t{}, 1, 4);
        send(original, type, ros_odom_convert_complete_t{}, 30, 96);
        send(stream_slot, type, ros_odom_convert_complete_t{}, 2, 5);
        send(stream_slot, type, ros2_odom_convert_t{}, 1, 97);
    }
    const auto drain = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
    while (std::chrono::steady_clock::now() < drain)
        executor.spin_once(std::chrono::milliseconds(10));
    std::cout << "CENTER " << g_ros_object->downsample_center_[0] << std::endl;
}

// Report discovery events on a worker before the init call returns.
int lidar_system_init(lidar_device_callback_t callback) {
    event("init");
    if (scenario == "init_error") return -1;
    std::thread([&]() {
        lidar_device_info_t device{};
        device.initial_state = scenario == "busy" ? LIDAR_DEVICE_STREAMING : LIDAR_DEVICE_NOT_INITIALIZED;
        try {
            if (scenario != "waiting") callback(&device, true);
        } catch (const std::exception&) {
            // Detect an exception crossing the C callback boundary without crashing the test.
            event("exception_escaped");
            signal_handler(SIGTERM);
        }
        if (scenario == "detached" || scenario == "reconnect_busy") callback(&device, false);
        if (scenario == "tf" || scenario == "odometry") {
            if (scenario == "tf") replay_transforms(callback, device);
            else replay_odometry(callback, device);
            signal_handler(SIGTERM);
        }
        if (scenario == "reconnect_busy") {
            device.initial_state = LIDAR_DEVICE_STREAMING;
            callback(&device, true);
        }
        if (scenario == "detach_command") {
            // A previous transfer finishes after the command check, before the new worker starts.
            g_command_file_path = "command.txt";
            std::ofstream(g_command_file_path) << "set save_map 1\n";
            g_map_transfer_thread = std::thread([&]() {
                while (!g_map_transfer_in_progress.load()) std::this_thread::yield();
                callback(&device, false);
                event("detached");
            });
            process_command_file();
            if (g_map_transfer_thread.joinable()) g_map_transfer_thread.join();
            if (g_map_transfer_in_progress) event("transfer_stuck");
        }
        if (scenario == "stream" || scenario == "waiting" || scenario == "detached" ||
            scenario == "detach_command" || scenario == "reentrant_close") {
            signal_handler(SIGINT);
            signal_handler(SIGTERM);
        }
        event("callback_returned");
    }).join();
    if (scenario == "detach_service") {
        service_client = std::thread([]() {
            auto node = std::make_shared<rclcpp::Node>("odin_shutdown_client");
            if (service_error<odin_ros_driver::srv::GetAe>(node, "/odin1/get_ae", -23) &&
                service_error<odin_ros_driver::srv::GetAwb>(node, "/odin1/get_awb", -100))
                event("services_returned");
            signal_handler(SIGTERM);
        });
    }
    return 0;
}
// Block until the discovery thread has reported a disconnect inside the AE request.
int lidar_get_ae_info(device_handle device, lidar_ae_info_t*) {
    event(device ? "detach_ae" : "null_ae");
    std::thread([]() {
        lidar_device_info_t info{};
        lidar_device_callback(&info, false);
    }).join();
    return -23;
}
// After the disconnect the next service must not call the SDK.
int lidar_get_awb_info(device_handle, lidar_awb_info_t*) { event("stale_awb"); return 0; }
// A persistent fake handle is sufficient for all SDK calls.
int lidar_create_device(lidar_device_info_t*, device_handle* out) {
    static int fake_device;
    *out = &fake_device;
    event("create");
    return 0;
}
// Reproduce both incompatible firmware paths.
int lidar_get_version(device_handle, lidar_fireware_version_t* version) {
    *version = {};
    if (scenario != "obsolete") version->soc_version.major = 1;
    return scenario == "unreadable" ? -1 : 0;
}
// Fail after open to exercise synchronous close callbacks on the SDK discovery thread.
int lidar_set_mode(device_handle, int) { return scenario == "reentrant_close" ? -1 : 0; }
// No transfer should start after the associated device has detached.
int lidar_save_map(device_handle device, const char*, const char*, uint32_t) {
    event(device ? "stale_transfer" : "null_transfer");
    return -1;
}
// Record stream ownership.
int lidar_start_stream(device_handle, int, uint32_t&) { event("start"); return 0; }
// Interrupt the final initialization stage before any new stream exists.
int lidar_register_stream_callback(device_handle, lidar_data_callback_info_t info) {
    stream_slot = info;
    if (scenario == "signal_register") signal_handler(SIGTERM);
    return 0;
}
// Force a failed stop so subsequent cleanup still needs to run.
int lidar_stop_stream(device_handle, int) {
    event("stop");
    // An SDK may notify discovery during teardown. Don't deadlock its callback.
    lidar_device_info_t device{};
    lidar_device_callback(&device, false);
    return -1;
}
// A stream callback must not outlive its owner.
int lidar_unregister_stream_callback(device_handle) { event("unregister"); return 0; }
// Only close a locally opened device.
int lidar_close_device(device_handle) {
    event("close");
    if (scenario == "reentrant_close") {
        lidar_device_info_t device{};
        lidar_device_callback(&device, false);
        event("close_returned");
    }
    return 0;
}
// Release the local handle.
int lidar_destory_device(device_handle) {
    event("destroy");
    if (scenario == "reentrant_close") {
        // Waiting for a callback on another thread must also be safe.
        std::thread([]() {
            lidar_device_info_t device{};
            lidar_device_callback(&device, false);
        }).join();
        event("destroy_returned");
    }
    return 0;
}
// Release initialized SDK resources.
int lidar_system_deinit() {
    if (service_client.joinable()) service_client.join();
    event("deinit");
    return 0;
}
// Suppress SDK logging.
void lidar_log_set_level(lidar_log_level_e) {}
"""


@pytest.fixture(scope="module")
def driver(tmp_path_factory):
    """Compile in a disposable source tree with no vendor library or real aircraft assets."""
    root = tmp_path_factory.mktemp("odin_shutdown")
    source = Path(__file__).resolve().parents[2] / "drivers/odin/src/odin_ros_driver"
    package = root / "drivers/odin/src/odin_ros_driver"
    package.mkdir(parents=True)
    for name in ("src", "include", "srv"):
        shutil.copytree(source / name, package / name)
    shutil.copy(source / "package.xml", package)
    (package / "CMakeLists.txt").write_text((source / "CMakeLists.txt").read_text() + """
add_library(fake_sdk INTERFACE)
target_link_options(host_sdk_sample PRIVATE -Wl,--wrap=system -Wl,--wrap=kill)
""")
    main = package / "src/host_sdk_sample.cpp"
    body = main.read_text()
    body = body[:body.index("bool isUsb3OrHigher(")] + USB + body[body.index(
        "static bool convert_calib_to_cam_in_ex(", body.index("bool isUsbDevicePresent(")):]
    assert "popen(" not in body and "/sys/bus" not in body
    # Change connections just after the entry check, only in this disposable SDK build.
    guard = "if (connection != navigation_connection.load()) return;"
    assert guard in body
    body = body.replace(guard, guard + "\n    if (before_odometry_dispatch) before_odometry_dispatch();", 1)
    # Satisfy unrelated SDK setters with no-ops using their own declarations.
    api = (package / "include/lidar_api.h").read_text()
    stubs = {signature + " { return 0; }" for signature, name in
             re.findall(r"^ *(int (lidar_\w+)\([^;]*?\));", api, re.MULTILINE) if name + "(" not in SDK}
    main.write_text(body + SDK + "\n".join(sorted(stubs)))
    (root / "project_configuration.py").touch()
    profile = root / "config/aircraft/simulation"
    (profile / "odin").mkdir(parents=True)
    (profile / "odin/odom.yaml").write_text(
        "register_keys: {custom_map_mode: 0, senddepth: 0, sendreprojection: 0}\n")
    (profile / "odin_extrinsics.yaml").write_text(
        "/**:\n  ros__parameters: {pitch_cam: 0, odin_x: 0, odin_y: 0, odin_z: 0}\n")
    build = root / "build"
    subprocess.run(["cmake", "-S", package, "-B", build, "-DBUILD_SYSTEM=ROS2",
                    "-DLYD_HOST_API_LIB:STRING=fake_sdk", f"-DPython3_EXECUTABLE={sys.executable}"], check=True)
    subprocess.run(["cmake", "--build", build, "--target", "host_sdk_sample",
                    "odin_ros_driver__rosidl_typesupport_fastrtps_cpp",
                    "odin_ros_driver__rosidl_typesupport_introspection_cpp", "--parallel"], check=True)
    return build / "host_sdk_sample"


@pytest.fixture(scope="module")
def relocation_binaries(driver):
    """Only the relocation replay needs to compile both auxiliary ROS readers."""
    subprocess.run(["cmake", "--build", driver.parent, "--target", "pcd2depth_ros2_node",
                    "cloud_reprojection_ros2_node", "--parallel"], check=True)
    return driver.parent


@pytest.mark.parametrize("binary", ["host_sdk_sample", "pcd2depth_ros2_node", "cloud_reprojection_ros2_node"])
@pytest.mark.parametrize("profile", ["simulation", "other"])
def test_relocated_driver_reads_its_own_profile(relocation_binaries, tmp_path, binary, profile):
    """Keep the build checkout accessible. Only the relocated executable's project owns its files."""
    project = tmp_path / "relocated"
    destination = project / "drivers/odin/install/odin_ros_driver/lib/odin_ros_driver" / binary
    destination.parent.mkdir(parents=True)
    shutil.copy(relocation_binaries / binary, destination)
    (project / "project_configuration.py").touch()
    selected = project / "config/aircraft" / profile
    shutil.copytree(relocation_binaries.parent / "config/aircraft/simulation", selected)
    if profile != "simulation":
        (project / "config/aircraft.local.env").write_text(f"AIRCRAFT_ID={profile}")
    env = dict(os.environ, ODIN_TEST_CASE="waiting", ODIN_CALIB_DIR=str(tmp_path))
    env["LD_LIBRARY_PATH"] = os.pathsep.join([str(relocation_binaries), env["LD_LIBRARY_PATH"]])
    result = subprocess.run([destination], cwd=relocation_binaries, env=env, capture_output=True,
                            text=True, timeout=10)
    output = result.stdout + result.stderr
    assert result.returncode == 0, output
    assert str(selected / "odin/odom.yaml") in output
    assert str(relocation_binaries.parent / "config/aircraft") not in output
    if binary == "host_sdk_sample":
        assert str(selected / "odin_extrinsics.yaml") in output


def test_tf_requires_valid_payload_and_current_connection(driver, tmp_path):
    """Check actual map broadcasts and the driver's independently reported evidence age."""
    env = dict(os.environ, ODIN_TEST_CASE="tf", ODIN_CALIB_DIR=str(tmp_path))
    env["LD_LIBRARY_PATH"] = os.pathsep.join([str(driver.parent), env["LD_LIBRARY_PATH"]])
    result = subprocess.run([driver], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr
    readings = {}
    for name, refreshed, status in re.findall(r"^K7 (\w+) ([01]) (.+)$", result.stdout, re.M):
        readings[name] = (int(refreshed), json.loads(status))
    positions = [float(value) for value in re.findall(r"^MAP (.+)$", result.stdout, re.M)]
    print("K7", [(name, new, s["localized"]) for name, (new, s) in readings.items()], positions)
    assert list(readings) == ["unknown", "zero_rotation", "zero_stamp", "overflow", "compact", "full",
                              "duplicate", "out_of_order", "empty", "extra", "inflight", "retired",
                              "reconnected"]
    for name, (changed, status) in readings.items():
        assert status["connected"] and status["mode"] == "map"
        # Disconnect clears the previous evidence during the suspended callback.
        assert changed == (name in {"compact", "full", "inflight", "reconnected"})
        localized = name in {"compact", "full", "duplicate", "out_of_order", "empty", "extra", "reconnected"}
        assert status["localized"] == localized and (status["tf_age_seconds"] >= 0) == localized
    assert readings["compact"][1]["session_id"] != readings["reconnected"][1]["session_id"]
    assert readings["inflight"][1]["session_id"] == readings["reconnected"][1]["session_id"]
    assert positions == [4., 5., 9.]


def test_odometry_source_stamps_belong_to_one_channel_and_connection(driver, tmp_path):
    """Discard repeats before side effects, but admit good packets after faults and reconnects."""
    env = dict(os.environ, ODIN_TEST_CASE="odometry", ODIN_CALIB_DIR=str(tmp_path))
    env["LD_LIBRARY_PATH"] = os.pathsep.join([str(driver.parent), env["LD_LIBRARY_PATH"]])
    result = subprocess.run([driver], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr
    streams = {}
    for topic, child, x in re.findall(r"^ODOM (\S+) (\w+) (.+)$", result.stdout, re.M):
        streams.setdefault((topic, child), []).append(float(x))
    print("Odin reconnect", streams)
    assert streams == {("odin1/odometry", "fcu"): [1., 2., 3., 4., 5.],
                       ("odin1/odometry_imu", "imu"): [1., 2., 3., 4., 5.],
                       ("odin1/odometry_highfreq", "fcu"): [1., 2., 3., 4., 5.]}
    assert re.findall(r"^CENTER (.+)$", result.stdout, re.M) == ["5"]
    for channel in ("odometry", "odometry_highfreq"):
        assert f"Odin {channel} dropped" in result.stderr


def test_orphaned_driver_reaches_filesystem_root_without_reading_build_tree(driver, tmp_path):
    """Missing project ownership must fail without spinning or entering the SDK."""
    destination = tmp_path / driver.name
    shutil.copy(driver, destination)
    env = dict(os.environ, ODIN_TEST_CASE="waiting", ODIN_CALIB_DIR=str(tmp_path))
    env["LD_LIBRARY_PATH"] = os.pathsep.join([str(driver.parent), env["LD_LIBRARY_PATH"]])
    result = subprocess.run([destination], cwd=driver.parent, env=env, capture_output=True,
                            text=True, timeout=10)
    assert result.returncode > 0 and "Project configuration root not found" in result.stderr
    assert "SDK:init" not in result.stderr


def test_missing_compiled_source_package_does_not_loop_at_root(driver, tmp_path):
    """A synthetic installation remains usable when its compile-time source no longer exists."""
    env = dict(os.environ, ODIN_TEST_CASE="waiting", ODIN_CALIB_DIR=str(tmp_path))
    env["LD_LIBRARY_PATH"] = os.pathsep.join([str(driver.parent), env["LD_LIBRARY_PATH"]])
    source = driver.parent.parent / "drivers/odin/src/odin_ros_driver"
    moved = source.rename(tmp_path / "old-source")
    try:
        result = subprocess.run([driver], cwd=tmp_path, env=env, capture_output=True,
                                text=True, timeout=5)
    finally:
        moved.rename(source)
    assert result.returncode == 0 and "SDK:init" in result.stderr


@pytest.mark.parametrize(("scenario", "expected"), [
    ("init_error", "init"),
    ("usb2", "init callback_returned deinit"),
    ("probe_error", "init callback_returned deinit"),
    ("signal_probe", "init callback_returned deinit"),
    ("signal_register", "init create callback_returned unregister close destroy deinit"),
    ("unreadable", "init create callback_returned destroy deinit"),
    ("obsolete", "init create callback_returned destroy deinit"),
    ("busy", "init create callback_returned destroy deinit"),
    ("waiting", "init callback_returned deinit"),
    ("detached", "init create start callback_returned deinit"),
    ("reconnect_busy", "init create start create callback_returned destroy deinit"),
    ("detach_command", "init create start detached callback_returned deinit"),
    ("detach_service", "init create start callback_returned detach_ae services_returned deinit"),
    ("reentrant_close", "init create close close_returned destroy destroy_returned callback_returned deinit"),
    ("stream", "init create start callback_returned stop unregister close destroy deinit"),
])
def test_local_shutdown(driver, tmp_path, scenario, expected):
    """Repeated signals and callback errors must converge on one main-thread cleanup."""
    env = dict(os.environ, ODIN_TEST_CASE=scenario, ODIN_CALIB_DIR=str(tmp_path))
    env["LD_LIBRARY_PATH"] = os.pathsep.join([str(driver.parent), env["LD_LIBRARY_PATH"]])
    result = subprocess.run([driver], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=15)
    assert re.findall(r"SDK:([^\n]+)", result.stderr) == expected.split(), result.stderr
    if scenario in {"stream", "waiting", "detached", "signal_probe", "signal_register",
                    "detach_command", "detach_service", "reentrant_close"}:
        assert result.returncode == 0, result.stderr
    else:
        assert result.returncode > 0, result.stderr
