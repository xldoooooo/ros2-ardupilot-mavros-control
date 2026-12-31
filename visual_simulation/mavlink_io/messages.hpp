// MAVLink dialect boundary for the secondary ArduCopter SITL link.
// Only generated message types know payload layout, padding and extension fields.

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>

#include <mavconn/interface.hpp>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace sitl {
namespace py = pybind11;
namespace msg = mavlink::common::msg;
using mavlink::minimal::msg::HEARTBEAT;
using mavlink::ardupilotmega::msg::ESC_TELEMETRY_1_TO_4;
using Frame = mavlink::mavlink_message_t;
using Command = mavlink::common::MAV_CMD;

// This namespace has exactly one simulated autopilot. Never learn a target from traffic.
constexpr uint8_t system_id = 1;
constexpr uint8_t component_id = 1;

inline bool observed(uint32_t id) {
    return id == HEARTBEAT::MSG_ID || id == msg::SYS_STATUS::MSG_ID ||
           id == msg::SERVO_OUTPUT_RAW::MSG_ID || id == ESC_TELEMETRY_1_TO_4::MSG_ID ||
           id == msg::SIM_STATE::MSG_ID || id == msg::STATUSTEXT::MSG_ID ||
           id == msg::PARAM_VALUE::MSG_ID || id == msg::GPS_GLOBAL_ORIGIN::MSG_ID;
}

template <typename Message>
Message unpack(const Frame &frame) {
    mavlink::MsgMap map(&frame);
    Message value{};
    value.deserialize(map);
    return value;
}

// Preserve the existing sim_state recording schema, including MAVLink 2 extensions.
inline py::dict sim_state(const msg::SIM_STATE &s) {
    using namespace pybind11::literals;
    return py::dict(
        "mavpackettype"_a = s.NAME, "q1"_a = s.q1, "q2"_a = s.q2, "q3"_a = s.q3, "q4"_a = s.q4,
        "roll"_a = s.roll, "pitch"_a = s.pitch, "yaw"_a = s.yaw,
        "xacc"_a = s.xacc, "yacc"_a = s.yacc, "zacc"_a = s.zacc,
        "xgyro"_a = s.xgyro, "ygyro"_a = s.ygyro, "zgyro"_a = s.zgyro,
        "lat"_a = s.lat, "lon"_a = s.lon, "alt"_a = s.alt,
        "std_dev_horz"_a = s.std_dev_horz, "std_dev_vert"_a = s.std_dev_vert,
        "vn"_a = s.vn, "ve"_a = s.ve, "vd"_a = s.vd, "lat_int"_a = s.lat_int, "lon_int"_a = s.lon_int);
}

// A non-UTF-8 diagnostic must not take down the telemetry thread.
template <size_t N>
py::str text(const std::array<char, N> &field) {
    return py::bytes(mavlink::to_string(field)).attr("decode")("utf-8", "replace");
}

// Called only by the Python consumer, never on the libmavconn I/O thread.
inline void decode(py::list &out, int64_t ns, const Frame &frame) {
    switch (frame.msgid) {
    case HEARTBEAT::MSG_ID: {
        const auto h = unpack<HEARTBEAT>(frame);
        if (frame.sysid != system_id || frame.compid != component_id ||
            h.type != static_cast<uint8_t>(mavlink::minimal::MAV_TYPE::QUADROTOR) ||
            h.autopilot != static_cast<uint8_t>(mavlink::minimal::MAV_AUTOPILOT::ARDUPILOTMEGA)) {
            throw std::runtime_error("SITL 心跳来源与本地 ArduCopter 不一致 · " +
                std::to_string(frame.sysid) + "/" + std::to_string(frame.compid) +
                " type=" + std::to_string(h.type) + " autopilot=" + std::to_string(h.autopilot));
        }
        out.append(py::make_tuple(ns, h.NAME, py::make_tuple(h.type, h.autopilot)));
        break;
    }
    case msg::SYS_STATUS::MSG_ID: {
        const auto s = unpack<msg::SYS_STATUS>(frame);
        constexpr auto prearm = static_cast<uint32_t>(mavlink::common::MAV_SYS_STATUS_SENSOR::PREARM_CHECK);
        const bool ok = s.onboard_control_sensors_enabled & s.onboard_control_sensors_health & prearm;
        out.append(py::make_tuple(ns, s.NAME, ok));
        break;
    }
    case msg::SERVO_OUTPUT_RAW::MSG_ID: {
        const auto s = unpack<msg::SERVO_OUTPUT_RAW>(frame);
        if (s.port == 0) {
            const std::array pwm{s.servo1_raw, s.servo2_raw, s.servo3_raw, s.servo4_raw};
            out.append(py::make_tuple(ns, s.NAME, pwm));
        }
        break;
    }
    case ESC_TELEMETRY_1_TO_4::MSG_ID: {
        const auto e = unpack<ESC_TELEMETRY_1_TO_4>(frame);
        out.append(py::make_tuple(ns, e.NAME, e.rpm));
        break;
    }
    case msg::SIM_STATE::MSG_ID: {
        const auto s = unpack<msg::SIM_STATE>(frame);
        out.append(py::make_tuple(ns, s.NAME, sim_state(s)));
        break;
    }
    case msg::STATUSTEXT::MSG_ID: {
        const auto s = unpack<msg::STATUSTEXT>(frame);
        out.append(py::make_tuple(ns, s.NAME, text(s.text)));
        break;
    }
    case msg::PARAM_VALUE::MSG_ID: {
        const auto p = unpack<msg::PARAM_VALUE>(frame);
        out.append(py::make_tuple(ns, p.NAME, py::make_tuple(text(p.param_id), p.param_value)));
        break;
    }
    case msg::GPS_GLOBAL_ORIGIN::MSG_ID: {
        const auto p = unpack<msg::GPS_GLOBAL_ORIGIN>(frame);
        out.append(py::make_tuple(ns, p.NAME, std::array{p.latitude, p.longitude, p.altitude}));
        break;
    }
    }
}

// Do not expose a general COMMAND_LONG or arbitrary parameter writes to Python.
inline msg::COMMAND_LONG command(Command code, uint32_t id, float interval_us = 0) {
    msg::COMMAND_LONG m{};
    m.target_system = system_id;
    m.target_component = component_id;
    m.command = static_cast<uint16_t>(code);
    m.param1 = static_cast<float>(id);
    m.param2 = interval_us;
    return m;
}

inline msg::PARAM_REQUEST_READ read_request(const std::string &name) {
    msg::PARAM_REQUEST_READ m{};
    if (name.empty() || name.size() > m.param_id.size() || name.find('\0') != std::string::npos) {
        throw std::invalid_argument("MAVLink 参数名必须为 1 到 16 字节且不含 NUL");
    }
    m.target_system = system_id;
    m.target_component = component_id;
    m.param_index = -1;
    std::copy(name.begin(), name.end(), m.param_id.begin());
    return m;
}

inline msg::PARAM_SET parameter(const std::string &name, float value) {
    msg::PARAM_SET m{};
    m.target_system = system_id;
    m.target_component = component_id;
    mavlink::set_string(m.param_id, name);
    m.param_value = value;
    m.param_type = static_cast<uint8_t>(mavlink::common::MAV_PARAM_TYPE::REAL32);
    return m;
}
}  // namespace sitl
