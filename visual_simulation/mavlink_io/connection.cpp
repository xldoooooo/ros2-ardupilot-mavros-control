// A synchronous libmavconn link for the single SITL reader. The same owner performs
// TCP I/O, parsing and shutdown. There is no independent ASIO task holding the link alive.

#include "messages.hpp"

#include <mavconn/msgbuffer.hpp>

#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <mutex>
#include <system_error>
#include <vector>

namespace sitl {
struct Sample {
    int64_t arrival_ns;
    Frame frame;
};

class Connection final : private mavconn::MAVConnInterface {
    const uint16_t port;
    int fd = -1;
    // receive() releases the GIL. Never reacquire it while holding this lock.
    std::mutex io;
    std::vector<Sample> pending;
    size_t bad_frames = 0;
    size_t foreign = 0;
    size_t peak = 0;

    void connect(const ReceivedCb &received, const ClosedCb &closed) override {
        message_received_cb = received;
        port_closed_cb = closed;
        sockaddr_in server{};
        server.sin_family = AF_INET;
        server.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        server.sin_port = htons(port);
        fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
        if (fd < 0) {
            fail(errno);
        }
        // Keep paired parameter writes from waiting for the next telemetry packet's TCP ACK.
        const int no_delay = 1;
        if (::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &no_delay, sizeof(no_delay)) < 0 ||
            ::connect(fd, reinterpret_cast<sockaddr *>(&server), sizeof(server)) < 0) {
            fail(errno);
        }
    }

    bool is_open() override { return fd >= 0; }

    void disconnect() {
        if (is_open()) {
            ::close(fd);
            fd = -1;
            if (port_closed_cb) {
                port_closed_cb();
            }
        }
    }

    [[noreturn]] void fail(int error) {
        disconnect();
        if (error) {
            throw std::system_error(error, std::generic_category(), "SITL 遥测连接失败或已断开");
        }
        throw std::runtime_error("SITL 遥测连接已断开");
    }

    // libmavconn delivers invalid frames too. This private, unsigned link has no signing key.
    void accept_frame(const Frame &frame, mavconn::Framing status) {
        using namespace std::chrono;
        if (status != mavconn::Framing::ok || frame.incompat_flags != 0 || frame.len == 0) {
            ++bad_frames;
            return;
        }
        if (!observed(frame.msgid)) {
            return;
        }
        // ArduPilot forwards companion heartbeats (MAVROS 1/191) onto this link.
        if (frame.compid != component_id || (frame.sysid != system_id && frame.msgid != HEARTBEAT::MSG_ID)) {
            ++foreign;
            return;
        }
        const auto ns = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
        pending.push_back({ns, frame});
    }

    // One bounded batch per poll. TCP backpressure retains additional data at the sender.
    void read_batch() {
        if (!is_open()) {
            fail(0);
        }
        pollfd event{fd, POLLIN, 0};
        const int ready = ::poll(&event, 1, 5);  // Wake for parameter polls and pending shove requests.
        if (ready == 0 || (ready < 0 && errno == EINTR)) {
            return;
        }
        if (ready < 0) {
            fail(errno);
        }
        std::array<uint8_t, 16384> buffer;
        const ssize_t count = ::recv(fd, buffer.data(), buffer.size(), MSG_DONTWAIT);
        if (count < 0 && (errno == EINTR || errno == EAGAIN)) {
            return;
        }
        if (count <= 0) {
            fail(count == 0 ? 0 : errno);
        }
        parse_buffer("sitl", buffer.data(), buffer.size(), static_cast<size_t>(count));
        peak = std::max(peak, pending.size());
    }

    // Bound writes as well. A failed partial frame terminates this stream before another send.
    void send_bytes(const uint8_t *data, size_t length) override {
        if (!is_open()) {
            fail(0);
        }
        while (length) {
            const auto count = ::send(fd, data, length, MSG_NOSIGNAL | MSG_DONTWAIT);
            if (count < 0 && errno == EINTR) {
                continue;
            }
            if (count <= 0) {
                fail(count == 0 ? 0 : errno);
            }
            data += count;
            length -= static_cast<size_t>(count);
            iostat_tx_add(static_cast<size_t>(count));
        }
    }

    void send_message(const Frame *frame) override {
        const mavconn::MsgBuffer wire(frame);
        send_bytes(wire.data, wire.len);
    }

    void send_message(const mavlink::Message &message, uint8_t source) override {
        const mavconn::MsgBuffer wire(message, get_status_p(), sys_id, source);
        send_bytes(wire.data, wire.len);
    }

    void send(const mavlink::Message &message) {
        std::lock_guard lock(io);
        send_message(message, comp_id);
    }

public:
    explicit Connection(uint16_t port) : MAVConnInterface(255, 0), port(port) {
        set_protocol_version(mavconn::Protocol::V20);
        connect([this](const Frame *frame, mavconn::Framing status) { accept_frame(*frame, status); }, {});
    }

    ~Connection() { disconnect(); }

    void close() override {
        std::lock_guard lock(io);
        disconnect();
    }

    // libmavconn handles stream reassembly and CRC outside Python, including split packets.
    py::list receive() {
        std::vector<Sample> batch;
        {
            py::gil_scoped_release release;
            std::lock_guard lock(io);
            read_batch();
            batch.swap(pending);
        }
        py::list result;
        for (const auto &sample : batch) {
            decode(result, sample.arrival_ns, sample.frame);
        }
        return result;
    }

    py::dict stats() {
        using namespace pybind11::literals;
        std::lock_guard lock(io);
        return py::dict("bad_frames"_a = bad_frames, "foreign"_a = foreign, "peak"_a = peak);
    }

    // Simulation truth and optional propeller telemetry at 100 Hz, pre-arm status at 4 Hz.
    void subscribe(bool motors) {
        if (motors) {
            send(command(Command::SET_MESSAGE_INTERVAL, msg::SERVO_OUTPUT_RAW::MSG_ID, 10000));
            send(command(Command::SET_MESSAGE_INTERVAL, ESC_TELEMETRY_1_TO_4::MSG_ID, 10000));
        }
        send(command(Command::SET_MESSAGE_INTERVAL, msg::SIM_STATE::MSG_ID, 10000));
        send(command(Command::SET_MESSAGE_INTERVAL, msg::SYS_STATUS::MSG_ID, 250000));
    }

    void read_parameter(const std::string &name) { send(read_request(name)); }

    // GPS is disabled. Set the simulated clock and origin, then ask for independent readback.
    void set_origin(uint64_t unix_us, int32_t latitude, int32_t longitude, int32_t altitude) {
        msg::SYSTEM_TIME clock{};
        clock.time_unix_usec = unix_us;
        send(clock);
        msg::SET_GPS_GLOBAL_ORIGIN origin{};
        origin.target_system = system_id;
        origin.latitude = latitude;
        origin.longitude = longitude;
        origin.altitude = altitude;
        send(origin);
        send(command(Command::REQUEST_MESSAGE, msg::GPS_GLOBAL_ORIGIN::MSG_ID));
    }

    void set_shove(float acceleration_y, uint32_t duration_ms) {
        if (!std::isfinite(acceleration_y)) {
            throw std::invalid_argument("SITL 受力必须为有限值");
        }
        send(parameter("SIM_SHOVE_Y", acceleration_y));
        send(parameter("SIM_SHOVE_TIME", static_cast<float>(duration_ms)));
    }
};
}  // namespace sitl

PYBIND11_MODULE(_sitl_mavlink, m) {
    using sitl::Connection;
    pybind11::class_<Connection>(m, "Connection")
        .def(pybind11::init<uint16_t>())
        .def("close", &Connection::close)
        .def("receive", &Connection::receive)
        .def("stats", &Connection::stats)
        .def("subscribe", &Connection::subscribe)
        .def("read_parameter", &Connection::read_parameter)
        .def("set_origin", &Connection::set_origin)
        .def("set_shove", &Connection::set_shove);
}
