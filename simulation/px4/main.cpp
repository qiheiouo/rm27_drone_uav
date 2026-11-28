#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "sitl_nav.h"

#include <array>
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <limits>
#include <locale>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace {
using namespace std::chrono;

#ifdef _WIN32
using Fd = SOCKET;
using AddressLength = int;
constexpr Fd invalid_fd = INVALID_SOCKET;
void close_socket(Fd fd) { closesocket(fd); }
#else
using Fd = int;
using AddressLength = socklen_t;
constexpr Fd invalid_fd = -1;
void close_socket(Fd fd) { close(fd); }
#endif

volatile std::sig_atomic_t interrupted = 0;
void interrupt(int) { interrupted = 1; }

class LoopbackSocket {
public:
    explicit LoopbackSocket(std::uint16_t port)
    {
        fd_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (fd_ == invalid_fd) throw std::runtime_error("UDP socket creation failed");
        sockaddr_in local{};
        local.sin_family = AF_INET;
        local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        local.sin_port = htons(port);
#ifdef _WIN32
        u_long enabled = 1;
        const bool nonblocking = ioctlsocket(fd_, FIONBIO, &enabled) == 0;
#else
        const bool nonblocking = fcntl(fd_, F_SETFL, O_NONBLOCK) == 0;
#endif
        if (!nonblocking || bind(fd_, reinterpret_cast<const sockaddr *>(&local), sizeof(local)) != 0) {
            close_socket(fd_);
            throw std::runtime_error("cannot bind loopback UDP port " + std::to_string(port));
        }
    }
    ~LoopbackSocket() { close_socket(fd_); }
    LoopbackSocket(const LoopbackSocket &) = delete;
    LoopbackSocket &operator=(const LoopbackSocket &) = delete;

    int receive(char *buffer, int capacity, sockaddr_in &peer) const
    {
        AddressLength size = sizeof(peer);
        const auto count = recvfrom(fd_, buffer, capacity, 0, reinterpret_cast<sockaddr *>(&peer), &size);
        return peer.sin_addr.s_addr == htonl(INADDR_LOOPBACK) ? static_cast<int>(count) : -1;
    }

    bool send(const mavlink_message_t &message, const sockaddr_in &peer) const
    {
        std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
        const auto count = mavlink_msg_to_send_buffer(bytes.data(), &message);
        return sendto(fd_, reinterpret_cast<const char *>(bytes.data()), count, 0,
                      reinterpret_cast<const sockaddr *>(&peer), sizeof(peer)) == count;
    }

private:
    Fd fd_{invalid_fd};
};

struct Options {
    std::uint16_t port{14540};
    std::uint16_t speed_port{14660};
    std::uint32_t duration{90000};
    WaypointQueue waypoints{};
    std::string log{"nav.csv"};
    bool fly{}, external{};
};

unsigned number(const std::string &input, unsigned maximum)
{
    std::size_t length{};
    const auto value = std::stoul(input, &length);
    if (length != input.size() || value == 0 || value > maximum) {
        throw std::runtime_error("invalid numeric argument: " + input);
    }
    return static_cast<unsigned>(value);
}

float coordinate(const std::string &input)
{
    std::size_t length{};
    const auto value = std::stof(input, &length);
    if (length != input.size() || !std::isfinite(value)) throw std::runtime_error("invalid waypoint");
    return value;
}

Options parse(int argc, char **argv)
{
    Options options;
    const auto next = [&](int &index) -> std::string {
        if (++index >= argc) throw std::runtime_error("missing option value");
        return argv[index];
    };
    for (int index = 1; index < argc; ++index) {
        const std::string key = argv[index];
        if (key == "--fly") options.fly = true;
        else if (key == "--log") options.log = next(index);
        else if (key == "--port") options.port = static_cast<std::uint16_t>(number(next(index), 65535));
        else if (key == "--speed-port") options.speed_port = static_cast<std::uint16_t>(number(next(index), 65535));
        else if (key == "--duration-s") options.duration = 1000 * number(next(index), 3600);
        else if (key == "--waypoint") {
            const Vec3f waypoint{coordinate(next(index)), coordinate(next(index)), coordinate(next(index))};
            if (std::abs(waypoint.x) > 1.4f || std::abs(waypoint.y) > 1.4f ||
                waypoint.z < 0.65f || waypoint.z > 1.25f ||
                wq_push(&options.waypoints, waypoint, 0.0f) < 0) {
                throw std::runtime_error("waypoint outside test configuration or too many waypoints");
            }
        } else if (key == "--scenario") {
            const auto scenario = next(index);
            if (scenario != "waypoint" && scenario != "velocity") throw std::runtime_error("invalid scenario");
            options.external = scenario == "velocity";
        } else {
            throw std::runtime_error("unknown option: " + key);
        }
    }
    if (options.port == options.speed_port) throw std::runtime_error("UDP ports must be different");
    if (!options.waypoints.count) wq_push(&options.waypoints, {0.9f, 0.0f, 0.9f}, 0.0f);
    return options;
}

void request_streams(const LoopbackSocket &socket, const sockaddr_in &peer,
                     const Px4MavlinkAdapter &protocol)
{
    constexpr std::pair<std::uint32_t, int> streams[] = {
        {MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20000},
        {MAVLINK_MSG_ID_ATTITUDE_QUATERNION, 20000},
        {MAVLINK_MSG_ID_ESTIMATOR_STATUS, 100000},
        {MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 200000},
        {MAVLINK_MSG_ID_OPTICAL_FLOW_RAD, 100000},
        {MAVLINK_MSG_ID_DISTANCE_SENSOR, 100000},
    };
    for (const auto &stream : streams) {
        mavlink_message_t message{};
        if (px4_mavlink_make_message_interval_request(&protocol, stream.first, stream.second, &message)) {
            socket.send(message, peer);
        }
    }
}

int run(const Options &options)
{
    const LoopbackSocket flight(options.port);
    const LoopbackSocket source(options.speed_port);
    sitl::Telemetry telemetry;
    sitl::Navigation navigation(options.fly, options.external, options.waypoints);
    sitl::ExternalSpeed external;
    std::ofstream log(options.log);
    if (!log) throw std::runtime_error("cannot create " + options.log);
    log.imbue(std::locale::classic());
    log << "unix_ms,elapsed_ms,stage,source,mode,link,state_valid,position_age_ms,armed,landed,"
           "estimator_flags,flow,range_m,east,north,up,yaw,ve,vn,vu,cmd_ve,cmd_vn,cmd_vu,"
           "target_e,target_n,target_u,ack_command,ack_result,event\n";

    std::optional<sockaddr_in> peer;
    std::optional<std::uint32_t> last_request;
    std::optional<std::uint32_t> fault_at;
    sitl::Request requested = sitl::Request::None;
    sitl::Stage previous_stage = sitl::Stage::Waiting;
    std::uint32_t heartbeat_at = 0, streams_at = 0, log_at = 0;
    bool observed = false;
    bool observed_armed = false;
    const auto start = steady_clock::now();
    auto next_tick = start;
    std::cout << "PX4 SITL on 127.0.0.1:" << options.port
              << ", external demo on 127.0.0.1:" << options.speed_port << '\n';
    for (;;) {
        const auto now = static_cast<std::uint32_t>(duration_cast<milliseconds>(steady_clock::now() - start).count());
        const auto wall = static_cast<std::uint64_t>(duration_cast<milliseconds>(
            system_clock::now().time_since_epoch()).count());
        std::array<char, 2048> buffer{};
        for (int batch = 0; batch < 64; ++batch) {
            sockaddr_in sender{};
            const int count = flight.receive(buffer.data(), static_cast<int>(buffer.size()), sender);
            if (count < 0) break;
            if (peer && peer->sin_port != sender.sin_port) continue;
            mavlink_message_t frame{}, message{};
            mavlink_status_t parser{}, status{};
            for (int i = 0; i < count; ++i) {
                if (mavlink_frame_char_buffer(&frame, &parser, static_cast<std::uint8_t>(buffer[i]),
                                             &message, &status) == MAVLINK_FRAMING_OK &&
                    telemetry.ingest(message, now) && message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                    peer = sender;
                }
            }
        }
        for (int batch = 0; batch < 32; ++batch) {
            sockaddr_in sender{};
            const int count = source.receive(buffer.data(), 129, sender);
            if (count < 0) break;
            if (count <= 128) external.receive(std::string_view(buffer.data(), count), wall, now);
        }
        const auto vehicle = telemetry.read(now);
        observed = observed || vehicle.valid;
        observed_armed = observed_armed || (vehicle.feedback.link_active && vehicle.feedback.armed);
        if (peer && now >= streams_at && vehicle.feedback.link_active) {
            request_streams(flight, *peer, telemetry.protocol());
            streams_at = now + 5000;
        }
        if (peer && now >= heartbeat_at && vehicle.feedback.link_active) {
            mavlink_message_t message{};
            if (px4_mavlink_make_heartbeat(&telemetry.protocol(), &message)) flight.send(message, *peer);
            heartbeat_at = now + 1000;
        }

        const bool finished = interrupted || now >= options.duration;
        if (finished && options.fly) navigation.stop(interrupted ? "interrupted" : "session_timeout");
        auto decision = navigation.step(now, vehicle, external);
        if (peer && decision.output != sitl::Output::None) {
            const auto message = telemetry.setpoint(decision, now);
            if (!message || !flight.send(*message, *peer)) {
                navigation.stop("setpoint_send_failed");
                decision = {};
            }
        }
        if (peer && navigation.stage() != sitl::Stage::Fault && decision.request != sitl::Request::None &&
            (decision.request != requested || !last_request || now - *last_request >= 1000)) {
            mavlink_message_t message{};
            if (sitl::pack_request(telemetry.protocol(), decision.request, message) && flight.send(message, *peer)) {
                last_request = now;
                requested = decision.request;
            }
        }

        const auto stage = navigation.stage();
        if (now >= log_at || stage != previous_stage || finished) {
            const auto &state = vehicle.state;
            const auto invalid = std::numeric_limits<float>::quiet_NaN();
            const auto pos = vehicle.valid ? state.position_m : Vec3f{invalid, invalid, invalid};
            const auto velocity = vehicle.valid ? state.velocity_mps : Vec3f{invalid, invalid, invalid};
            const auto speed = decision.output == sitl::Output::Velocity ? decision.target : Vec3f{invalid, invalid, invalid};
            const auto target = decision.output == sitl::Output::Position ? decision.target : Vec3f{invalid, invalid, invalid};
            const auto &feedback = vehicle.feedback;
            log << wall << ',' << now << ',' << sitl::stage_name(stage) << ',' << sitl::output_name(decision.output)
                << ',' << sitl::mode_name(vehicle) << ',' << int(feedback.link_active) << ',' << vehicle.valid
                << ',' << (vehicle.valid ? int(vehicle.age_ms) : -1) << ',' << int(feedback.armed)
                << ',' << (vehicle.landed_fresh ? int(feedback.landed_state) : -1)
                << ',' << telemetry.protocol().estimator_flags << ',' << telemetry.flow(now)
                << ',' << telemetry.range(now).value_or(invalid)
                << ',' << pos.x << ',' << pos.y << ',' << pos.z
                << ',' << (vehicle.valid ? quat_to_yaw(state.attitude_body_to_nav) : invalid)
                << ',' << velocity.x << ',' << velocity.y << ',' << velocity.z
                << ',' << speed.x << ',' << speed.y << ',' << speed.z
                << ',' << target.x << ',' << target.y << ',' << target.z
                << ',' << feedback.last_command_ack << ',' << int(feedback.last_command_result)
                << ',' << navigation.event() << '\n' << std::flush;
            if (!log) throw std::runtime_error("navigation CSV write failed");
            log_at = now + 100;
        }
        if (stage != previous_stage) {
            std::cout << sitl::stage_name(stage) << "  " << navigation.event() << '\n' << std::flush;
            previous_stage = stage;
        }
        if (stage == sitl::Stage::Done) return 0;
        if (stage == sitl::Stage::Fault) {
            if (!fault_at) fault_at = now;
            const bool safely_stopped = vehicle.landed_fresh && !vehicle.feedback.armed &&
                                        vehicle.feedback.landed_state == MAV_LANDED_STATE_ON_GROUND;
            if (finished || !observed_armed || safely_stopped || now - *fault_at >= 6000) return 2;
        }
        if (finished) return observed ? 0 : 3;
        next_tick += milliseconds(10);
        const auto after_work = steady_clock::now();
        if (next_tick < after_work) next_tick = after_work;
        std::this_thread::sleep_until(next_tick);
    }
}
}

int main(int argc, char **argv)
{
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        std::cout << "nav_sitl [--fly] [--scenario waypoint|velocity] [--waypoint E N U]...\n"
                     "         [--port 14540] [--speed-port 14660] [--duration-s 90] [--log nav.csv]\n"
                     "Loopback UDP for local simulation. Default is observe-only.\n";
        return 0;
    }
#ifdef _WIN32
    WSADATA winsock{};
    if (WSAStartup(MAKEWORD(2, 2), &winsock) != 0) return 1;
#endif
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
    int result = 1;
    try {
        result = run(parse(argc, argv));
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
    }
#ifdef _WIN32
    WSACleanup();
#endif
    return result;
}
