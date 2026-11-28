#ifndef SITL_NAV_H
#define SITL_NAV_H

#include <cstdint>
#include <optional>
#include <string_view>

#include "px4_mavlink_adapter.h"
#include "waypoint.h"

namespace sitl {

enum class Stage { Waiting, Starting, Takeoff, Waypoint, Hold, External, Landing, Done, Fault };
enum class Output { None, Position, Velocity };
enum class Request { None, Offboard, Arm, Land };

struct Vehicle {
    FlightState state{};
    Px4VehicleFeedback feedback{};
    std::uint32_t age_ms{};
    bool valid{};
    bool landed_fresh{};
};

struct Decision {
    Output output{Output::None};
    Request request{Request::None};
    Vec3f target{};
    float yaw{};
};

class Telemetry {
public:
    Telemetry();
    bool ingest(const mavlink_message_t &message, std::uint32_t now);
    Vehicle read(std::uint32_t now);
    const Px4MavlinkAdapter &protocol() const { return adapter_; }
    const char *flow(std::uint32_t now) const;
    std::optional<float> range(std::uint32_t now) const;
    std::optional<mavlink_message_t> setpoint(const Decision &decision, std::uint32_t now) const;

private:
    Px4MavlinkAdapter adapter_{};
    std::optional<std::uint32_t> attitude_boot_, landed_at_, flow_at_, range_at_;
    std::optional<std::uint64_t> estimator_boot_, flow_boot_;
    const char *flow_status_{"no_samples"};
    float range_m_{};
};

struct ExternalSpeed {
    Vec3f velocity{};
    bool valid{};
    std::uint64_t sent_ms{};
    std::uint32_t received_ms{};
    std::uint32_t ttl_ms{};

    bool receive(std::string_view packet, std::uint64_t wall_ms, std::uint32_t now);
    bool fresh(std::uint32_t now) const;
};

class Navigation {
public:
    Navigation(bool fly, bool external_demo, const WaypointQueue &waypoints);
    Decision step(std::uint32_t now, const Vehicle &vehicle, const ExternalSpeed &external);
    Stage stage() const { return stage_; }
    const char *event() const { return event_; }
    void stop(const char *reason);

private:
    void enter(Stage stage, std::uint32_t now, const char *event);
    Stage stage_{Stage::Waiting};
    const char *event_{"waiting_for_px4"};
    bool fly_, external_demo_;
    bool route_completed_{};
    Vec3f origin_{}, hold_{};
    float yaw_{};
    WaypointQueue route_{};
    std::uint32_t entered_{}, hold_started_{};
    std::uint64_t external_after_{};
};

const char *stage_name(Stage stage);
const char *output_name(Output output);
const char *mode_name(const Vehicle &vehicle);
bool pack_request(const Px4MavlinkAdapter &adapter, Request request, mavlink_message_t &message);

}
#endif
