#include "sitl_nav.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <locale>
#include <sstream>
#include <string>

namespace sitl {
namespace {
constexpr std::uint32_t state_ttl = 400;
constexpr std::uint32_t feedback_ttl = 1500;
constexpr std::uint32_t external_ttl = 300;
constexpr float takeoff_height = 0.9f;
constexpr Vec3f lower{-2.0f, -2.0f, 0.5f};
constexpr Vec3f upper{2.0f, 2.0f, 1.4f};

template <typename T>
bool newer(T sample, T previous)
{
    const T advance = sample - previous;
    return advance != 0 && advance <= std::numeric_limits<T>::max() / 2;
}

bool fresh_at(std::optional<std::uint32_t> stamp, std::uint32_t now, std::uint32_t ttl)
{
    return stamp && now - *stamp <= ttl;
}

bool outside_box(Vec3f position)
{
    return std::abs(position.x) > 2.3f || std::abs(position.y) > 2.3f ||
           position.z > 1.65f || position.z < -0.3f;
}

Vec3f bounded_velocity(Vec3f command, Vec3f relative, float yaw)
{
    const float cosine = std::cos(yaw);
    const float sine = std::sin(yaw);
    const Vec3f enu{cosine * command.x - sine * command.y,
                    sine * command.x + cosine * command.y, command.z};
    const Vec3f limited = vec3_clamp_norm(enu, 0.35f);
    // Reduce outward velocity over the last second of travel to the boundary.
    const auto axis = [](float speed, float coordinate, float lo, float hi) {
        return std::clamp(speed, std::min(0.0f, lo - coordinate),
                          std::max(0.0f, hi - coordinate));
    };
    return {axis(limited.x, relative.x, lower.x, upper.x),
            axis(limited.y, relative.y, lower.y, upper.y),
            axis(limited.z, relative.z, lower.z, upper.z)};
}
}

Telemetry::Telemetry()
{
    Px4MavlinkConfig cfg{};
    px4_mavlink_config_default(&cfg);
    cfg.state_timeout_ms = state_ttl;
    cfg.sitl_allow_disarmed_prestream = 1;
    px4_mavlink_init(&adapter_, &cfg);
}

bool Telemetry::ingest(const mavlink_message_t &message, std::uint32_t now)
{
    if (message.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        return px4_mavlink_ingest(&adapter_, &message, now) == PX4_MAVLINK_ACCEPTED;
    }
    if (!adapter_.feedback.px4_detected || message.sysid != adapter_.feedback.target_system_id ||
        message.compid != adapter_.feedback.target_component_id) {
        return false;
    }

    switch (message.msgid) {
    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
        mavlink_local_position_ned_t position{};
        mavlink_msg_local_position_ned_decode(&message, &position);
        if (adapter_.position_seen && !newer(position.time_boot_ms, adapter_.last_position_boot_ms)) {
            return false;
        }
        break;
    }
    case MAVLINK_MSG_ID_ATTITUDE_QUATERNION: {
        mavlink_attitude_quaternion_t attitude{};
        mavlink_msg_attitude_quaternion_decode(&message, &attitude);
        if (attitude_boot_ && !newer(attitude.time_boot_ms, *attitude_boot_)) {
            return false;
        }
        if (px4_mavlink_ingest(&adapter_, &message, now) != PX4_MAVLINK_ACCEPTED) {
            return false;
        }
        attitude_boot_ = attitude.time_boot_ms;
        return true;
    }
    case MAVLINK_MSG_ID_ESTIMATOR_STATUS: {
        mavlink_estimator_status_t estimator{};
        mavlink_msg_estimator_status_decode(&message, &estimator);
        if (estimator_boot_ && !newer(estimator.time_usec, *estimator_boot_)) {
            return false;
        }
        estimator_boot_ = estimator.time_usec;
        break;
    }
    case MAVLINK_MSG_ID_EXTENDED_SYS_STATE:
        landed_at_ = now;
        break;
    case MAVLINK_MSG_ID_OPTICAL_FLOW_RAD: {
        mavlink_optical_flow_rad_t flow{};
        mavlink_msg_optical_flow_rad_decode(&message, &flow);
        if (flow.integration_time_us == 0 || !std::isfinite(flow.integrated_x) ||
            !std::isfinite(flow.integrated_y) || (flow_boot_ && !newer(flow.time_usec, *flow_boot_))) {
            return false;
        }
        flow_boot_ = flow.time_usec;
        flow_at_ = now;
        flow_status_ = flow.quality > 0 ? "sample_ok" : "quality_zero";
        return true;
    }
    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
        mavlink_distance_sensor_t sensor{};
        mavlink_msg_distance_sensor_decode(&message, &sensor);
        if (sensor.orientation != MAV_SENSOR_ROTATION_PITCH_270 ||
            sensor.current_distance < sensor.min_distance ||
            sensor.current_distance > sensor.max_distance || sensor.current_distance == 0) {
            return false;
        }
        range_at_ = now;
        range_m_ = sensor.current_distance / 100.0f;
        return true;
    }
    default:
        break;
    }
    return px4_mavlink_ingest(&adapter_, &message, now) == PX4_MAVLINK_ACCEPTED;
}

Vehicle Telemetry::read(std::uint32_t now)
{
    Vehicle sample;
    px4_mavlink_get_feedback(&adapter_, now, &sample.feedback);
    sample.landed_fresh = sample.feedback.link_active && fresh_at(landed_at_, now, feedback_ttl);
    const auto flags = adapter_.estimator_flags;
    // PX4 v1.17 sets CONST_POS_MODE at rest even while horizontal aiding is active.
    const bool aided = flags & ESTIMATOR_PRED_POS_HORIZ_REL;
    const bool aided_on_ground = aided && sample.landed_fresh &&
                                 sample.feedback.landed_state == MAV_LANDED_STATE_ON_GROUND;
    sample.valid = adapter_.estimator_seen && !(flags & ESTIMATOR_ACCEL_ERROR) &&
                   (!(flags & ESTIMATOR_CONST_POS_MODE) || aided) &&
                   (sample.feedback.system_status != MAV_STATE_UNINIT || aided_on_ground) &&
                   px4_mavlink_get_flight_state(&adapter_, now, &sample.state, &sample.age_ms);
    return sample;
}

const char *Telemetry::flow(std::uint32_t now) const
{
    if (!flow_at_) return "no_samples";
    return fresh_at(flow_at_, now, feedback_ttl) ? flow_status_ : "stale";
}

std::optional<float> Telemetry::range(std::uint32_t now) const
{
    if (fresh_at(range_at_, now, feedback_ttl)) return range_m_;
    return std::nullopt;
}

std::optional<mavlink_message_t> Telemetry::setpoint(const Decision &decision, std::uint32_t now) const
{
    if (decision.output == Output::None || !adapter_.position_seen) return std::nullopt;
    const bool position = decision.output == Output::Position;
    const auto value = quat_rotate_inv(adapter_.cfg.ned_to_nav, decision.target);
    const auto heading = quat_rotate_inv(adapter_.cfg.ned_to_nav,
        vec3(std::cos(decision.yaw), std::sin(decision.yaw), 0.0f));
    const float yaw_ned = std::atan2(heading.y, heading.x);
    const auto mask = static_cast<std::uint16_t>(
        POSITION_TARGET_TYPEMASK_AX_IGNORE | POSITION_TARGET_TYPEMASK_AY_IGNORE |
        POSITION_TARGET_TYPEMASK_AZ_IGNORE | POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE |
        (position ? POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_VY_IGNORE |
                    POSITION_TARGET_TYPEMASK_VZ_IGNORE
                  : POSITION_TARGET_TYPEMASK_X_IGNORE | POSITION_TARGET_TYPEMASK_Y_IGNORE |
                    POSITION_TARGET_TYPEMASK_Z_IGNORE));
    const Vec3f pos = position ? value : vec3_zero();
    const Vec3f vel = position ? vec3_zero() : value;
    const std::uint32_t boot = adapter_.last_position_boot_ms + now - adapter_.position_received_ms;
    mavlink_message_t message{};
    mavlink_msg_set_position_target_local_ned_pack(
        adapter_.cfg.source_system_id, adapter_.cfg.source_component_id, &message, boot,
        adapter_.feedback.target_system_id, adapter_.feedback.target_component_id,
        MAV_FRAME_LOCAL_NED, mask, pos.x, pos.y, pos.z, vel.x, vel.y, vel.z, 0, 0, 0, yaw_ned, 0);
    return message;
}

bool ExternalSpeed::receive(std::string_view packet, std::uint64_t wall_ms, std::uint32_t now)
{
    std::istringstream stream{std::string(packet)};
    stream.imbue(std::locale::classic());
    std::string version, extra;
    std::uint64_t sent{};
    int enabled{};
    Vec3f speed{};
    if (!(stream >> version >> sent >> enabled >> speed.x >> speed.y >> speed.z) ||
        stream >> extra || version != "V1" || (enabled != 0 && enabled != 1) ||
        !vec3_is_finite(speed) || std::abs(speed.x) > 10 || std::abs(speed.y) > 10 ||
        std::abs(speed.z) > 10 || sent <= sent_ms || sent > wall_ms + 50 ||
        sent + external_ttl <= wall_ms) {
        return false;
    }
    sent_ms = sent;
    received_ms = now;
    ttl_ms = sent < wall_ms ? external_ttl - static_cast<std::uint32_t>(wall_ms - sent) : external_ttl;
    valid = enabled == 1;
    velocity = speed;
    return true;
}

bool ExternalSpeed::fresh(std::uint32_t now) const
{
    return valid && now - received_ms < ttl_ms;
}

Navigation::Navigation(bool fly, bool external_demo, const WaypointQueue &waypoints)
    : fly_(fly), external_demo_(external_demo), route_(waypoints) {}

void Navigation::enter(Stage stage, std::uint32_t now, const char *event)
{
    stage_ = stage;
    entered_ = now;
    event_ = event;
}

void Navigation::stop(const char *reason)
{
    if (stage_ != Stage::Done && stage_ != Stage::Fault) enter(Stage::Fault, 0, reason);
}

Decision Navigation::step(std::uint32_t now, const Vehicle &vehicle, const ExternalSpeed &external)
{
    if (stage_ == Stage::Done || stage_ == Stage::Fault) return {};
    const bool on_ground = vehicle.landed_fresh &&
                           vehicle.feedback.landed_state == MAV_LANDED_STATE_ON_GROUND;
    if (stage_ == Stage::Waiting) {
        if (!fly_ || !vehicle.valid || !on_ground || vehicle.feedback.armed) return {};
        origin_ = hold_ = vehicle.state.position_m;
        yaw_ = quat_to_yaw(vehicle.state.attitude_body_to_nav);
        enter(Stage::Starting, now, "prestream_position");
    }

    if (stage_ == Stage::Landing && on_ground && !vehicle.feedback.armed) {
        if (route_completed_) enter(Stage::Done, now, "landed_and_disarmed");
        else enter(Stage::Fault, now, event_);
        return {};
    }
    const bool px4_landing = vehicle.feedback.link_active &&
                             ((vehicle.feedback.custom_mode >> 16) & 0xffu) == 4u &&
                             ((vehicle.feedback.custom_mode >> 24) & 0xffu) == 6u;
    if (stage_ == Stage::Landing && px4_landing) {
        // After handoff, landed/disarmed feedback can outlast a usable estimator.
        if (now - entered_ > 20000) stop("landing_feedback_timeout");
        return {};
    }
    if (!vehicle.valid) {
        stop(vehicle.feedback.link_active ? "local_state_lost" : "px4_link_lost");
        return {};
    }
    const auto position = vehicle.state.position_m;
    const auto relative = vec3_sub(position, origin_);
    if (stage_ != Stage::Starting && stage_ != Stage::Landing) {
        if (!vehicle.feedback.offboard_active || !vehicle.feedback.armed) {
            stop("px4_left_offboard_or_disarmed");
            return {};
        }
        if (outside_box(relative)) {
            hold_ = position;
            enter(Stage::Landing, now, "test_boundary_exceeded");
        }
    }

    switch (stage_) {
    case Stage::Starting:
        if (now - entered_ >= 15000) {
            stop("start_timeout");
            return {};
        }
        if (vehicle.feedback.armed && vehicle.feedback.offboard_active) {
            // The estimator can align its heading or origin during the ground prestream.
            origin_ = hold_ = position;
            yaw_ = quat_to_yaw(vehicle.state.attitude_body_to_nav);
            for (std::uint8_t index = 0; index < route_.count; ++index) {
                route_.items[index].pos = vec3_add(origin_, route_.items[index].pos);
            }
            hold_.z += takeoff_height;
            enter(Stage::Takeoff, now, "px4_armed_offboard");
            return {Output::Position, Request::None, hold_, yaw_};
        }
        if (now - entered_ < 1200) return {Output::Position, Request::None, hold_, yaw_};
        if (!vehicle.feedback.offboard_active) {
            return {Output::Position, Request::Offboard, hold_, yaw_};
        }
        return {Output::Position, vehicle.feedback.system_status == MAV_STATE_STANDBY ?
                Request::Arm : Request::None, hold_, yaw_};
    case Stage::Takeoff:
        if (vec3_dist(position, hold_) <= 0.15f && vehicle.landed_fresh &&
            vehicle.feedback.landed_state == MAV_LANDED_STATE_IN_AIR &&
            vec3_norm(vehicle.state.velocity_mps) <= 0.25f) {
            enter(Stage::Waypoint, now, "takeoff_height_reached");
        } else if (now - entered_ > 15000) {
            hold_ = position;
            enter(Stage::Landing, now, "takeoff_timeout");
        } else {
            return {Output::Position, Request::None, hold_, yaw_};
        }
        break;
    default:
        break;
    }

    if (stage_ == Stage::Waypoint) {
        const Waypoint *waypoint = wq_current(&route_);
        if (vec3_norm(vehicle.state.velocity_mps) <= 0.20f &&
            wq_advance_if_reached(&route_, position, 0.18f)) {
            hold_ = wq_current(&route_)->pos;
            external_after_ = external.sent_ms;
            hold_started_ = now;
            enter(Stage::Hold, now, "waypoint_reached");
        } else if (now - entered_ > 15000) {
            hold_ = position;
            enter(Stage::Landing, now, "waypoint_timeout");
        } else {
            if (waypoint != wq_current(&route_)) entered_ = now;
            return {Output::Position, Request::None, wq_current(&route_)->pos, yaw_};
        }
    }
    if (stage_ == Stage::Hold || stage_ == Stage::External) {
        // A velocity demo uses a fixed window. New packets cannot extend the flight.
        if (now - hold_started_ >= (external_demo_ ? 15000u : 3000u)) {
            hold_ = position;
            route_completed_ = true;
            enter(Stage::Landing, now, "demo_completed");
        } else if (external_demo_ && external.sent_ms > external_after_ && external.fresh(now)) {
            if (stage_ != Stage::External) enter(Stage::External, now, "external_speed_active");
            const auto speed = bounded_velocity(external.velocity, relative,
                                                quat_to_yaw(vehicle.state.attitude_body_to_nav));
            return {Output::Velocity, Request::None, speed, yaw_};
        } else {
            if (stage_ == Stage::External) {
                hold_ = position;
                enter(Stage::Hold, now, external.valid ? "external_speed_timeout" : "external_speed_invalid");
            }
            return {Output::Position, Request::None, hold_, yaw_};
        }
    }
    if (stage_ == Stage::Landing) {
        if (now - entered_ > 20000) {
            stop("landing_feedback_timeout");
            return {};
        }
        return {vehicle.feedback.offboard_active ? Output::Position : Output::None,
                px4_landing || on_ground ? Request::None : Request::Land, hold_, yaw_};
    }
    return {};
}

const char *stage_name(Stage stage)
{
    switch (stage) {
    case Stage::Waiting: return "waiting";
    case Stage::Starting: return "starting";
    case Stage::Takeoff: return "takeoff";
    case Stage::Waypoint: return "waypoint";
    case Stage::Hold: return "hold";
    case Stage::External: return "external";
    case Stage::Landing: return "landing";
    case Stage::Done: return "done";
    case Stage::Fault: return "fault";
    }
    return "unknown";
}

const char *output_name(Output output)
{
    switch (output) {
    case Output::Position: return "position";
    case Output::Velocity: return "external";
    default: return "none";
    }
}

const char *mode_name(const Vehicle &vehicle)
{
    if (!vehicle.feedback.link_active) return "unknown";
    const auto mode = (vehicle.feedback.custom_mode >> 16) & 0xffu;
    const auto submode = (vehicle.feedback.custom_mode >> 24) & 0xffu;
    switch (mode) {
    case 1: return "manual";
    case 2: return "altitude";
    case 3: return "position";
    case 4:
        switch (submode) {
        case 2: return "auto_takeoff";
        case 3: return "auto_hold";
        case 4: return "auto_mission";
        case 5: return "auto_return";
        case 6: return "auto_land";
        default: return "auto";
        }
    case 5: return "acro";
    case 6: return "offboard";
    case 7: return "stabilized";
    default: return "other";
    }
}

bool pack_request(const Px4MavlinkAdapter &adapter, Request request, mavlink_message_t &message)
{
    switch (request) {
    case Request::Offboard:
        return px4_mavlink_make_offboard_request(&adapter, &message);
    case Request::Arm:
        return px4_mavlink_make_arm_request(&adapter, 1, &message);
    case Request::Land: {
        if (!adapter.feedback.px4_detected) return false;
        const float unspecified = std::numeric_limits<float>::quiet_NaN();
        mavlink_msg_command_long_pack(adapter.cfg.source_system_id, adapter.cfg.source_component_id,
            &message, adapter.feedback.target_system_id, adapter.feedback.target_component_id,
            MAV_CMD_NAV_LAND, 0, 0, 0, 0, unspecified, unspecified, unspecified, unspecified);
        return true;
    }
    default:
        return false;
    }
}
}
