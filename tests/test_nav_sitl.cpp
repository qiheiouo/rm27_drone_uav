#include "sitl_nav.h"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {
constexpr std::uint16_t good_flags = ESTIMATOR_ATTITUDE | ESTIMATOR_VELOCITY_HORIZ |
    ESTIMATOR_VELOCITY_VERT | ESTIMATOR_POS_HORIZ_REL | ESTIMATOR_POS_VERT_ABS;

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "line " << __LINE__ << ": " << #condition << '\n'; std::exit(1); \
} } while (false)

bool near(float a, float b) { return std::abs(a - b) < 0.001f; }

bool ingest_datagram(sitl::Telemetry &telemetry, const mavlink_message_t &message, std::uint32_t now)
{
    std::uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
    const auto length = mavlink_msg_to_send_buffer(bytes, &message);
    mavlink_message_t frame{}, parsed{};
    mavlink_status_t parser{}, status{};
    for (std::uint16_t index = 0; index < length; ++index) {
        if (mavlink_frame_char_buffer(&frame, &parser, bytes[index], &parsed, &status) ==
            MAVLINK_FRAMING_OK) {
            return telemetry.ingest(parsed, now);
        }
    }
    return false;
}

WaypointQueue route(Vec3f waypoint)
{
    WaypointQueue waypoints{};
    CHECK(wq_push(&waypoints, waypoint, 0) == 0);
    return waypoints;
}

void heartbeat(sitl::Telemetry &telemetry, std::uint32_t now,
               std::uint8_t status = MAV_STATE_STANDBY)
{
    mavlink_message_t message{};
    mavlink_msg_heartbeat_pack(1, 1, &message, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_PX4,
                               MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 0, status);
    CHECK(ingest_datagram(telemetry, message, now));
}

bool position(sitl::Telemetry &telemetry, std::uint32_t boot, std::uint32_t now)
{
    mavlink_message_t message{};
    mavlink_msg_local_position_ned_pack(1, 1, &message, boot, 2, 1, -3, 0, 0, 0);
    return ingest_datagram(telemetry, message, now);
}

void attitude(sitl::Telemetry &telemetry, std::uint32_t boot, std::uint32_t now)
{
    mavlink_message_t message{};
    mavlink_msg_attitude_quaternion_pack(1, 1, &message, boot, 1, 0, 0, 0, 0, 0, 0, nullptr);
    CHECK(telemetry.ingest(message, now));
}

void estimator(sitl::Telemetry &telemetry, std::uint32_t now, std::uint16_t flags)
{
    mavlink_message_t message{};
    mavlink_msg_estimator_status_pack(1, 1, &message, 1000ull * now, flags, 0, 0, 0, 0, 0, 0, 0, 0);
    CHECK(telemetry.ingest(message, now));
}

void landed(sitl::Telemetry &telemetry, std::uint32_t now)
{
    mavlink_message_t message{};
    mavlink_msg_extended_sys_state_pack(1, 1, &message, MAV_VTOL_STATE_UNDEFINED, MAV_LANDED_STATE_ON_GROUND);
    CHECK(telemetry.ingest(message, now));
}

void test_multirate_and_loss()
{
    sitl::Telemetry telemetry;
    sitl::Navigation nav(true, false, route({0.9f, 0.0f, 0.9f}));
    const sitl::ExternalSpeed external;
    heartbeat(telemetry, 90);
    landed(telemetry, 90);
    CHECK(position(telemetry, 100, 100));
    attitude(telemetry, 100, 100);
    CHECK(!telemetry.read(100).valid);
    estimator(telemetry, 100, good_flags);

    // One sample per 20 ms and two control iterations in that interval.
    for (std::uint32_t now = 100; now <= 1320; now += 10) {
        if (now % 1000 == 0) heartbeat(telemetry, now);
        if (now % 100 == 0 && now != 100) estimator(telemetry, now, good_flags);
        if (now % 20 == 0 && now != 100) {
            CHECK(position(telemetry, now, now));
            attitude(telemetry, now, now);
        }
        const auto state = telemetry.read(now);
        CHECK(state.valid);
        CHECK(state.age_ms == now % 20);
        CHECK(near(state.state.position_m.x, 1) && near(state.state.position_m.z, 3));
        const auto decision = nav.step(now, state, external);
        CHECK(decision.output == sitl::Output::Position);
        if (now >= 1300) CHECK(decision.request == sitl::Request::Offboard);
    }
    CHECK(!position(telemetry, 1320, 1500));
    CHECK(!position(telemetry, 1310, 1680));
    CHECK(telemetry.read(1700).valid);
    auto state = telemetry.read(1721);
    CHECK(!state.valid && state.feedback.link_active);
    CHECK(nav.step(1721, state, external).output == sitl::Output::None);
    CHECK(nav.stage() == sitl::Stage::Fault);
    CHECK(position(telemetry, 1780, 1780));
    attitude(telemetry, 1780, 1780);
    estimator(telemetry, 1780, good_flags);
    state = telemetry.read(1780);
    CHECK(state.valid);
    CHECK(nav.step(1780, state, external).output == sitl::Output::None);

    estimator(telemetry, 1800, ESTIMATOR_ATTITUDE);
    CHECK(!telemetry.read(1800).valid);
    CHECK(!telemetry.read(2600).feedback.link_active);
}

void test_px4_aiding_at_rest()
{
    sitl::Telemetry telemetry;
    heartbeat(telemetry, 90, MAV_STATE_UNINIT);
    landed(telemetry, 90);
    CHECK(position(telemetry, 100, 100));
    attitude(telemetry, 100, 100);

    constexpr auto at_rest = good_flags | ESTIMATOR_CONST_POS_MODE;
    estimator(telemetry, 110, at_rest);
    CHECK(!telemetry.read(110).valid);
    estimator(telemetry, 120, at_rest | ESTIMATOR_PRED_POS_HORIZ_REL);
    CHECK(telemetry.read(120).valid);
    estimator(telemetry, 130, at_rest | ESTIMATOR_PRED_POS_HORIZ_REL | ESTIMATOR_ACCEL_ERROR);
    CHECK(!telemetry.read(130).valid);

    mavlink_message_t message{};
    mavlink_msg_extended_sys_state_pack(1, 1, &message, MAV_VTOL_STATE_UNDEFINED, MAV_LANDED_STATE_IN_AIR);
    CHECK(telemetry.ingest(message, 140));
    estimator(telemetry, 150, at_rest | ESTIMATOR_PRED_POS_HORIZ_REL);
    CHECK(!telemetry.read(150).valid);  // UNINIT is only allowed on the ground.
    heartbeat(telemetry, 160, MAV_STATE_ACTIVE);
    CHECK(telemetry.read(160).valid);  // Landed and estimator packets arrive independently.
    estimator(telemetry, 170, at_rest);
    CHECK(!telemetry.read(170).valid);
}

void test_demo_and_packets()
{
    auto waypoints = route({0.6f, 0.0f, 0.9f});
    CHECK(wq_push(&waypoints, {1.0f, 0.0f, 0.9f}, 0) == 0);
    sitl::Navigation nav(true, true, waypoints);
    sitl::ExternalSpeed external;
    sitl::Vehicle vehicle;
    vehicle.valid = vehicle.landed_fresh = true;
    vehicle.feedback.link_active = true;
    vehicle.feedback.landed_state = MAV_LANDED_STATE_ON_GROUND;
    vehicle.state.attitude_body_to_nav = {0.70710678f, 0, 0, 0.70710678f};
    CHECK(nav.step(0, vehicle, external).request == sitl::Request::None);
    CHECK(nav.step(1200, vehicle, external).request == sitl::Request::Offboard);
    vehicle.feedback.offboard_active = true;
    vehicle.feedback.system_status = MAV_STATE_UNINIT;
    CHECK(nav.step(1210, vehicle, external).request == sitl::Request::None);
    vehicle.feedback.system_status = MAV_STATE_STANDBY;
    CHECK(nav.step(1220, vehicle, external).request == sitl::Request::Arm);
    vehicle.feedback.armed = true;
    CHECK(near(nav.step(1230, vehicle, external).target.z, 0.9f));
    CHECK(nav.stage() == sitl::Stage::Takeoff);
    vehicle.feedback.landed_state = MAV_LANDED_STATE_IN_AIR;
    vehicle.state.position_m.z = 0.9f;
    CHECK(near(nav.step(2000, vehicle, external).target.x, 0.6f));
    CHECK(nav.stage() == sitl::Stage::Waypoint);
    vehicle.state.position_m.x = 0.6f;
    CHECK(near(nav.step(2500, vehicle, external).target.x, 1.0f));
    CHECK(nav.stage() == sitl::Stage::Waypoint);
    vehicle.state.position_m.x = 1.0f;
    CHECK(nav.step(3000, vehicle, external).output == sitl::Output::Position);
    CHECK(nav.stage() == sitl::Stage::Hold);

    CHECK(external.receive("V1 7001 1 0.2 0 0", 7001, 3001));
    CHECK(!external.receive("V1 7001 1 0 0 0", 7002, 3002));
    CHECK(!external.receive("V1 7003 1 nan 0 0", 7003, 3003));
    auto decision = nav.step(3010, vehicle, external);
    CHECK(decision.output == sitl::Output::Velocity);
    CHECK(near(decision.target.x, 0) && near(decision.target.y, 0.2f));
    vehicle.state.position_m.y = 2.0f;
    CHECK(near(nav.step(3020, vehicle, external).target.y, 0.0f));

    sitl::Telemetry telemetry;
    heartbeat(telemetry, 2980);
    CHECK(position(telemetry, 2980, 2980));
    auto message = telemetry.setpoint(decision, 3010);
    CHECK(message && message->msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED);
    mavlink_set_position_target_local_ned_t setpoint{};
    mavlink_msg_set_position_target_local_ned_decode(&*message, &setpoint);
    CHECK(setpoint.coordinate_frame == MAV_FRAME_LOCAL_NED);
    CHECK(setpoint.type_mask & POSITION_TARGET_TYPEMASK_X_IGNORE);
    CHECK(!(setpoint.type_mask & POSITION_TARGET_TYPEMASK_VX_IGNORE));
    CHECK(near(setpoint.vx, 0.2f) && near(setpoint.vy, 0));
    CHECK(near(setpoint.yaw, 0));

    CHECK(external.receive("V1 7010 1 0 0 0", 7010, 3030));
    CHECK(nav.step(3040, vehicle, external).output == sitl::Output::Velocity);
    CHECK(!external.receive("V1 7011 1 1 0 0", 7400, 3041));
    decision = nav.step(3330, vehicle, external);
    CHECK(decision.output == sitl::Output::Position && near(decision.target.y, 2.0f));
    CHECK(std::string_view(nav.event()) == "external_speed_timeout");
    message = telemetry.setpoint(decision, 3330);
    CHECK(message);
    mavlink_msg_set_position_target_local_ned_decode(&*message, &setpoint);
    CHECK(setpoint.type_mask & POSITION_TARGET_TYPEMASK_VX_IGNORE);
    CHECK(!(setpoint.type_mask & POSITION_TARGET_TYPEMASK_X_IGNORE));
    CHECK(near(setpoint.x, 2.0f) && near(setpoint.y, 1.0f) && near(setpoint.z, -0.9f));
    CHECK(external.receive("V1 8001 1 0 0 0", 8001, 3400));
    CHECK(nav.step(3400, vehicle, external).output == sitl::Output::Velocity);
    CHECK(external.receive("V1 8002 0 0 0 0", 8002, 3410));
    CHECK(nav.step(3410, vehicle, external).output == sitl::Output::Position);
    CHECK(std::string_view(nav.event()) == "external_speed_invalid");

    decision = nav.step(18000, vehicle, external);
    CHECK(nav.stage() == sitl::Stage::Landing && decision.request == sitl::Request::Land);
    mavlink_message_t land_request{};
    CHECK(sitl::pack_request(telemetry.protocol(), decision.request, land_request));
    mavlink_command_long_t command{};
    mavlink_msg_command_long_decode(&land_request, &command);
    CHECK(command.command == MAV_CMD_NAV_LAND);
    vehicle.feedback.offboard_active = false;
    vehicle.feedback.custom_mode = (4u << 16) | (6u << 24);
    vehicle.valid = false;
    CHECK(nav.step(18010, vehicle, external).output == sitl::Output::None);
    CHECK(nav.stage() == sitl::Stage::Landing);
    vehicle.feedback.landed_state = MAV_LANDED_STATE_ON_GROUND;
    CHECK(nav.step(18020, vehicle, external).request == sitl::Request::None);
    vehicle.feedback.armed = false;
    CHECK(nav.step(18030, vehicle, external).output == sitl::Output::None);
    CHECK(nav.stage() == sitl::Stage::Done);
}
}

int main()
{
    test_multirate_and_loss();
    test_px4_aiding_at_rest();
    test_demo_and_packets();
    std::cout << "SITL navigation protocol and state transitions passed\n";
}
