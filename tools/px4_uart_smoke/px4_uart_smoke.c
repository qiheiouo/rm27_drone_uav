#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "common/mavlink.h"
#include "px4_mavlink_adapter.h"

#define SMOKE_SYSTEM_ID 245u
#define SMOKE_COMPONENT_ID MAV_COMP_ID_ONBOARD_COMPUTER
#define HISTOGRAM_CAPACITY 64u
#define SEQUENCE_SOURCE_CAPACITY 8u
#define IO_BUFFER_SIZE 2048u
#define TX_PERIOD_MS 1000u
#define ADAPTER_SAMPLE_PERIOD_MS 100u

typedef struct {
    uint32_t message_id;
    uint64_t count;
} MessageCount;

typedef struct {
    uint8_t system_id;
    uint8_t last_sequence;
    uint8_t seen;
} SequenceSource;

typedef struct {
    uint64_t rx_bytes;
    uint64_t valid_frames;
    uint64_t parse_errors;
    uint64_t sequence_drops;
    uint64_t sequence_out_of_order;
    uint64_t heartbeat_count;
    uint64_t ping_count;
    uint64_t ping_responses;
    uint64_t tx_frames;
    uint64_t tx_bytes;
    uint64_t heartbeat_tx;
    uint64_t ping_tx;
    uint64_t adapter_accepted;
    uint64_t adapter_ignored;
    uint64_t adapter_rejected;
    uint64_t flight_state_checks;
    uint64_t flight_state_valid;
    uint64_t imu_checks;
    uint64_t imu_valid;
    uint64_t last_heartbeat_ms;
    uint32_t last_flight_state_age_ms;
    uint32_t last_imu_age_ms;
    uint8_t heartbeat_seen;
    uint8_t heartbeat_sysid;
    uint8_t heartbeat_compid;
    uint8_t flight_state_seen;
    uint8_t imu_seen;
    FlightState last_flight_state;
    ImuSample last_imu;
    MessageCount histogram[HISTOGRAM_CAPACITY];
    uint32_t histogram_size;
    uint64_t histogram_overflow;
    SequenceSource sequence_sources[SEQUENCE_SOURCE_CAPACITY];
} SmokeStats;

typedef struct {
    const char *device;
    uint32_t baud;
    uint32_t duration_s;
    uint8_t send_heartbeat;
    uint8_t send_ping;
} SmokeConfig;

static volatile sig_atomic_t g_stop_requested;

static void stop_handler(int signal_number)
{
    (void)signal_number;
    g_stop_requested = 1;
}

static uint64_t monotonic_ms(void)
{
    struct timespec timestamp;
    if (clock_gettime(CLOCK_MONOTONIC, &timestamp) != 0) return 0u;
    return (uint64_t)timestamp.tv_sec * 1000u +
        (uint64_t)timestamp.tv_nsec / 1000000u;
}

static uint64_t monotonic_us(void)
{
    struct timespec timestamp;
    if (clock_gettime(CLOCK_MONOTONIC, &timestamp) != 0) return 0u;
    return (uint64_t)timestamp.tv_sec * 1000000u +
        (uint64_t)timestamp.tv_nsec / 1000u;
}

static void usage(const char *program)
{
    printf("Usage: %s --device /dev/ttySx --baud RATE "
           "[--duration SECONDS] [--send-heartbeat] [--send-ping]\n",
           program);
    printf("RX-only by default. Optional TX is limited to companion "
           "HEARTBEAT and PING.\n");
    printf("This tool never arms, changes mode, or sends control/setpoint "
           "messages.\n");
}

static int parse_u32(const char *text, uint32_t minimum, uint32_t maximum,
                     uint32_t *value)
{
    char *end = 0;
    unsigned long parsed;
    if (text == 0 || value == 0) return -1;
    errno = 0;
    parsed = strtoul(text, &end, 10);
    if (errno != 0 || *text == '\0' || end == 0 || *end != '\0' ||
        parsed < minimum || parsed > maximum) {
        return -1;
    }
    *value = (uint32_t)parsed;
    return 0;
}

static int parse_args(int argc, char **argv, SmokeConfig *config)
{
    int index;
    if (config == 0) return -1;
    memset(config, 0, sizeof(*config));
    config->duration_s = 10u;
    for (index = 1; index < argc; index++) {
        if (strcmp(argv[index], "--device") == 0 && index + 1 < argc) {
            config->device = argv[++index];
        } else if (strcmp(argv[index], "--baud") == 0 &&
                   index + 1 < argc) {
            if (parse_u32(argv[++index], 1200u, 4000000u,
                          &config->baud) != 0) {
                return -1;
            }
        } else if (strcmp(argv[index], "--duration") == 0 &&
                   index + 1 < argc) {
            if (parse_u32(argv[++index], 1u, 3600u,
                          &config->duration_s) != 0) {
                return -1;
            }
        } else if (strcmp(argv[index], "--send-heartbeat") == 0) {
            config->send_heartbeat = 1u;
        } else if (strcmp(argv[index], "--send-ping") == 0) {
            config->send_ping = 1u;
        } else if (strcmp(argv[index], "--help") == 0) {
            usage(argv[0]);
            return 1;
        } else {
            return -1;
        }
    }
    if (config->device == 0 || config->baud == 0u) return -1;
    return 0;
}

static int baud_to_speed(uint32_t baud, speed_t *speed)
{
    if (speed == 0) return -1;
    switch (baud) {
        case 1200u: *speed = B1200; return 0;
        case 2400u: *speed = B2400; return 0;
        case 4800u: *speed = B4800; return 0;
        case 9600u: *speed = B9600; return 0;
        case 19200u: *speed = B19200; return 0;
        case 38400u: *speed = B38400; return 0;
        case 57600u: *speed = B57600; return 0;
        case 115200u: *speed = B115200; return 0;
#ifdef B230400
        case 230400u: *speed = B230400; return 0;
#endif
#ifdef B460800
        case 460800u: *speed = B460800; return 0;
#endif
#ifdef B921600
        case 921600u: *speed = B921600; return 0;
#endif
        default: return -1;
    }
}

static int serial_open(const SmokeConfig *config)
{
    struct termios attributes;
    speed_t speed;
    int descriptor;
    if (config == 0 || baud_to_speed(config->baud, &speed) != 0) {
        fprintf(stderr, "Unsupported baud rate: %" PRIu32 "\n",
                config == 0 ? 0u : config->baud);
        return -1;
    }
    descriptor = open(config->device,
                      (config->send_heartbeat || config->send_ping ?
                       O_RDWR : O_RDONLY) | O_NOCTTY | O_NONBLOCK);
    if (descriptor < 0) {
        fprintf(stderr, "Cannot open %s: %s\n", config->device,
                strerror(errno));
        return -1;
    }
    if (tcgetattr(descriptor, &attributes) != 0) {
        fprintf(stderr, "tcgetattr(%s) failed: %s\n", config->device,
                strerror(errno));
        close(descriptor);
        return -1;
    }
    attributes.c_iflag &= (tcflag_t)~(
        IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL |
        IXON | IXOFF | IXANY);
    attributes.c_oflag &= (tcflag_t)~OPOST;
    attributes.c_lflag &= (tcflag_t)~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    attributes.c_cflag &= (tcflag_t)~(CSIZE | PARENB | CSTOPB);
#ifdef CRTSCTS
    attributes.c_cflag &= (tcflag_t)~CRTSCTS;
#endif
    attributes.c_cflag |= (tcflag_t)(CS8 | CLOCAL | CREAD);
    attributes.c_cc[VMIN] = 0;
    attributes.c_cc[VTIME] = 0;
    if (cfsetispeed(&attributes, speed) != 0 ||
        cfsetospeed(&attributes, speed) != 0 ||
        tcsetattr(descriptor, TCSANOW, &attributes) != 0) {
        fprintf(stderr, "Cannot configure %s at %" PRIu32 ": %s\n",
                config->device, config->baud, strerror(errno));
        close(descriptor);
        return -1;
    }
    return descriptor;
}

static void histogram_record(SmokeStats *stats, uint32_t message_id)
{
    uint32_t index;
    for (index = 0u; index < stats->histogram_size; index++) {
        if (stats->histogram[index].message_id == message_id) {
            stats->histogram[index].count++;
            return;
        }
    }
    if (stats->histogram_size < HISTOGRAM_CAPACITY) {
        MessageCount *entry = &stats->histogram[stats->histogram_size++];
        entry->message_id = message_id;
        entry->count = 1u;
    } else {
        stats->histogram_overflow++;
    }
}

static void sequence_record(SmokeStats *stats,
                            const mavlink_message_t *message)
{
    uint32_t index;
    SequenceSource *source = 0;
    for (index = 0u; index < SEQUENCE_SOURCE_CAPACITY; index++) {
        if (stats->sequence_sources[index].seen &&
            stats->sequence_sources[index].system_id == message->sysid) {
            source = &stats->sequence_sources[index];
            break;
        }
        if (!stats->sequence_sources[index].seen && source == 0) {
            source = &stats->sequence_sources[index];
        }
    }
    if (source == 0) return;
    if (!source->seen) {
        source->seen = 1u;
        source->system_id = message->sysid;
        source->last_sequence = message->seq;
        return;
    }
    {
        uint8_t expected = (uint8_t)(source->last_sequence + 1u);
        if (message->seq != expected) {
            uint8_t forward_gap = (uint8_t)(message->seq - expected);
            if (forward_gap < 128u) {
                stats->sequence_drops += forward_gap;
            } else {
                stats->sequence_out_of_order++;
            }
        }
    }
    source->last_sequence = message->seq;
}

static void record_message(SmokeStats *stats,
                           Px4MavlinkAdapter *adapter,
                           const mavlink_message_t *message,
                           uint64_t now_ms)
{
    Px4MavlinkIngestResult ingest_result;
    stats->valid_frames++;
    histogram_record(stats, message->msgid);
    sequence_record(stats, message);
    ingest_result = px4_mavlink_ingest(adapter, message, (uint32_t)now_ms);
    if (ingest_result == PX4_MAVLINK_ACCEPTED) {
        stats->adapter_accepted++;
    } else if (ingest_result == PX4_MAVLINK_REJECTED) {
        stats->adapter_rejected++;
    } else {
        stats->adapter_ignored++;
    }
    if (message->msgid == MAVLINK_MSG_ID_HEARTBEAT) {
        stats->heartbeat_count++;
        stats->heartbeat_seen = 1u;
        stats->heartbeat_sysid = message->sysid;
        stats->heartbeat_compid = message->compid;
        stats->last_heartbeat_ms = now_ms;
        printf("HEARTBEAT count=%" PRIu64 " sysid=%u compid=%u\n",
               stats->heartbeat_count, (unsigned)message->sysid,
               (unsigned)message->compid);
        fflush(stdout);
    } else if (message->msgid == MAVLINK_MSG_ID_PING) {
        mavlink_ping_t ping;
        mavlink_msg_ping_decode(message, &ping);
        stats->ping_count++;
        if (ping.target_system == SMOKE_SYSTEM_ID &&
            ping.target_component == SMOKE_COMPONENT_ID) {
            stats->ping_responses++;
        }
    }
}

static void sample_adapter(SmokeStats *stats,
                           Px4MavlinkAdapter *adapter,
                           uint32_t now_ms)
{
    FlightState flight_state;
    ImuSample imu;
    uint32_t age_ms = 0u;
    stats->flight_state_checks++;
    if (px4_mavlink_get_flight_state(adapter, now_ms, &flight_state,
                                     &age_ms)) {
        stats->flight_state_valid++;
        stats->flight_state_seen = 1u;
        stats->last_flight_state = flight_state;
        stats->last_flight_state_age_ms = age_ms;
    }
    stats->imu_checks++;
    if (px4_mavlink_get_imu(adapter, now_ms, &imu, &age_ms)) {
        stats->imu_valid++;
        stats->imu_seen = 1u;
        stats->last_imu = imu;
        stats->last_imu_age_ms = age_ms;
    }
}

static int write_all(int descriptor, const uint8_t *bytes, uint16_t length)
{
    uint16_t offset = 0u;
    while (offset < length) {
        ssize_t written = write(descriptor, bytes + offset,
                                (size_t)(length - offset));
        if (written > 0) {
            offset = (uint16_t)(offset + (uint16_t)written);
            continue;
        }
        if (written < 0 && errno == EINTR) continue;
        if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd output;
            int result;
            output.fd = descriptor;
            output.events = POLLOUT;
            output.revents = 0;
            result = poll(&output, 1u, 200);
            if (result > 0 && (output.revents & POLLOUT) != 0) continue;
        }
        return -1;
    }
    return 0;
}

static int send_message(int descriptor, const mavlink_message_t *message,
                        SmokeStats *stats)
{
    uint8_t frame[MAVLINK_MAX_PACKET_LEN];
    uint16_t length = mavlink_msg_to_send_buffer(frame, message);
    if (write_all(descriptor, frame, length) != 0) return -1;
    stats->tx_frames++;
    stats->tx_bytes += length;
    return 0;
}

static int send_safe_messages(int descriptor, const SmokeConfig *config,
                              SmokeStats *stats, uint32_t ping_sequence)
{
    mavlink_message_t message;
    if (config->send_heartbeat) {
        (void)mavlink_msg_heartbeat_pack(
            SMOKE_SYSTEM_ID, SMOKE_COMPONENT_ID, &message,
            MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID,
            0u, 0u, MAV_STATE_ACTIVE);
        if (send_message(descriptor, &message, stats) != 0) return -1;
        stats->heartbeat_tx++;
    }
    if (config->send_ping) {
        (void)mavlink_msg_ping_pack(
            SMOKE_SYSTEM_ID, SMOKE_COMPONENT_ID, &message,
            monotonic_us(), ping_sequence, 0u, 0u);
        if (send_message(descriptor, &message, stats) != 0) return -1;
        stats->ping_tx++;
    }
    return 0;
}

static void print_summary(const SmokeConfig *config, const SmokeStats *stats,
                          const Px4MavlinkAdapter *adapter,
                          uint64_t elapsed_ms, uint32_t now_ms)
{
    uint32_t index;
    Px4VehicleFeedback feedback;
    double seconds = elapsed_ms > 0u ? (double)elapsed_ms / 1000.0 : 0.0;
    double byte_rate = seconds > 0.0 ? (double)stats->rx_bytes / seconds : 0.0;
    px4_mavlink_get_feedback(adapter, now_ms, &feedback);
    printf("SUMMARY device=%s baud=%" PRIu32 " elapsed_ms=%" PRIu64 "\n",
           config->device, config->baud, elapsed_ms);
    printf("RX bytes=%" PRIu64 " byte_rate=%.1fB/s valid_frames=%" PRIu64
           " parse_errors=%" PRIu64 " sequence_drops=%" PRIu64
           " sequence_out_of_order=%" PRIu64 "\n",
           stats->rx_bytes, byte_rate, stats->valid_frames,
           stats->parse_errors, stats->sequence_drops,
           stats->sequence_out_of_order);
    if (stats->heartbeat_seen) {
        uint64_t age_ms = monotonic_ms() - stats->last_heartbeat_ms;
        printf("HEARTBEAT count=%" PRIu64 " sysid=%u compid=%u "
               "last_age_ms=%" PRIu64 "\n",
               stats->heartbeat_count, (unsigned)stats->heartbeat_sysid,
               (unsigned)stats->heartbeat_compid, age_ms);
    } else {
        printf("HEARTBEAT count=0 sysid=UNKNOWN compid=UNKNOWN "
               "last_age_ms=UNKNOWN\n");
    }
    printf("PING received=%" PRIu64 " responses_to_us=%" PRIu64 "\n",
           stats->ping_count, stats->ping_responses);
    printf("TX frames=%" PRIu64 " bytes=%" PRIu64
           " heartbeat=%" PRIu64 " ping=%" PRIu64 "\n",
           stats->tx_frames, stats->tx_bytes,
           stats->heartbeat_tx, stats->ping_tx);
    printf("ADAPTER accepted=%" PRIu64 " ignored=%" PRIu64
           " rejected=%" PRIu64 " px4_detected=%u link_active=%u"
           " armed=%u offboard=%u landed_state=%u\n",
           stats->adapter_accepted, stats->adapter_ignored,
           stats->adapter_rejected, (unsigned)feedback.px4_detected,
           (unsigned)feedback.link_active, (unsigned)feedback.armed,
           (unsigned)feedback.offboard_active,
           (unsigned)feedback.landed_state);
    if (feedback.px4_detected) {
        printf("PX4 system_status=%u\n", (unsigned)feedback.system_status);
    }
    if (stats->flight_state_seen) {
        const FlightState *state = &stats->last_flight_state;
        printf("FLIGHT_STATE checks=%" PRIu64 " valid=%" PRIu64
               " last_age_ms=%" PRIu32
               " position_m=%.3f,%.3f,%.3f"
               " velocity_mps=%.3f,%.3f,%.3f yaw_rad=%.3f\n",
               stats->flight_state_checks, stats->flight_state_valid,
               stats->last_flight_state_age_ms,
               (double)state->position_m.x, (double)state->position_m.y,
               (double)state->position_m.z, (double)state->velocity_mps.x,
               (double)state->velocity_mps.y, (double)state->velocity_mps.z,
               (double)quat_to_yaw(state->attitude_body_to_nav));
    } else {
        printf("FLIGHT_STATE checks=%" PRIu64
               " valid=0 last_age_ms=UNKNOWN\n",
               stats->flight_state_checks);
    }
    if (stats->imu_seen) {
        printf("IMU checks=%" PRIu64 " valid=%" PRIu64
               " last_age_ms=%" PRIu32
               " accel_mps2=%.3f,%.3f,%.3f"
               " gyro_rps=%.3f,%.3f,%.3f\n",
               stats->imu_checks, stats->imu_valid,
               stats->last_imu_age_ms,
               (double)stats->last_imu.accel.x,
               (double)stats->last_imu.accel.y,
               (double)stats->last_imu.accel.z,
               (double)stats->last_imu.gyro.x,
               (double)stats->last_imu.gyro.y,
               (double)stats->last_imu.gyro.z);
    } else {
        printf("IMU checks=%" PRIu64 " valid=0 last_age_ms=UNKNOWN\n",
               stats->imu_checks);
    }
    printf("ADAPTER_STREAM position_seen=%u attitude_seen=%u imu_seen=%u"
           " estimator_seen=%u estimator_flags=0x%08" PRIx32
           " restart_count=%" PRIu32 "\n",
           (unsigned)adapter->position_seen,
           (unsigned)adapter->attitude_seen,
           (unsigned)adapter->imu_seen,
           (unsigned)adapter->estimator_seen,
           adapter->estimator_flags, adapter->restart_count);
    printf("MESSAGE_ID_HISTOGRAM");
    for (index = 0u; index < stats->histogram_size; index++) {
        printf(" %" PRIu32 ":%" PRIu64,
               stats->histogram[index].message_id,
               stats->histogram[index].count);
    }
    if (stats->histogram_overflow > 0u) {
        printf(" overflow:%" PRIu64, stats->histogram_overflow);
    }
    printf("\n");
}

int main(int argc, char **argv)
{
    SmokeConfig config;
    SmokeStats stats;
    Px4MavlinkConfig adapter_config;
    Px4MavlinkAdapter adapter;
    mavlink_message_t message;
    mavlink_status_t parser_status;
    uint8_t input[IO_BUFFER_SIZE];
    uint64_t started_ms;
    uint64_t now_ms;
    uint64_t next_tx_ms;
    uint64_t next_adapter_sample_ms;
    uint32_t ping_sequence = 0u;
    int descriptor;
    int parse_result = parse_args(argc, argv, &config);
    if (parse_result > 0) return 0;
    if (parse_result < 0) {
        usage(argv[0]);
        return 2;
    }
    descriptor = serial_open(&config);
    if (descriptor < 0) return 3;
    memset(&stats, 0, sizeof(stats));
    memset(&message, 0, sizeof(message));
    memset(&parser_status, 0, sizeof(parser_status));
    px4_mavlink_config_default(&adapter_config);
    px4_mavlink_init(&adapter, &adapter_config);
    signal(SIGINT, stop_handler);
    signal(SIGTERM, stop_handler);
    started_ms = monotonic_ms();
    next_tx_ms = started_ms;
    next_adapter_sample_ms = started_ms;
    printf("Opened %s at %" PRIu32 " baud for %" PRIu32 " seconds.\n",
           config.device, config.baud, config.duration_s);
    printf("TX heartbeat=%u ping=%u; no control messages are implemented.\n",
           (unsigned)config.send_heartbeat, (unsigned)config.send_ping);
    while (!g_stop_requested) {
        struct pollfd input_event;
        int poll_result;
        now_ms = monotonic_ms();
        if (now_ms - started_ms >= (uint64_t)config.duration_s * 1000u) break;
        if ((config.send_heartbeat || config.send_ping) &&
            now_ms >= next_tx_ms) {
            if (send_safe_messages(descriptor, &config, &stats,
                                   ping_sequence++) != 0) {
                fprintf(stderr, "UART write failed: %s\n", strerror(errno));
                close(descriptor);
                return 4;
            }
            next_tx_ms = now_ms + TX_PERIOD_MS;
        }
        if (now_ms >= next_adapter_sample_ms) {
            sample_adapter(&stats, &adapter, (uint32_t)now_ms);
            next_adapter_sample_ms = now_ms + ADAPTER_SAMPLE_PERIOD_MS;
        }
        input_event.fd = descriptor;
        input_event.events = POLLIN;
        input_event.revents = 0;
        poll_result = poll(&input_event, 1u, 100);
        if (poll_result < 0) {
            if (errno == EINTR) continue;
            fprintf(stderr, "UART poll failed: %s\n", strerror(errno));
            close(descriptor);
            return 4;
        }
        if (poll_result > 0 &&
            (input_event.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
            fprintf(stderr, "UART poll reported revents=0x%x\n",
                    input_event.revents);
            close(descriptor);
            return 4;
        }
        if (poll_result > 0 && (input_event.revents & POLLIN) != 0) {
            ssize_t received = read(descriptor, input, sizeof(input));
            ssize_t index;
            if (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK &&
                errno != EINTR) {
                fprintf(stderr, "UART read failed: %s\n", strerror(errno));
                close(descriptor);
                return 4;
            }
            if (received <= 0) continue;
            stats.rx_bytes += (uint64_t)received;
            for (index = 0; index < received; index++) {
                uint8_t complete = mavlink_parse_char(
                    MAVLINK_COMM_0, input[index], &message, &parser_status);
                stats.parse_errors += parser_status.packet_rx_drop_count;
                if (complete) {
                    record_message(&stats, &adapter, &message,
                                   monotonic_ms());
                }
            }
        }
    }
    now_ms = monotonic_ms();
    sample_adapter(&stats, &adapter, (uint32_t)now_ms);
    close(descriptor);
    print_summary(&config, &stats, &adapter, now_ms - started_ms,
                  (uint32_t)now_ms);
    return stats.heartbeat_seen ? 0 : 5;
}
