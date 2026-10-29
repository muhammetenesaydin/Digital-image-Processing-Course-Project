#include "mtc_ugv_control/mavlink_driver.hpp"

#include <iostream>
#include <cstring>
#include <algorithm>
#include <chrono>
#include <unistd.h>
#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>

namespace mtc_ugv_control {

MavlinkDriver::MavlinkDriver() {}

MavlinkDriver::~MavlinkDriver() {
    stop();
}

bool MavlinkDriver::init(int udp_port) {
    stop();
    udp_port_ = udp_port;

    sock_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd_ < 0) {
        perror("[MAVLink] Soket acilamadi");
        return false;
    }

    int opt = 1;
    setsockopt(sock_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = INADDR_ANY;
    bind_addr.sin_port = htons(udp_port_);

    if (bind(sock_fd_, (struct sockaddr*)&bind_addr, sizeof(bind_addr)) < 0) {
        perror("[MAVLink] Port baglanamadi (bind failed)");
        close(sock_fd_);
        sock_fd_ = -1;
        return false;
    }

    int flags = fcntl(sock_fd_, F_GETFL, 0);
    fcntl(sock_fd_, F_SETFL, flags | O_NONBLOCK);

    std::cout << "[MAVLink] UDP dinleniyor: 0.0.0.0:" << udp_port_ << std::endl;
    return true;
}

void MavlinkDriver::stop() {
    if (sock_fd_ >= 0) {
        close(sock_fd_);
        sock_fd_ = -1;
    }
    connected_ = false;
    armed_ = false;
    heartbeat_seen_ = false;
    has_target_ = false;
}

void MavlinkDriver::send_heartbeat() {
    if (!has_target_) return;

    mavlink_message_t msg;
    mavlink_msg_heartbeat_pack(
        255, 0, &msg,
        MAV_TYPE_GCS,
        MAV_AUTOPILOT_INVALID,
        0, 0, MAV_STATE_ACTIVE
    );
    send_message(msg);
}

bool MavlinkDriver::send_message(const mavlink_message_t& msg) {
    if (sock_fd_ < 0 || !has_target_) return false;

    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);

    ssize_t sent = sendto(sock_fd_, buf, len, 0,
                          (struct sockaddr*)&target_addr_, sizeof(target_addr_));
    return sent == len;
}

bool MavlinkDriver::receive_packet(mavlink_message_t& msg, int timeout_ms) {
    if (sock_fd_ < 0) return false;

    struct pollfd pfd{};
    pfd.fd = sock_fd_;
    pfd.events = POLLIN;

    int ret = ::poll(&pfd, 1, timeout_ms);
    if (ret <= 0) return false;

    uint8_t buf[2048];
    struct sockaddr_in from_addr{};
    socklen_t from_len = sizeof(from_addr);

    ssize_t n = recvfrom(sock_fd_, buf, sizeof(buf), 0,
                         (struct sockaddr*)&from_addr, &from_len);
    if (n <= 0) return false;

    mavlink_status_t status;
    for (ssize_t i = 0; i < n; ++i) {
        if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
            if (!has_target_ && msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                target_addr_ = from_addr;
                target_sysid_ = msg.sysid;
                target_compid_ = msg.compid;
                has_target_ = true;
                connected_ = true;
            }
            return true;
        }
    }
    return false;
}

bool MavlinkDriver::wait_for_heartbeat(int timeout_ms) {
    int elapsed = 0;
    mavlink_message_t msg;
    while (elapsed < timeout_ms) {
        if (receive_packet(msg, 100)) {
            if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                connected_ = true;
                mavlink_heartbeat_t hb;
                mavlink_msg_heartbeat_decode(&msg, &hb);
                armed_ = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED);
                return true;
            }
        }
        elapsed += 100;
    }
    return false;
}

bool MavlinkDriver::set_mode_manual() {
    if (!has_target_) return false;

    mavlink_message_t msg;
    mavlink_msg_set_mode_pack(
        255, 0, &msg,
        target_sysid_,
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        0 // 0 = MANUAL mode
    );
    return send_message(msg);
}

bool MavlinkDriver::set_param(const std::string& param_id, float value, uint8_t param_type) {
    if (!has_target_) return false;

    mavlink_message_t msg;
    char id_buf[17] = {0};
    strncpy(id_buf, param_id.c_str(), 16);

    mavlink_msg_param_set_pack(
        255, 0, &msg,
        target_sysid_, target_compid_,
        id_buf,
        value,
        param_type
    );
    return send_message(msg);
}

bool MavlinkDriver::arm(bool do_arm) {
    if (!has_target_) return false;

    mavlink_message_t msg;
    mavlink_msg_command_long_pack(
        255, 0, &msg,
        target_sysid_, target_compid_,
        MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        do_arm ? 1.0f : 0.0f,
        21196.0f, // Force arming parameter
        0, 0, 0, 0, 0
    );
    bool ok = send_message(msg);
    if (ok) armed_ = do_arm;
    return ok;
}

bool MavlinkDriver::send_rc_override(uint16_t steer_pwm, uint16_t throttle_pwm) {
    if (!has_target_) return false;

    mavlink_message_t msg;
    mavlink_msg_rc_channels_override_pack(
        255, 0, &msg,
        target_sysid_, target_compid_,
        steer_pwm,     // Chan 1: Direksiyon
        0,             // Chan 2: Pitch
        throttle_pwm,  // Chan 3: Gaz
        0, 0, 0, 0, 0, // Chan 4..8 (Chan 5 must be 0)
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    );
    return send_message(msg);
}

void MavlinkDriver::handle_heartbeat(const mavlink_message_t& msg) {
    // Sadece otopilotun (sysid=hedef, compid=1) heartbeat'i; gimbal/kamera vb. bileşenleri yok say
    if (!has_target_ || msg.sysid != target_sysid_ || msg.compid != MAV_COMP_ID_AUTOPILOT1) return;
    mavlink_heartbeat_t hb;
    mavlink_msg_heartbeat_decode(&msg, &hb);
    if (hb.autopilot == MAV_AUTOPILOT_INVALID) return;
    armed_ = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
    custom_mode_ = hb.custom_mode;
    heartbeat_seen_ = true;
}

void MavlinkDriver::poll() {
    if (sock_fd_ < 0) return;

    uint8_t buf[2048];
    for (int guard = 0; guard < 64; ++guard) {
        struct sockaddr_in from_addr{};
        socklen_t from_len = sizeof(from_addr);
        ssize_t n = recvfrom(sock_fd_, buf, sizeof(buf), 0,
                             (struct sockaddr*)&from_addr, &from_len);
        if (n <= 0) break;

        mavlink_message_t msg;
        mavlink_status_t status;
        for (ssize_t i = 0; i < n; ++i) {
            if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
                if (!has_target_ && msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                    target_addr_ = from_addr;
                    target_sysid_ = msg.sysid;
                    target_compid_ = msg.compid;
                    has_target_ = true;
                    connected_ = true;
                }
                if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) handle_heartbeat(msg);
            }
        }
    }

    // ~1 Hz GCS heartbeat (otopilot GUIDED komutlarını bir GCS'ten geliyormuş gibi kabul eder)
    int64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (now_ms - last_gcs_hb_ms_ >= 1000) {
        last_gcs_hb_ms_ = now_ms;
        send_heartbeat();
    }
}

bool MavlinkDriver::send_guided_cmd(float thrust, float yaw_rate) {
    if (!has_target_) return false;

    thrust = std::max(-1.0f, std::min(1.0f, thrust));
    const float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    // type_mask: bit0 roll rate, bit1 pitch rate ignore; bit7 attitude ignore.
    // Kullanılan alanlar: body_yaw_rate + thrust
    const uint8_t type_mask = (1 << 0) | (1 << 1) | (1 << 7);

    mavlink_message_t msg;
    mavlink_msg_set_attitude_target_pack(
        255, 0, &msg,
        0,  // time_boot_ms
        target_sysid_, target_compid_,
        type_mask,
        q,
        0.0f, 0.0f, yaw_rate,
        thrust
    );
    return send_message(msg);
}

} // namespace mtc_ugv_control

