#include "rover_nav_cpp/mavlink_driver.hpp"

#include <iostream>
#include <cstring>
#include <unistd.h>
#include <fcntl.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <chrono>
#include <thread>

#include "mavlink/common/mavlink.h"

namespace rover_nav {

MavlinkDriver::MavlinkDriver() = default;

MavlinkDriver::~MavlinkDriver() {
    close_connection();
}

bool MavlinkDriver::init(int listen_port) {
    close_connection();

    sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (sockfd_ < 0) {
        std::cerr << "[MavlinkDriver] Soket oluşturulamadı!" << std::endl;
        return false;
    }

    // Soketi non-blocking yap
    int flags = fcntl(sockfd_, F_GETFL, 0);
    fcntl(sockfd_, F_SETFL, flags | O_NONBLOCK);

    // SO_REUSEADDR ayarla
    int opt = 1;
    setsockopt(sockfd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    // MAVProxy'nin --out 127.0.0.1:14551 çıkışını dinlemek için 14551'e bind et
    struct sockaddr_in local_addr{};
    local_addr.sin_family = AF_INET;
    local_addr.sin_addr.s_addr = INADDR_ANY;
    local_addr.sin_port = htons(listen_port);

    if (bind(sockfd_, (struct sockaddr*)&local_addr, sizeof(local_addr)) < 0) {
        std::cerr << "[MavlinkDriver] Port " << listen_port << " bind edilemedi!" << std::endl;
        close(sockfd_);
        sockfd_ = -1;
        return false;
    }

    std::memset(&target_addr_, 0, sizeof(target_addr_));
    connected_ = true;
    return true;
}

void MavlinkDriver::close_connection() {
    if (sockfd_ >= 0) {
        stop();
        close(sockfd_);
        sockfd_ = -1;
    }
    connected_ = false;
    armed_ = false;
}

bool MavlinkDriver::send_message(const void* msg_buf, uint16_t len) {
    if (sockfd_ < 0) return false;
    if (target_addr_.sin_family != AF_INET) return false;
    ssize_t sent = sendto(sockfd_, msg_buf, len, 0,
                          (struct sockaddr*)&target_addr_, sizeof(target_addr_));
    return sent == (ssize_t)len;
}

bool MavlinkDriver::wait_for_heartbeat(int timeout_ms) {
    if (sockfd_ < 0) return false;

    auto start = std::chrono::steady_clock::now();
    uint8_t buf[2048];
    mavlink_message_t msg;
    mavlink_status_t status;

    while (std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now() - start).count() < timeout_ms) {

        struct sockaddr_in from_addr{};
        socklen_t from_len = sizeof(from_addr);
        ssize_t bytes = recvfrom(sockfd_, buf, sizeof(buf), 0,
                                 (struct sockaddr*)&from_addr, &from_len);

        if (bytes > 0) {
            for (ssize_t i = 0; i < bytes; ++i) {
                if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
                    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                        target_sys_ = msg.sysid;
                        target_comp_ = msg.compid;
                        target_addr_ = from_addr;  // MAVProxy'nin kaynak adresi
                        return true;
                    }
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
}

bool MavlinkDriver::set_param(const std::string& param_name, float value, uint8_t param_type) {
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];

    char param_id[17]{};
    std::strncpy(param_id, param_name.c_str(), 16);

    mavlink_msg_param_set_pack(sysid_, compid_, &msg,
                               target_sys_, target_comp_,
                               param_id, value, param_type);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    return send_message(buf, len);
}

bool MavlinkDriver::set_mode_manual() {
    // ArduRover MANUAL mode = custom_mode 0
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];

    mavlink_msg_set_mode_pack(sysid_, compid_, &msg,
                              target_sys_,
                              MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                              0); // 0 = MANUAL
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    return send_message(buf, len);
}

bool MavlinkDriver::arm(bool do_arm) {
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];

    float param1 = do_arm ? 1.0f : 0.0f;
    mavlink_msg_command_long_pack(sysid_, compid_, &msg,
                                  target_sys_, target_comp_,
                                  MAV_CMD_COMPONENT_ARM_DISARM,
                                  0, param1, 0, 0, 0, 0, 0, 0);
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    bool ok = send_message(buf, len);
    if (ok) {
        armed_ = do_arm;
    }
    return ok;
}

bool MavlinkDriver::send_rc_override(uint16_t steer_pwm, uint16_t throttle_pwm) {
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];

    mavlink_msg_rc_channels_override_pack(sysid_, compid_, &msg,
                                          target_sys_, target_comp_,
                                          steer_pwm,     // ch1: Steering
                                          0,             // ch2
                                          throttle_pwm,  // ch3: Throttle
                                          0, 0, 0, 0, 0,
                                          0, 0, 0, 0, 0,
                                          0, 0, 0, 0, 0); // ch4..ch18
    uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    return send_message(buf, len);
}

void MavlinkDriver::stop() {
    send_rc_override(1500, 1500);
}

} // namespace rover_nav

