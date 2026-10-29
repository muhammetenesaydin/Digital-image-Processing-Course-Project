#pragma once

#include <string>
#include <cstdint>
#include <netinet/in.h>

#include "mavlink/common/mavlink.h"

namespace mtc_ugv_control {

class MavlinkDriver {
public:
    MavlinkDriver();
    ~MavlinkDriver();

    bool init(int udp_port = 14551);
    void stop();

    bool is_connected() const { return connected_; }
    bool is_armed() const { return armed_; }

    bool wait_for_heartbeat(int timeout_ms = 3000);
    bool set_mode_manual();
    bool set_param(const std::string& param_id, float value, uint8_t param_type = MAV_PARAM_TYPE_REAL32);
    bool arm(bool do_arm);

    /**
     * @brief RC kanallarını ezerek doğrudan direksiyon ve gaz kontrolü sağlar.
     * @param steer_pwm Direksiyon PWM (1000: Tam Sol, 1500: Düz, 2000: Tam Sağ)
     * @param throttle_pwm Gaz PWM (1000: Tam Geri, 1500: Dur, 2000: Tam İleri)
     */
    bool send_rc_override(uint16_t steer_pwm, uint16_t throttle_pwm);

private:
    void send_heartbeat();
    bool send_message(const mavlink_message_t& msg);
    bool receive_packet(mavlink_message_t& msg, int timeout_ms = 100);

    int sock_fd_{-1};
    int udp_port_{14551};
    struct sockaddr_in target_addr_;
    bool has_target_{false};
    bool connected_{false};
    bool armed_{false};
    uint8_t target_sysid_{1};
    uint8_t target_compid_{1};
};

} // namespace mtc_ugv_control

