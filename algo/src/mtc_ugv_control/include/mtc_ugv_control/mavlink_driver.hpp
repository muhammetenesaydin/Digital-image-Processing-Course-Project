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

    /// ArduRover custom_mode: 0=MANUAL, 4=HOLD, 10=AUTO, 15=GUIDED
    static constexpr uint32_t ROVER_MODE_GUIDED = 15;
    uint32_t custom_mode() const { return custom_mode_; }
    bool is_guided() const { return heartbeat_seen_ && custom_mode_ == ROVER_MODE_GUIDED; }

    /**
     * @brief Soketteki tüm gelen paketleri okur (bloklamaz); otopilot HEARTBEAT'inden
     *        mod ve arm durumunu günceller, ~1 Hz GCS heartbeat gönderir. Her döngüde çağrılmalı.
     */
    void poll();

    bool wait_for_heartbeat(int timeout_ms = 3000);
    bool set_mode_manual();
    bool set_param(const std::string& param_id, float value, uint8_t param_type = MAV_PARAM_TYPE_REAL32);
    bool arm(bool do_arm);

    /**
     * @brief GUIDED modda hız + dönüş hızı komutu (SET_ATTITUDE_TARGET: thrust = hız, body_yaw_rate).
     * @param thrust    -1..+1: WP_SPEED'in oranı (+ ileri, - geri, 0 = dur)
     * @param yaw_rate  rad/s, MAVLink/NED işareti: + = SAĞA (saat yönü)
     */
    bool send_guided_cmd(float thrust, float yaw_rate);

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
    void handle_heartbeat(const mavlink_message_t& msg);

    int sock_fd_{-1};
    int udp_port_{14551};
    struct sockaddr_in target_addr_;
    bool has_target_{false};
    bool connected_{false};
    bool armed_{false};
    bool heartbeat_seen_{false};
    uint32_t custom_mode_{0};
    int64_t last_gcs_hb_ms_{0};
    uint8_t target_sysid_{1};
    uint8_t target_compid_{1};
};

} // namespace mtc_ugv_control

