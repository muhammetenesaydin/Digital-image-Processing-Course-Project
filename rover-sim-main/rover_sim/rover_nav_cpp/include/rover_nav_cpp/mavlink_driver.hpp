#pragma once

#include <string>
#include <cstdint>
#include <netinet/in.h>

namespace rover_nav {

class MavlinkDriver {
public:
    MavlinkDriver();
    ~MavlinkDriver();

    bool init(int listen_port = 14551);
    void close_connection();

    bool wait_for_heartbeat(int timeout_ms = 3000);
    bool set_param(const std::string& param_name, float value, uint8_t param_type);
    bool set_mode_manual();
    bool arm(bool do_arm = true);
    bool send_rc_override(uint16_t steer_pwm, uint16_t throttle_pwm);
    void stop();

    bool is_armed() const { return armed_; }
    bool is_connected() const { return connected_; }

private:
    bool send_message(const void* msg_buf, uint16_t len);

    int sockfd_{-1};
    struct sockaddr_in target_addr_{};
    uint8_t sysid_{255};      // GCS / Companion system ID
    uint8_t compid_{190};     // Companion computer ID
    uint8_t target_sys_{1};   // ArduPilot target system ID
    uint8_t target_comp_{1};  // ArduPilot target component ID
    bool connected_{false};
    bool armed_{false};
};

} // namespace rover_nav

