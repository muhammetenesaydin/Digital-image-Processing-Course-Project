#pragma once

#include <arpa/inet.h>
#include <netdb.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <string>

namespace mtc_ugv_navigation {

struct JevSensorState {
    double front_m{15.0};
    double nose_m{15.0};
    double left_m{15.0};
    double right_m{15.0};
    double obs_cte{0.0};  // +: engel serit merkezinin solunda (sag acik), -: saginda (sol acik)
    double speed_mps{0.0};
    double planned_path_m{0.0};
    bool has_scan{false};
};

struct JevDecision {
    std::string maneuver{"follow_lane"};
    std::string speed_mode{"normal"};
    bool emergency{false};
    double latency_ms{0.0};
    std::string summary_json;
    bool valid{false};
};

/**
 * @brief Sıfır bağımlılıklı POSIX TCP/HTTP /v1/systemone istemcisi.
 *        Yerel Tiny-Jev (8090) veya Ollama nimble (11434) sunucusuna doğrudan C++'tan sorgu atar.
 */
class JevClient {
public:
    void configure(const std::string& host, int port, const std::string& path, const std::string& model) {
        host_ = host;
        port_ = port;
        path_ = path;
        model_ = model;
    }

    bool query(const JevSensorState& st, JevDecision& out, int timeout_ms = 1200) const {
        if (!st.has_scan) return false;

        const double front = (st.front_m > 15.0) ? 15.0 : st.front_m;
        const double nose = (st.nose_m > 15.0) ? 15.0 : st.nose_m;
        const double left = (st.left_m > 15.0) ? 15.0 : st.left_m;
        const double right = (st.right_m > 15.0) ? 15.0 : st.right_m;

        std::string front_status = "clear";
        if (nose < 1.90) {
            front_status = "critical_close";
        } else if (front <= 5.0) {
            front_status = "obstacle_ahead";
        }

        std::string open_side = (st.obs_cte <= 0.0) ? "left" : "right";
        if (left > right + 0.5) {
            open_side = "left";
        } else if (right > left + 0.5) {
            open_side = "right";
        }

        std::ostringstream body;
        body << std::fixed << std::setprecision(2);
        body << "{"
             << "\"model\":\"" << model_ << "\","
             << "\"state\":{"
             << "\"front_obstacle_m\":" << front << ","
             << "\"nose_obstacle_m\":" << nose << ","
             << "\"front_status\":\"" << front_status << "\","
             << "\"left_clearance_m\":" << left << ","
             << "\"right_clearance_m\":" << right << ","
             << "\"more_open_side\":\"" << open_side << "\","
             << "\"speed_mps\":" << st.speed_mps << ","
             << "\"planned_path_m\":" << st.planned_path_m
             << "},"
             << "\"questions\":{"
             << "\"maneuver\":{"
             << "\"type\":\"choice\","
             << "\"instructions\":\"Choose steering maneuver: follow_lane if clear, pass_left or pass_right if obstacle_ahead according to more_open_side, emergency_stop if critical_close.\","
             << "\"criteria\":{"
             << "\"follow_lane\":\"front_status is clear\","
             << "\"pass_left\":\"front_status is obstacle_ahead and more_open_side is left\","
             << "\"pass_right\":\"front_status is obstacle_ahead and more_open_side is right\","
             << "\"emergency_stop\":\"front_status is critical_close\""
             << "}"
             << "},"
             << "\"speed_mode\":{"
             << "\"type\":\"choice\","
             << "\"instructions\":\"Select speed profile based on front_obstacle_m.\","
             << "\"criteria\":{"
             << "\"cruise\":\"Clear road (>5m)\","
             << "\"normal\":\"Moderate distance (2.5m-5m)\","
             << "\"cautious\":\"Close obstacle (<2.5m)\""
             << "}"
             << "},"
             << "\"emergency\":{"
             << "\"type\":\"noul\","
             << "\"instructions\":\"Is front_status equal to critical_close?\","
             << "\"threshold\":0.80"
             << "}"
             << "}"
             << "}";

        const std::string payload = body.str();
        const auto t0 = std::chrono::steady_clock::now();

        std::string resp_body;
        if (!http_post(payload, resp_body, timeout_ms)) {
            return false;
        }

        const auto t1 = std::chrono::steady_clock::now();
        const double dt_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        out.maneuver = extract_nested_string(resp_body, "maneuver", "choice", "follow_lane");
        out.speed_mode = extract_nested_string(resp_body, "speed_mode", "choice", "normal");
        out.emergency = extract_nested_bool(resp_body, "emergency", "value", false);
        out.latency_ms = dt_ms;
        out.valid = true;

        std::ostringstream summary;
        summary << std::fixed << std::setprecision(2)
                << "{\"maneuver\":\"" << out.maneuver
                << "\",\"speed_mode\":\"" << out.speed_mode
                << "\",\"emergency\":" << (out.emergency ? "true" : "false")
                << ",\"latency_ms\":" << std::setprecision(1) << dt_ms
                << ",\"front_m\":" << std::setprecision(2) << front
                << ",\"left_m\":" << left
                << ",\"right_m\":" << right
                << ",\"source\":\"cpp\"}";
        out.summary_json = summary.str();
        return true;
    }

private:
    bool http_post(const std::string& body, std::string& resp_body, int timeout_ms) const {
        const int sock = ::socket(AF_INET, SOCK_STREAM, 0);
        if (sock < 0) return false;

        struct timeval tv;
        tv.tv_sec = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000;
        ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        ::setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        struct sockaddr_in addr;
        std::memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port_));
        if (::inet_pton(AF_INET, host_.c_str(), &addr.sin_addr) <= 0) {
            struct hostent* he = ::gethostbyname(host_.c_str());
            if (!he || !he->h_addr_list[0]) {
                ::close(sock);
                return false;
            }
            std::memcpy(&addr.sin_addr, he->h_addr_list[0], static_cast<size_t>(he->h_length));
        }

        if (::connect(sock, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
            ::close(sock);
            return false;
        }

        std::ostringstream req;
        req << "POST " << path_ << " HTTP/1.1\r\n"
            << "Host: " << host_ << ":" << port_ << "\r\n"
            << "Content-Type: application/json\r\n"
            << "Content-Length: " << body.size() << "\r\n"
            << "Connection: close\r\n\r\n"
            << body;

        const std::string req_str = req.str();
        size_t sent = 0;
        while (sent < req_str.size()) {
            const ssize_t n = ::send(sock, req_str.data() + sent, req_str.size() - sent, MSG_NOSIGNAL);
            if (n <= 0) {
                ::close(sock);
                return false;
            }
            sent += static_cast<size_t>(n);
        }

        std::string raw;
        char buf[4096];
        for (;;) {
            const ssize_t n = ::recv(sock, buf, sizeof(buf), 0);
            if (n <= 0) break;
            raw.append(buf, static_cast<size_t>(n));
        }
        ::close(sock);

        const auto hdr_end = raw.find("\r\n\r\n");
        if (hdr_end == std::string::npos) return false;
        if (raw.find("200 OK") == std::string::npos) return false;

        resp_body = raw.substr(hdr_end + 4);
        return !resp_body.empty();
    }

    static std::string extract_nested_string(
        const std::string& json,
        const std::string& section,
        const std::string& field,
        const std::string& fallback) {
        const auto sec_pos = json.find("\"" + section + "\"");
        if (sec_pos == std::string::npos) return fallback;
        const auto field_pos = json.find("\"" + field + "\"", sec_pos);
        if (field_pos == std::string::npos) return fallback;
        const auto colon = json.find(':', field_pos + field.size() + 2);
        if (colon == std::string::npos) return fallback;
        const auto q1 = json.find('"', colon + 1);
        if (q1 == std::string::npos) return fallback;
        const auto q2 = json.find('"', q1 + 1);
        if (q2 == std::string::npos) return fallback;
        return json.substr(q1 + 1, q2 - q1 - 1);
    }

    static bool extract_nested_bool(
        const std::string& json,
        const std::string& section,
        const std::string& field,
        bool fallback) {
        const auto sec_pos = json.find("\"" + section + "\"");
        if (sec_pos == std::string::npos) return fallback;
        const auto field_pos = json.find("\"" + field + "\"", sec_pos);
        if (field_pos == std::string::npos) return fallback;
        const auto colon = json.find(':', field_pos + field.size() + 2);
        if (colon == std::string::npos) return fallback;
        const auto sub = json.substr(colon + 1, 16);
        if (sub.find("true") != std::string::npos) return true;
        if (sub.find("false") != std::string::npos) return false;
        return fallback;
    }

    std::string host_{"127.0.0.1"};
    int port_{8090};
    std::string path_{"/v1/systemone"};
    std::string model_{"lostargon/Tiny-Jev"};
};

}  // namespace mtc_ugv_navigation
