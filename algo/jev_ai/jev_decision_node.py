#!/usr/bin/env python3
"""
MTC UGV — Yerel Jev AI (/v1/systemone) ROS 2 Taktik Karar Düğümü

Sensör verilerini (/scan, /odometry, /planned_path) özetleyerek yerel Jev AI
sunucusuna (Tiny-Jev / Ollama nimble / OpenJev uyumlu /v1/systemone) sorgu atar
ve yüksek seviye sürüş kararlarını /jev/decision konusuna JSON olarak yayınlar.
"""

import json
import math
import time
import urllib.error
import urllib.request

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class JevDecisionNode(Node):
    def __init__(self) -> None:
        super().__init__("jev_decision_node")

        self.declare_parameter("jev_url", "http://127.0.0.1:8090/v1/systemone")
        self.declare_parameter("jev_model", "lostargon/Tiny-Jev")
        self.declare_parameter("decision_hz", 4.0)
        self.declare_parameter("request_timeout_s", 1.2)
        self.declare_parameter("decision_topic", "/jev/decision")

        self.jev_url = self.get_parameter("jev_url").value
        self.jev_model = self.get_parameter("jev_model").value
        self.decision_hz = float(self.get_parameter("decision_hz").value)
        self.request_timeout_s = float(self.get_parameter("request_timeout_s").value)
        self.decision_topic = self.get_parameter("decision_topic").value

        # Son sensör özetleri
        self.front_min = 99.0
        self.nose_min = 99.0
        self.left_min = 99.0
        self.right_min = 99.0
        self.speed_mps = 0.0
        self.yaw_deg = 0.0
        self.planned_path_len = 0.0
        self.has_scan = False
        self.last_error_log_t = 0.0

        self.sub_scan = self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
        self.sub_odom = self.create_subscription(Odometry, "/odometry", self.odom_cb, 10)
        self.sub_path = self.create_subscription(Path, "/planned_path", self.path_cb, 10)

        self.pub_decision = self.create_publisher(String, self.decision_topic, 10)

        period = 1.0 / max(0.5, self.decision_hz)
        self.timer = self.create_timer(period, self.decision_loop)

        self.get_logger().info("==========================================================")
        self.get_logger().info("  [JEV AI] ROS 2 Taktik Karar Dugumu Baslatildi!")
        self.get_logger().info(f"  Sunucu : {self.jev_url} ({self.jev_model})")
        self.get_logger().info(f"  Frekans: {self.decision_hz:.1f} Hz -> {self.decision_topic}")
        self.get_logger().info("==========================================================")

    def scan_cb(self, msg: LaserScan) -> None:
        front = 99.0
        nose = 99.0
        left = 99.0
        right = 99.0

        angle = msg.angle_min
        inc = msg.angle_increment
        for r in msg.ranges:
            if not math.isfinite(r) or r < 0.15 or r > 20.0:
                angle += inc
                continue
            x = r * math.cos(angle)
            y = r * math.sin(angle)
            # Aracın kendi gövdesini filtrele
            if abs(x) <= 0.48 and abs(y) <= 0.35:
                angle += inc
                continue

            if x >= 0.45:
                if abs(y) <= 0.60:
                    nose = min(nose, x)
                if abs(y) <= 1.15:
                    front = min(front, x)
                if 0.60 < y <= 3.0 and x <= 5.5:
                    left = min(left, r)
                if -3.0 <= y < -0.60 and x <= 5.5:
                    right = min(right, r)
            angle += inc

        self.front_min = front
        self.nose_min = nose
        self.left_min = left
        self.right_min = right
        self.has_scan = True

    def odom_cb(self, msg: Odometry) -> None:
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.speed_mps = math.hypot(vx, vy)

        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw_deg = math.degrees(math.atan2(siny, cosy))

    def path_cb(self, msg: Path) -> None:
        if len(msg.poses) < 2:
            self.planned_path_len = 0.0
            return
        total = 0.0
        for i in range(1, len(msg.poses)):
            dx = msg.poses[i].pose.position.x - msg.poses[i - 1].pose.position.x
            dy = msg.poses[i].pose.position.y - msg.poses[i - 1].pose.position.y
            total += math.hypot(dx, dy)
        self.planned_path_len = total

    def _query_systemone(self, payload: dict) -> dict:
        body = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            self.jev_url,
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=self.request_timeout_s) as resp:
            return json.loads(resp.read().decode("utf-8"))

    @staticmethod
    def _extract_answer(resp: dict, key: str, default):
        # /v1/systemone yanıt formatlarını esnek oku
        container = resp.get("results") or resp.get("answers") or resp
        val = container.get(key, default)
        if isinstance(val, dict):
            for field in ("choice", "value", "answer", "label", "result"):
                if field in val:
                    return val[field]
        return val if val is not None else default

    def decision_loop(self) -> None:
        if not self.has_scan:
            return

        front = min(self.front_min, 15.0)
        nose = min(self.nose_min, 15.0)
        left = min(self.left_min, 15.0)
        right = min(self.right_min, 15.0)

        if nose < 1.30:
            front_status = "critical_close"
        elif front <= 4.0:
            front_status = "obstacle_ahead"
        else:
            front_status = "clear"

        if left > right + 0.4:
            open_side = "left"
        elif right > left + 0.4:
            open_side = "right"
        else:
            open_side = "both"

        state_obj = {
            "front_obstacle_m": round(front, 2),
            "nose_obstacle_m": round(nose, 2),
            "front_status": front_status,
            "left_clearance_m": round(left, 2),
            "right_clearance_m": round(right, 2),
            "more_open_side": open_side,
            "speed_mps": round(self.speed_mps, 2),
            "planned_path_m": round(self.planned_path_len, 2),
        }

        payload = {
            "model": self.jev_model,
            "state": state_obj,
            "questions": {
                "maneuver": {
                    "type": "choice",
                    "instructions": "Choose the best driving maneuver based on front_status and more_open_side.",
                    "criteria": {
                        "follow_lane": "front_status is clear",
                        "pass_left": "front_status is obstacle_ahead and more_open_side is left",
                        "pass_right": "front_status is obstacle_ahead and more_open_side is right",
                        "slow_down": "front_status is obstacle_ahead and passage is narrow",
                        "emergency_stop": "front_status is critical_close",
                        "reverse_recover": "planned_path_m < 0.5 and blocked",
                    },
                },
                "speed_mode": {
                    "type": "choice",
                    "instructions": "Select speed profile based on front_obstacle_m.",
                    "criteria": {
                        "cruise": "Clear road (>5m)",
                        "normal": "Moderate distance (2.5m-5m)",
                        "cautious": "Close obstacle (<2.5m)",
                    },
                },
                "emergency": {
                    "type": "noul",
                    "instructions": "Is front_status equal to critical_close?",
                    "threshold": 0.80,
                },
            },
        }

        t0 = time.monotonic()
        try:
            resp = self._query_systemone(payload)
            dt_ms = (time.monotonic() - t0) * 1000.0
        except (urllib.error.URLError, TimeoutError, OSError, ValueError) as exc:
            now_s = time.monotonic()
            if now_s - self.last_error_log_t > 3.0:
                self.last_error_log_t = now_s
                self.get_logger().warn(
                    f"[JEV AI] Sunucuya ulasilamadi ({self.jev_url}): {exc}. "
                    "lane_follower_node guvenli C++ DWA yedeginde devam ediyor."
                )
            return

        maneuver = str(self._extract_answer(resp, "maneuver", "follow_lane"))
        speed_mode = str(self._extract_answer(resp, "speed_mode", "normal"))
        emergency_raw = self._extract_answer(resp, "emergency", False)
        if isinstance(emergency_raw, str):
            emergency = emergency_raw.strip().lower() in ("true", "yes", "1")
        else:
            emergency = bool(emergency_raw)

        out = {
            "maneuver": maneuver,
            "speed_mode": speed_mode,
            "emergency": emergency,
            "latency_ms": round(dt_ms, 1),
            "front_m": round(front, 2),
            "left_m": round(left, 2),
            "right_m": round(right, 2),
        }

        msg = String()
        msg.data = json.dumps(out)
        self.pub_decision.publish(msg)

        self.get_logger().info(
            f"[JEV {dt_ms:.0f}ms] manevra={maneuver} | hiz={speed_mode} | acil={emergency} "
            f"(on={front:.2f}m, sol={left:.2f}m, sag={right:.2f}m)"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JevDecisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
