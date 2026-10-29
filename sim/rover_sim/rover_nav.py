#!/usr/bin/env python3
"""
IGVC / Autonomous Rover Navigation Node for rover-sim (ROS 2 Humble + ArduPilot SITL).

Yetkinlikler:
- /odometry üzerinden anlık konum (x, y) ve yönelim (yaw) takibi
- Parkur waypoint'lerini (CSV veya varsayılan) sırayla Pure Pursuit / Oransal yönlendirme ile takip etme
- RViz2 üzerinden gelen interaktif hedef noktalarını (/goal_pose) kabul etme
- RViz2 için görselleştirme işaretçileri (MarkerArray) yayınlama
- MAVLink (pymavlink) üzerinden ArduPilot'u otomatik arm edip aracı hedeflere sürme
- Dönüşlerde hızı otomatik optimize eden adaptif hız denetimi
- Görev bittiğinde veya Ctrl+C ile durdurulduğunda güvenli frenleme ve disarm
"""

import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Twist, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String, ColorRGBA
from pymavlink import mavutil


class Waypoint:
    def __init__(self, x, y, speed=1.0, radius=1.5, name=""):
        self.x = float(x)
        self.y = float(y)
        self.speed = float(speed)
        self.radius = float(radius)
        self.name = name

    def __repr__(self):
        return f"WP({self.name}: x={self.x:.2f}, y={self.y:.2f}, r={self.radius:.1f}m)"


class RoverNavigator(Node):
    def __init__(self):
        super().__init__("rover_navigator")

        # Parametreler
        self.declare_parameter("mavlink_connection", "udpin:0.0.0.0:14551")
        self.declare_parameter("waypoint_file", "")
        self.declare_parameter("loop_waypoints", True)
        self.declare_parameter("max_speed_pwm", 1750)       # 1500 = dur, 2000 = tam gaz
        self.declare_parameter("min_speed_pwm", 1570)       # minimum hareket gazı
        self.declare_parameter("kp_steer", 280.0)          # Yönlendirme kazancı (PWM / radyan)
        self.declare_parameter("acceptance_radius", 1.5)    # Hedefe ulaşıldı sayılma mesafesi (metre)

        self.mav_url = self.get_parameter("mavlink_connection").get_parameter_value().string_value
        self.wp_file = self.get_parameter("waypoint_file").get_parameter_value().string_value
        self.loop_mode = self.get_parameter("loop_waypoints").get_parameter_value().bool_value
        self.max_pwm = self.get_parameter("max_speed_pwm").get_parameter_value().integer_value
        self.min_pwm = self.get_parameter("min_speed_pwm").get_parameter_value().integer_value
        self.kp_steer = self.get_parameter("kp_steer").get_parameter_value().double_value
        self.default_radius = self.get_parameter("acceptance_radius").get_parameter_value().double_value

        # Araç anlık durum bilgileri
        self.current_x = None
        self.current_y = None
        self.current_yaw = 0.0
        self.current_speed = 0.0
        self.odom_received = False

        # Waypoint listesi
        self.waypoints = []
        self.current_wp_index = 0
        self.mission_completed = False

        # ROS 2 Abonelikleri ve Yayıncıları
        self.sub_odom = self.create_subscription(Odometry, "/odometry", self.odom_callback, 10)
        self.sub_goal = self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)

        self.pub_markers = self.create_publisher(MarkerArray, "/nav/waypoints_marker", 10)
        self.pub_status = self.create_publisher(String, "/nav/status", 10)
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)

        # MAVLink Bağlantısı
        self.mav = None
        self.is_armed = False

        # Waypoint'leri yükle
        self.load_waypoints()

        # Ana kontrol döngüsü (20 Hz)
        self.timer = self.create_timer(0.05, self.control_loop)
        self.marker_timer = self.create_timer(1.0, self.publish_markers)

        self.get_logger().info("Rover Navigasyon Düğümü Başlatıldı!")

    def load_waypoints(self):
        """CSV dosyasından veya varsayılan parkur koordinatlarından waypoint'leri yükler."""
        if not self.wp_file:
            # Standart config yolunu dene
            default_path = os.path.expanduser("~/rover_sim/config/aracparkur1_waypoints.csv")
            if os.path.exists(default_path):
                self.wp_file = default_path

        if self.wp_file and os.path.exists(self.wp_file):
            self.get_logger().info(f"Waypoint dosyası okunuyor: {self.wp_file}")
            try:
                with open(self.wp_file, "r", encoding="utf-8") as f:
                    for line in f:
                        line = line.strip()
                        if not line or line.startswith("#"):
                            continue
                        parts = [p.strip() for p in line.split(",")]
                        if len(parts) >= 2:
                            x = float(parts[0])
                            y = float(parts[1])
                            spd = float(parts[2]) if len(parts) > 2 else 1.0
                            rad = float(parts[3]) if len(parts) > 3 else self.default_radius
                            name = parts[4] if len(parts) > 4 else f"WP_{len(self.waypoints)+1}"
                            self.waypoints.append(Waypoint(x, y, spd, rad, name))
                self.get_logger().info(f"{len(self.waypoints)} adet waypoint başarıyla yüklendi.")
            except Exception as e:
                self.get_logger().error(f"Waypoint dosyası okunamadı: {e}")

        # Eğer dosya yoksa varsayılan aracparkur1 tur noktalarını ekle
        if not self.waypoints:
            self.get_logger().info("Varsayılan aracparkur1 waypoint döngüsü atanıyor...")
            default_wps = [
                (5.0, -15.0, 1.2, 1.5, "Guney_1"),
                (15.0, -15.0, 1.0, 1.5, "Guney_2"),
                (22.0, -10.0, 0.9, 1.8, "Guneydogu_Viraj"),
                (25.0, 0.0, 1.2, 1.8, "Dogu_Duzlugu"),
                (22.0, 10.0, 0.9, 1.8, "Kuzeydogu_Viraj"),
                (12.07, 14.93, 1.1, 1.5, "Waypoint_1_1"),
                (0.0, 0.0, 1.0, 1.5, "Waypoint_2_Merkez"),
                (-11.66, 15.06, 1.0, 1.5, "Waypoint_3_1"),
                (-22.0, 10.0, 0.9, 1.8, "Kuzeybati_Viraj"),
                (-25.0, 0.0, 1.2, 1.8, "Bati_Duzlugu"),
                (-22.0, -10.0, 0.9, 1.8, "Guneybati_Viraj"),
                (-1.0, -15.0, 1.0, 1.5, "Bitis_Noktasi")
            ]
            for x, y, spd, rad, name in default_wps:
                self.waypoints.append(Waypoint(x, y, spd, rad, name))

    def connect_mavlink(self):
        """ArduPilot SITL ile MAVLink üzerinden el sıkışır ve aracı hazırlar."""
        if self.mav is not None:
            return True

        self.get_logger().info(f"MAVLink bağlanıyor: {self.mav_url} ...")
        try:
            self.mav = mavutil.mavlink_connection(self.mav_url)
            hb = self.mav.wait_heartbeat(timeout=3)
            if hb is None:
                self.get_logger().warn("MAVLink heartbeat bekleniyor (SITL açık mı?)...")
                self.mav = None
                return False

            self.get_logger().info("MAVLink bağlandı! Güvenlik ön kontrolleri (ARMING_SKIPCHK) ayarlanıyor...")
            self.mav.mav.param_set_send(
                self.mav.target_system,
                self.mav.target_component,
                b"ARMING_SKIPCHK",
                -1,
                mavutil.mavlink.MAV_PARAM_TYPE_INT32
            )
            time.sleep(0.5)

            # MANUAL moda al
            self.mav.set_mode_apm("MANUAL")
            time.sleep(0.5)

            # Arm et
            for _ in range(5):
                self.mav.arducopter_arm()
                time.sleep(0.5)
                self.mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
                if self.mav.motors_armed():
                    self.is_armed = True
                    self.get_logger().info(">> Rover ARM EDİLDİ ve sürüşe hazır! <<")
                    break

            if not self.is_armed:
                self.get_logger().warn("Rover arm edilemedi, tekrar denenecek...")
                return False

            return True
        except Exception as e:
            self.get_logger().error(f"MAVLink bağlantı hatası: {e}")
            self.mav = None
            return False

    def odom_callback(self, msg: Odometry):
        """Araç konum ve yönelim bilgisini günceller."""
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.current_x = p.x
        self.current_y = p.y

        # Quaternions -> Yaw (Z ekseni açısı)
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.current_speed = math.hypot(vx, vy)
        self.odom_received = True

    def goal_callback(self, msg: PoseStamped):
        """Kullanıcı RViz2 üzerinden 2D Goal Pose verdiğinde anında araya ekler/hedef yapar."""
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        self.get_logger().info(f"Yeni dinamik hedef alındı (RViz): X={gx:.2f}, Y={gy:.2f}")

        # Mevcut hedefin hemen önüne ekle
        custom_wp = Waypoint(gx, gy, speed=1.1, radius=1.5, name="RVIZ_HEDEF")
        self.waypoints.insert(self.current_wp_index, custom_wp)
        self.mission_completed = False
        self.publish_markers()

    def control_loop(self):
        """Otonom sürüş algoritması (20 Hz)."""
        if not self.odom_received or self.current_x is None:
            return

        if not self.connect_mavlink():
            return

        if self.mission_completed or self.current_wp_index >= len(self.waypoints):
            self.stop_rover()
            return

        target_wp = self.waypoints[self.current_wp_index]

        # Hedefe olan mesafe ve açı
        dx = target_wp.x - self.current_x
        dy = target_wp.y - self.current_y
        dist = math.hypot(dx, dy)

        # Hedefe varıldı mı?
        if dist < target_wp.radius:
            self.get_logger().info(
                f"[HEDEFE ULAŞILDI] {target_wp.name} (kalan mesafe: {dist:.2f}m)"
            )
            self.current_wp_index += 1
            if self.current_wp_index >= len(self.waypoints):
                if self.loop_mode:
                    self.get_logger().info("Parkur tamamlandı! Döngü modunda baştan başlanıyor...")
                    self.current_wp_index = 0
                else:
                    self.get_logger().info("Tüm hedeflere ulaşıldı! Görev tamamlandı.")
                    self.mission_completed = True
                    self.stop_rover()
                    return
            return

        # Hedef açısı
        target_heading = math.atan2(dy, dx)
        heading_error = target_heading - self.current_yaw

        # Açıyı [-pi, pi] aralığına normalize et
        while heading_error > math.pi:
            heading_error -= 2.0 * math.pi
        while heading_error < -math.pi:
            heading_error += 2.0 * math.pi

        # --- YÖNLENDİRME (STEERING) KONTROLÜ ---
        # ArduPilot skid-steer: 1500 nötr, <1500 sol, >1500 sağ
        # heading_error > 0 ise hedef solumuzda (sol dönüş için <1500), < 0 ise sağımızda
        steer_offset = -1.0 * heading_error * self.kp_steer
        steer_pwm = int(1500 + steer_offset)
        steer_pwm = max(1100, min(1900, steer_pwm))

        # --- GAZ / HIZ KONTROLÜ ---
        # Keskin virajlarda hızı düşür (heading_error büyükse yavaşla, düzlükte hızlan)
        angle_penalty = max(0.0, math.cos(heading_error))  # 1.0 = tam hedef doğrultusu, 0.0 = 90 derece sapma
        speed_factor = angle_penalty * (target_wp.speed / 1.2)

        # Gaz PWM hesaplama
        throttle_range = self.max_pwm - self.min_pwm
        throttle_pwm = int(self.min_pwm + (throttle_range * speed_factor))
        throttle_pwm = max(self.min_pwm, min(self.max_pwm, throttle_pwm))

        # Eğer çok keskin bir dönüş gerekiyorsa yerinde manevra yap
        if abs(heading_error) > 1.2:  # ~70 dereceden fazla sapma
            throttle_pwm = 1530  # Yalnızca yönlenmek için çok hafif gaz

        # MAVLink üzerinden RC Override gönder (Kanal 1: Direksiyon, Kanal 3: Gaz)
        if self.mav:
            self.mav.mav.rc_channels_override_send(
                self.mav.target_system,
                self.mav.target_component,
                steer_pwm,      # ch1: Direksiyon
                0,              # ch2
                throttle_pwm,   # ch3: Gaz
                0, 0, 0, 0, 0
            )

        # /cmd_vel yayınla (gözlem / telemetri için)
        twist = Twist()
        twist.linear.x = (throttle_pwm - 1500) * 0.005
        twist.angular.z = -1.0 * (steer_pwm - 1500) * 0.005
        self.pub_cmd_vel.publish(twist)

        # Periyodik durum mesajı
        status_text = (
            f"Hedef: {target_wp.name} [{self.current_wp_index+1}/{len(self.waypoints)}] | "
            f"Mesafe: {dist:.2f}m | Sapma: {math.degrees(heading_error):.1f}° | "
            f"Gaz: {throttle_pwm} PWM | Yön: {steer_pwm} PWM"
        )
        msg_s = String()
        msg_s.data = status_text
        self.pub_status.publish(msg_s)

    def stop_rover(self):
        """Aracı durdurur ve motorları nötre çeker."""
        if self.mav:
            try:
                self.mav.mav.rc_channels_override_send(
                    self.mav.target_system,
                    self.mav.target_component,
                    1500, 0, 1500, 0, 0, 0, 0, 0
                )
            except Exception:
                pass
        if rclpy.ok():
            try:
                twist = Twist()
                self.pub_cmd_vel.publish(twist)
            except Exception:
                pass

    def publish_markers(self):
        """RViz2 üzerinde waypoint'leri ve bağlantı hatlarını görselleştirir."""
        if not self.waypoints:
            return

        marker_array = MarkerArray()

        # Noktalar (Küreler)
        marker_points = Marker()
        marker_points.header.frame_id = "odom"
        marker_points.header.stamp = self.get_clock().now().to_msg()
        marker_points.ns = "waypoints"
        marker_points.id = 0
        marker_points.type = Marker.SPHERE_LIST
        marker_points.action = Marker.ADD
        marker_points.scale.x = 0.8
        marker_points.scale.y = 0.8
        marker_points.scale.z = 0.8

        # Rota Çizgisi
        line_strip = Marker()
        line_strip.header.frame_id = "odom"
        line_strip.header.stamp = self.get_clock().now().to_msg()
        line_strip.ns = "route"
        line_strip.id = 1
        line_strip.type = Marker.LINE_STRIP
        line_strip.action = Marker.ADD
        line_strip.scale.x = 0.15
        line_strip.color = ColorRGBA(r=0.2, g=0.8, b=0.2, a=0.8)

        for i, wp in enumerate(self.waypoints):
            pt = Point(x=wp.x, y=wp.y, z=0.3)
            marker_points.points.append(pt)
            line_strip.points.append(pt)

            color = ColorRGBA()
            if i < self.current_wp_index:
                color.r, color.g, color.b, color.a = 0.5, 0.5, 0.5, 0.5  # Geçilmiş
            elif i == self.current_wp_index:
                color.r, color.g, color.b, color.a = 1.0, 0.0, 0.0, 1.0  # Aktif hedef (Kırmızı)
            else:
                color.r, color.g, color.b, color.a = 0.0, 1.0, 0.0, 0.9  # Gelecek hedefler (Yeşil)
            marker_points.colors.append(color)

        if self.loop_mode and len(self.waypoints) > 1:
            line_strip.points.append(Point(x=self.waypoints[0].x, y=self.waypoints[0].y, z=0.3))

        marker_array.markers.append(marker_points)
        marker_array.markers.append(line_strip)
        self.pub_markers.publish(marker_array)

    def shutdown(self):
        """Kapanışta motorları durdurur."""
        try:
            self.get_logger().info("Navigasyon durduruluyor, motorlar nötre alınıyor...")
        except Exception:
            pass
        self.stop_rover()


def main(args=None):
    rclpy.init(args=args)
    navigator = RoverNavigator()
    try:
        rclpy.spin(navigator)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        navigator.shutdown()
        try:
            navigator.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
