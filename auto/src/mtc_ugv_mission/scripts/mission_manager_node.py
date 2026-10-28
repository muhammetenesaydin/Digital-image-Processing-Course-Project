#!/usr/bin/env python3
import rospy
from std_msgs.msg import String, Bool
from mtc_ugv_msgs.msg import MissionGoal, NavStatus

class MissionManager:
    def __init__(self):
        rospy.init_node("mission_manager_node", anonymous=False)

        # Durumlar: IDLE -> LANE_FOLLOW -> GO_WP1 -> GO_WP2 -> FACE_SEARCH -> GO_WP3 -> FINISH
        self.state = "IDLE"
        self.start_time = None

        # Yayıncılar
        self.goal_pub = rospy.Publisher("/mission/goal", MissionGoal, queue_size=10)
        self.state_pub = rospy.Publisher("/mission/state", String, queue_size=10)
        self.enable_face_pub = rospy.Publisher("/vision/enable_face_search", Bool, queue_size=1)
        self.set_auto_pub = rospy.Publisher("/vehicle/set_autonomous", Bool, queue_size=1)

        # Aboneler
        self.start_sub = rospy.Subscriber("/mission/start_trigger", Bool, self.start_callback, queue_size=1)
        self.nav_status_sub = rospy.Subscriber("/nav/status", NavStatus, self.nav_status_callback, queue_size=10)
        self.face_status_sub = rospy.Subscriber("/vision/face_status", String, self.face_status_callback, queue_size=10)

        # 5 Hz Durum Döngüsü
        self.timer = rospy.Timer(rospy.Duration(0.2), self.loop)
        rospy.loginfo("MTC UGV Mission Manager Baslatildi. Baslangic Durumu: IDLE")

    def start_callback(self, msg):
        if msg.data and self.state == "IDLE":
            self.state = "LANE_FOLLOW"
            self.start_time = rospy.Time.now()
            self.set_auto_pub.publish(Bool(data=True)) # Otonom modu aktif et
            rospy.loginfo("YARIS BASLADI! Durum -> LANE_FOLLOW")

            # İlk hedef: Şerit Takibi Modu
            goal = MissionGoal()
            goal.goal_type = MissionGoal.MODE_LANE_FOLLOW
            goal.target_speed = 1.0 # 1 m/s (~3.6 km/h)
            self.goal_pub.publish(goal)

    def nav_status_callback(self, msg):
        if msg.status == NavStatus.STATUS_REACHED:
            if self.state == "LANE_FOLLOW" or self.state == "GO_WP1":
                self.state = "GO_WP2"
                rospy.loginfo("WP1 Ulasildi! Yeni Durum -> GO_WP2")
                self.send_waypoint_goal(2)

            elif self.state == "GO_WP2":
                self.state = "FACE_SEARCH"
                rospy.loginfo("WP2 Ulasildi! Yeni Durum -> FACE_SEARCH (Yuz Arama & Lazer)")
                self.enable_face_pub.publish(Bool(data=True))

            elif self.state == "GO_WP3":
                self.state = "FINISH"
                rospy.loginfo("WP3 Ulasildi! GOREV BASARIYLA TAMAMLANDI!")
                self.set_auto_pub.publish(Bool(data=False))

    def face_status_callback(self, msg):
        if self.state == "FACE_SEARCH":
            if msg.data in ["TARGET_FOUND", "TIMEOUT"]:
                rospy.loginfo("Yuz Gorevi Tamamlandi (%s). Yeni Durum -> GO_WP3", msg.data)
                self.enable_face_pub.publish(Bool(data=False))
                self.state = "GO_WP3"
                self.send_waypoint_goal(3)

    def send_waypoint_goal(self, wp_idx):
        goal = MissionGoal()
        goal.goal_type = MissionGoal.MODE_WAYPOINT
        goal.target_speed = 1.2
        # Parametreden koordinatları al
        wp_param = rospy.get_param(f"~wp{wp_idx}", {"lat": 0.0, "lon": 0.0})
        goal.latitude = wp_param["lat"]
        goal.longitude = wp_param["lon"]
        self.goal_pub.publish(goal)

    def loop(self, event):
        self.state_pub.publish(String(data=self.state))
        if self.start_time and (rospy.Time.now() - self.start_time).to_sec() > 480.0:
            if self.state != "FINISH":
                rospy.logwarn("8 DAKIKALIK YARISMA SURESI DOLDU! ARAC DURDURULUYOR.")
                self.state = "FINISH"
                self.set_auto_pub.publish(Bool(data=False))

if __name__ == "__main__":
    try:
        MissionManager()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
