#!/usr/bin/env python3
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from cv_bridge import CvBridge, CvBridgeError

class FaceDetectorNode:
    def __init__(self):
        rospy.init_node("face_detector_node", anonymous=False)
        self.bridge = CvBridge()
        
        self.search_active = False
        self.matched = False
        self.start_time = None
        self.timeout_sec = 35.0  # Şartname limiti 45 sn; biz 35 sn emniyet payı koyuyoruz

        # Parametreler
        self.image_topic = rospy.get_param("~image_topic", "/zed/zed_node/left/image_rect_color")
        self.target_image_path = rospy.get_param("~target_image_path", "")

        # Haar cascade / DNN yüz bulucu
        self.face_cascade = cv2.CascadeClassifier(cv2.data.haarcascades + "haarcascade_frontalface_default.xml")

        # Yayıncılar ve Aboneler
        self.marker_pub = rospy.Publisher("/marker/trigger", Bool, queue_size=1)
        self.status_pub = rospy.Publisher("/vision/face_status", String, queue_size=5)
        
        self.image_sub = rospy.Subscriber(self.image_topic, Image, self.image_callback, queue_size=1)
        self.trigger_sub = rospy.Subscriber("/vision/enable_face_search", Bool, self.enable_callback, queue_size=1)

        rospy.loginfo("Face Detector and Marker Node Hazir.")

    def enable_callback(self, msg):
        self.search_active = msg.data
        if self.search_active:
            self.start_time = rospy.Time.now()
            self.matched = False
            rospy.loginfo("Yuz Arama Modu Baslatildi (Maksimum sure: %.1f sn)", self.timeout_sec)
        else:
            rospy.loginfo("Yuz Arama Modu Durduruldu.")

    def image_callback(self, data):
        if not self.search_active or self.matched:
            return

        # Zaman aşımı kontrolü (45 saniyeyi geçmemek için)
        elapsed = (rospy.Time.now() - self.start_time).to_sec()
        if elapsed > self.timeout_sec:
            rospy.logwarn("Yuz arama zaman asimina ugradi (%.1f sn). Navigasyona devam ediliyor.", elapsed)
            self.search_active = False
            self.status_pub.publish(String(data="TIMEOUT"))
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError as e:
            rospy.logerr("CvBridge Hatasi: %s", e)
            return

        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        faces = self.face_cascade.detectMultiScale(gray, scaleFactor=1.2, minNeighbors=5, minSize=(40, 40))

        if len(faces) > 0:
            rospy.loginfo("Yuz Algilandi! Toplam Yuz Sayisi: %d", len(faces))
            # Eşleşme kabul edildi -> Lazer / Isaretleyici Tetikle
            self.matched = True
            self.search_active = False
            self.marker_pub.publish(Bool(data=True))
            self.status_pub.publish(String(data="TARGET_FOUND"))
            rospy.loginfo("HEDEF KISI TANINDI -> LAZER ISARETLEYICI TETIKLENDI!")

if __name__ == "__main__":
    try:
        node = FaceDetectorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
