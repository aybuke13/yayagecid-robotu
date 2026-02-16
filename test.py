#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import cv2
import numpy as np
import sys

# --- ROS KONTROLÜ ---
try:
    import rospy
    from sensor_msgs.msg import Image
    from cv_bridge import CvBridge
    from geometry_msgs.msg import Twist
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False
    print("UYARI: ROS bulunamadi! Bilgisayar kamerasindan calisacak.")

class HibritYayaRobotu:
    def __init__(self):
        self.target_x = 0
        self.target_y = 0
        self.state = "YAKLASMA"
        self.wait_start_time = 0
        
        if ROS_AVAILABLE:
            rospy.init_node('yaya_gecidi_node')
            self.bridge = CvBridge()
            self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
            self.image_sub = rospy.Subscriber('/camera/rgb/image_raw', Image, self.ros_camera_callback)
            self.wait_start_time = None 
            rospy.loginfo("ROBOT MODU AKTIF.")
        else:
            self.cap = cv2.VideoCapture(0) 
            self.wait_start_time = 0 

    def process_frame(self, frame):
        height, width, _ = frame.shape
        roi_img = frame[int(height*0.60):, :] 
        
        hsv = cv2.cvtColor(roi_img, cv2.COLOR_BGR2HSV)
        lower_white = np.array([0, 0, 40])      
        upper_white = np.array([180, 50, 255]) 
        mask = cv2.inRange(hsv, lower_white, upper_white)

        kernel = np.ones((1, 30), np.uint8) 
        mask_birlestirilmis = cv2.dilate(mask, kernel, iterations=2)

        contours, _ = cv2.findContours(mask_birlestirilmis, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        # --- HATAYI ÇÖZEN KISIM BURASI ---
        max_area = 0
        max_w = 0  # Genişliği başta 0 yapıyoruz ki hata vermesin
        detected = False
        detected_contour = None

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < 1000: continue

            x, y, w, h = cv2.boundingRect(cnt)
            aspect_ratio = float(w) / h

            if aspect_ratio > 2.0: 
                detected = True
                if area > max_area:
                    max_area = area
                    max_w = w  # En büyük şeklin genişliğini kaydet
                    detected_contour = cnt
                    self.target_x = x + (w // 2)
                    self.target_y = y + (h // 2)

        # --- ÇİZİM VE YAZDIRMA ---
        if detected and detected_contour is not None:
            x, y, w, h = cv2.boundingRect(detected_contour)
            cv2.rectangle(roi_img, (x, y), (x+w, y+h), (0, 255, 0), 3)
            cv2.circle(roi_img, (self.target_x, self.target_y), 10, (0, 0, 255), -1)
            cv2.putText(roi_img, f"X:{self.target_x} Y:{self.target_y}", (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            
            # Terminale yazdır
            print(f">>> TESPIT EDILDI! Merkez X: {self.target_x} | Merkez Y: {self.target_y}")

        # --- HAREKET MANTIĞI ---
        # Burada artık 'w' yerine 'max_w' kullanıyoruz. Hata çözüldü.
        if max_w > (roi_img.shape[1] * 0.8) or max_area > 15000:
             if self.state == "YAKLASMA":
                self.state = "BEKLEME"
                if ROS_AVAILABLE: self.wait_start_time = rospy.Time.now()
                else: import time; self.wait_start_time = time.time()
                self.stop_robot()
                print(">>> DURULUYOR: Yaya Gecidi Cok Yakin! <<<")

        if self.state == "BEKLEME":
            self.stop_robot()
            current_time = rospy.Time.now().to_sec() if ROS_AVAILABLE else __import__('time').time()
            start_time = self.wait_start_time.to_sec() if ROS_AVAILABLE else self.wait_start_time
            
            print(f"Bekleniyor... {3.0 - (current_time - start_time):.1f} sn")
            
            if (current_time - start_time) > 3.0:
                self.state = "GECIS"
                if ROS_AVAILABLE: self.wait_start_time = rospy.Time.now()
                else: import time; self.wait_start_time = time.time()

        elif self.state == "GECIS":
            self.move_robot(0.15)
            current_time = rospy.Time.now().to_sec() if ROS_AVAILABLE else __import__('time').time()
            start_time = self.wait_start_time.to_sec() if ROS_AVAILABLE else self.wait_start_time
            if (current_time - start_time) > 5.0:
                self.state = "BITTI"
                self.stop_robot()
                print("GOREV TAMAMLANDI.")

        elif self.state == "YAKLASMA":
            self.move_robot(0.15)

        cv2.imshow("Kamera Görüsü", roi_img)
        cv2.waitKey(1)

    def ros_camera_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.process_frame(frame)

    def run_on_mac(self):
        while True:
            ret, frame = self.cap.read()
            if not ret: break
            self.process_frame(frame)

    def move_robot(self, speed):
        if ROS_AVAILABLE:
            twist = Twist()
            twist.linear.x = speed
            self.cmd_vel_pub.publish(twist)
        else:
            pass 

    def stop_robot(self):
        if ROS_AVAILABLE:
            twist = Twist()
            twist.linear.x = 0.0
            self.cmd_vel_pub.publish(twist)

if __name__ == '__main__':
    robot = HibritYayaRobotu()
    if ROS_AVAILABLE:
        try: rospy.spin()
        except rospy.ROSInterruptException: pass
    else:
        robot.run_on_mac()