#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import cv2
import numpy as np
import sys
import time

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
        
        # --- MESAFE SABİTİ ---
        self.FOCAL_CONSTANT = 45000 
        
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
        # ROI: Sadece alt kısma bak
        roi_img = frame[int(height*0.60):, :] 
        
        hsv = cv2.cvtColor(roi_img, cv2.COLOR_BGR2HSV)
        
        # --- DEĞİŞİKLİK 1: DAHA SIKI FİLTRE ---
        # Eskiden 40 idi, şimdi 130 yapıyoruz.
        # Sadece PARLAK BEYAZLARI görecek, gri duvarları görmeyecek.
        lower_white = np.array([0, 0, 130])      
        upper_white = np.array([180, 60, 255]) 
        mask = cv2.inRange(hsv, lower_white, upper_white)

        kernel = np.ones((1, 30), np.uint8) 
        mask_birlestirilmis = cv2.dilate(mask, kernel, iterations=2)

        contours, _ = cv2.findContours(mask_birlestirilmis, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

        max_area = 0
        max_w = 0 
        detected = False
        detected_contour = None
        mesafe_cm = 0.0

        for cnt in contours:
            area = cv2.contourArea(cnt)
            
            # --- DEĞİŞİKLİK 2: KÜÇÜK ŞEYLERİ GÖRMEZDEN GEL ---
            # 1000 idi, 4000 yaptık. Küçük parlamaları yaya geçidi sanmasın.
            if area < 4000: continue

            x, y, w, h = cv2.boundingRect(cnt)
            aspect_ratio = float(w) / h

            if aspect_ratio > 2.0: 
                detected = True
                if area > max_area:
                    max_area = area
                    max_w = w
                    detected_contour = cnt
                    self.target_x = x + (w // 2)
                    self.target_y = y + (h // 2)

        # --- GÖRSELLEŞTİRME ---
        if detected and detected_contour is not None:
            x, y, w, h = cv2.boundingRect(detected_contour)
            cv2.rectangle(roi_img, (x, y), (x+w, y+h), (0, 255, 0), 3)
            cv2.circle(roi_img, (self.target_x, self.target_y), 10, (0, 0, 255), -1)
            
            if max_w > 0:
                mesafe_cm = self.FOCAL_CONSTANT / max_w
            
            cv2.putText(roi_img, f"Mesafe: {mesafe_cm:.1f} cm", (x, y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            
            # Terminal yazısı
            sys.stdout.write(f"\r>>> TESPIT: X={self.target_x} | Mesafe: {mesafe_cm:.1f} cm     ")
            sys.stdout.flush()
        else:
            sys.stdout.write(f"\r>>> Yaya Gecidi Araniyor... (Beyaz Bulunamadi)        ")
            sys.stdout.flush()

        # --- DURUM MAKİNESİ ---
        if self.state == "YAKLASMA":
            self.move_robot(0.15)
            # EĞER ÇOK YAKLAŞTIYSA
            if max_w > (roi_img.shape[1] * 0.8) or max_area > 30000:
                print(f"\n\n>>> DUR! Yaya Gecidi Cok Yakin. Bekleniyor...\n")
                self.state = "BEKLEME"
                self.stop_robot()
                if ROS_AVAILABLE: self.wait_start_time = rospy.Time.now()
                else: self.wait_start_time = time.time()

        elif self.state == "BEKLEME":
            self.stop_robot()
            current_time = rospy.Time.now().to_sec() if ROS_AVAILABLE else time.time()
            start_time = self.wait_start_time.to_sec() if ROS_AVAILABLE else self.wait_start_time
            gecen_sure = current_time - start_time
            
            sys.stdout.write(f"\r>>> BEKLENIYOR... {3.0 - gecen_sure:.1f} sn kaldı.   ")
            sys.stdout.flush()
            
            if gecen_sure > 3.0:
                print("\n\n>>> GECIS IZNI VERILDI. Hareket basliyor...\n")
                self.state = "GECIS"
                if ROS_AVAILABLE: self.wait_start_time = rospy.Time.now()
                else: self.wait_start_time = time.time()

        elif self.state == "GECIS":
            self.move_robot(0.15)
            current_time = rospy.Time.now().to_sec() if ROS_AVAILABLE else time.time()
            start_time = self.wait_start_time.to_sec() if ROS_AVAILABLE else self.wait_start_time
            
            if (current_time - start_time) > 5.0:
                self.stop_robot()
                self.state = "BITTI"
                print("\n" + "="*40)
                print("   GOREV BASARIYLA TAMAMLANDI.   ")
                print("   Kapatmak icin 'q' tusuna basin. ") # Otomatik kapanmayı kaldırdım
                print("="*40 + "\n")

        elif self.state == "BITTI":
            self.stop_robot()
            # Görev bitse bile 'q' basana kadar bekle

        # --- EKRANLAR ---
        cv2.imshow("Kamera Görüsü", roi_img)
        # --- YENİ EKRAN: Robotun beynini gör ---
        cv2.imshow("Ne Goruyor? (Siyah-Beyaz)", mask_birlestirilmis) 
        
        if cv2.waitKey(1) & 0xFF == ord('q'):
            print("\nKapatiliyor...")
            cv2.destroyAllWindows()
            sys.exit()

    def ros_camera_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.process_frame(frame)

    def run_on_mac(self):
        print("Test baslatildi. Cikmak icin 'q' tusuna basin.")
        while True:
            ret, frame = self.cap.read()
            if not ret: break
            self.process_frame(frame)

    def move_robot(self, speed):
        if ROS_AVAILABLE:
            twist = Twist()
            twist.linear.x = speed
            self.cmd_vel_pub.publish(twist)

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