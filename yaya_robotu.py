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
        # ROI: Sadece alt kısma bak (Ufuk çizgisinin üstünü görmezden gel)
        roi_img = frame[int(height*0.50):, :] 
        
        # 1. Gri Tonlamaya Çevir ve Bulanıklaştır (Gürültüyü azalt)
        gray = cv2.cvtColor(roi_img, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        
        # 2. Thresholding (Sadece çok parlak beyazları al)
        _, thresh = cv2.threshold(blurred, 180, 255, cv2.THRESH_BINARY)
        
        # 3. Morfolojik İşlem (Şeritlerin içindeki boşlukları doldur)
        kernel = np.ones((5, 5), np.uint8)
        closed = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)
        
        # 4. Kenar ve Kontur Tespiti
        edges = cv2.Canny(closed, 50, 150)
        contours, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        valid_stripes = []
        
        # 5. Geometrik Filtreleme (Dikdörtgenleri bul)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < 500: # Çok küçük pikselleri atla
                continue
                
            x, y, w, h = cv2.boundingRect(cnt)
            aspect_ratio = float(max(w, h)) / min(w, h)
            
            # En-boy oranı şartı (Uzun bir dikdörtgen olmalı, kare olmamalı)
            if aspect_ratio > 2.0 and aspect_ratio < 10.0:
                valid_stripes.append({
                    'x': x, 'y': y, 'w': w, 'h': h, 
                    'center_x': x + w//2, 'center_y': y + h//2,
                    'contour': cnt, 'area': area
                })

        # 6. Uzamsal (Spatial) Analiz: Şeritleri Soldan Sağa Sırala
        valid_stripes = sorted(valid_stripes, key=lambda s: s['center_x'])
        
        crosswalk_groups = []
        current_group = []
        
        # 7. Yan Yana ve Paralel Şeritleri Grupla
        for stripe in valid_stripes:
            if not current_group:
                current_group.append(stripe)
            else:
                prev_stripe = current_group[-1]
                
                # İki şerit arasındaki X mesafesi ve Y hizalaması
                dx = stripe['center_x'] - prev_stripe['center_x']
                dy = abs(stripe['center_y'] - prev_stripe['center_y'])
                
                # Şartlar: Aralarında belirli bir mesafe var mı ve aynı yatay hizada mı?
                if 20 < dx < 200 and dy < 60:
                    current_group.append(stripe)
                else:
                    if len(current_group) >= 3:
                        crosswalk_groups.append(current_group)
                    current_group = [stripe]
                    
        if len(current_group) >= 3:
            crosswalk_groups.append(current_group)

        # 8. Yaya Geçidi Kararı
        detected = len(crosswalk_groups) > 0
        max_w = 0
        mesafe_cm = 0.0

        if detected:
            # En belirgin yaya geçidi grubunu al (şimdilik ilkini alıyoruz)
            target_group = crosswalk_groups[0]
            
            # Tüm şeritleri kapsayan genel bir Bounding Box oluştur
            min_x = min([s['x'] for s in target_group])
            min_y = min([s['y'] for s in target_group])
            max_x = max([s['x'] + s['w'] for s in target_group])
            max_y = max([s['y'] + s['h'] for s in target_group])
            
            max_w = max_x - min_x # Toplam genişlik (mesafe ölçümü için)
            self.target_x = min_x + (max_w // 2)
            self.target_y = min_y + ((max_y - min_y) // 2)
            
            # Görselleştirme: Bireysel şeritleri mavi çiz, genel kutuyu yeşil çiz
            for s in target_group:
                cv2.rectangle(roi_img, (s['x'], s['y']), (s['x']+s['w'], s['y']+s['h']), (255, 0, 0), 2)
                
            cv2.rectangle(roi_img, (min_x, min_y), (max_x, max_y), (0, 255, 0), 3)
            cv2.circle(roi_img, (self.target_x, self.target_y), 8, (0, 0, 255), -1)
            
            if max_w > 0:
                mesafe_cm = self.FOCAL_CONSTANT / max_w
            
            cv2.putText(roi_img, f"DESEN ONAYLANDI!", (min_x, min_y-30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(roi_img, f"Mesafe: {mesafe_cm:.1f} cm", (min_x, min_y-10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            
            sys.stdout.write(f"\r>>> YAYA GECIDI TESPIT EDILDI ({len(target_group)} serit) | Mesafe: {mesafe_cm:.1f} cm     ")
            sys.stdout.flush()
        else:
            sys.stdout.write(f"\r>>> Aranıyor... (3'lü Paralel Desen Bulunamadi)        ")
            sys.stdout.flush()

        # --- DURUM MAKİNESİ ---
        if self.state == "YAKLASMA":
            self.move_robot(0.15)
            if detected and (max_w > (roi_img.shape[1] * 0.7) or mesafe_cm < 60):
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
                print("   Kapatmak icin 'q' tusuna basin. ") 
                print("="*40 + "\n")

        elif self.state == "BITTI":
            self.stop_robot()

        # --- EKRANLAR ---
        cv2.imshow("Kamera Gorusu", roi_img)
        cv2.imshow("Filtre (Siyah-Beyaz)", closed) 
        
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