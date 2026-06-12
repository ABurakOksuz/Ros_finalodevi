#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import yaml
import actionlib
import cv2
import math
import os
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from pyzbar.pyzbar import decode  # İŞTE BİZİM YENİ KESKİN NİŞANCIMIZ

class TaskManager:
    def __init__(self):
        rospy.init_node('task_manager')
        self.bridge = CvBridge()
        self.qr_data = None
        
        # Kamera topiğine abone oluyoruz
        self.image_sub = rospy.Subscriber('/camera/rgb/image_raw', Image, self.camera_callback)
        
        # Navigasyon (move_base) için action client
        self.client = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        rospy.loginfo("Move_base sunucusu bekleniyor...")
        self.client.wait_for_server()
        rospy.loginfo("Move_base sunucusuna baglanildi.")

        # mission.yaml dosyasını okuma
        yaml_path = '/home/burak/catkin_ws/src/robot_gorev_yoneticisi/config/mission.yaml'
        with open(yaml_path, 'r') as file:
            self.mission_data = yaml.safe_load(file)

    def camera_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            # Görüntüyü siyah-beyaza çeviriyoruz ki kontrast artsın, okuması %100 olsun
            gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
            
            # PyZbar ile QR tarama
            decoded_objects = decode(gray)
            for obj in decoded_objects:
                self.qr_data = obj.data.decode('utf-8')
        except Exception as e:
            pass

    def move_to_goal(self, x, y, yaw):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        
        goal.target_pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.target_pose.pose.orientation.w = math.cos(yaw / 2.0)
        
        self.client.send_goal(goal)
        self.client.wait_for_result()
        return self.client.get_state() == actionlib.GoalStatus.SUCCEEDED

    def run(self):
        locations = self.mission_data.get('locations', [])
        for loc in locations:
            rospy.loginfo(f"\n--- Siradaki Hedef: {loc} ---")
            loc_data = self.mission_data[loc]
            goal_cfg = loc_data['goal']
            expected_qr = loc_data['qr_expected']
            
            rospy.loginfo(f"{loc} noktasina gidiliyor... (X: {goal_cfg['x']}, Y: {goal_cfg['y']})")
            success = self.move_to_goal(goal_cfg['x'], goal_cfg['y'], goal_cfg['yaw'])
            
            if success:
                rospy.loginfo(f"{loc} noktasina ulasildi! Kamera ile QR kod araniyor...")
                self.qr_data = None
                rospy.sleep(3.0) # Kameranın okuması için garanti süre
                
                if self.qr_data:
                    if expected_qr in self.qr_data:
                        rospy.loginfo(f"[BASARILI] GOREV TAMAMLANDI! Okunan QR: {self.qr_data}")
                    else:
                        rospy.logwarn(f"[HATA] YANLIS KONUM! Beklenen: '{expected_qr}', Okunan: '{self.qr_data}'")
                else:
                    rospy.logerr("[HATA] Bu noktada bir QR kod okunamadi! Tabelaya cok uzak/yakin olabilir.")
            else:
                rospy.logerr(f"{loc} noktasina ulasilamadi! Robot bir yere takilmis olabilir.")
            
            rospy.sleep(2)

        rospy.loginfo("\n*** TUM GOREVLER TAMAMLANDI ***")

if __name__ == '__main__':
    try:
        tm = TaskManager()
        tm.run()
    except rospy.ROSInterruptException:
        pass
