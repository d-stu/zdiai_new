#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
import math
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from zdiai_msgs.msg import AisDataList, AisProjectedList, AisProjected

# 引入动态调参 (只保留外参调节)
from dynamic_reconfigure.server import Server
from ais_projector.cfg import CameraExtrinsicConfig

class AisProjectionNode:
    def __init__(self):
        rospy.init_node('ais_projection_node')

        self.bridge = CvBridge()
        self.latest_ais_msg = None
        
        # ==========================================
        # 【核心修改】固化内参 (源自标定文件)
        # ==========================================
        self.FX = 1642.0   # 像素/弧度 (由 PPD=28.65 推导)
        self.FY = 1642.0   # 垂直方向近似相等
        self.CX = 2532.0   # 光学中心 (拟合值)
        self.CY = 720.0    # 垂直中心 (1440/2)
        
        self.img_width = 5120
        self.img_height = 1440

        # 外参配置 (通过动态调参修改)
        self.config = None
        self.srv = Server(CameraExtrinsicConfig, self.config_cb)

        # 订阅与发布
        # 1. 订阅全局 AIS
        self.sub_ais = rospy.Subscriber("/zdiai/ais/data", AisDataList, self.ais_cb)
        
        # 2. 只需要图像头信息，不需要解码像素 (节省CPU)
        self.sub_img = rospy.Subscriber("/hik1/hik_cam_node/hik_camera1", Image, self.img_cb)
        
        # 3. 发布投影结果
        self.camera_id = rospy.get_param('~camera_id', 'hik1')
        self.pub_pixels = rospy.Publisher(f"/ais/projections/data", AisProjectedList, queue_size=10)
        self.pub_overlay = rospy.Publisher(f"/ais/projections/visualization", Image, queue_size=10)
        
        self.enable_viz = rospy.get_param('~enable_visualization', True)
        
        rospy.loginfo(f"[Projection] Cylindrical Mode Init. FX={self.FX}, CX={self.CX}")

    def config_cb(self, config, level):
        self.config = config
        return config

    def ais_cb(self, msg):
        self.latest_ais_msg = msg

    def get_rotation_matrix(self, r_deg, p_deg, y_deg):
        # 计算旋转矩阵 (Roll, Pitch, Yaw)
        r, p, y = math.radians(r_deg), math.radians(p_deg), math.radians(y_deg)
        Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
        return Rz @ Ry @ Rx

    def img_cb(self, img_msg):
            if self.config is None or self.latest_ais_msg is None: return

            # 准备可视化画布
            cv_img = None
            if self.enable_viz:
                try:
                    cv_img = self.bridge.imgmsg_to_cv2(img_msg, "bgr8")
                except: pass

            # 1. 准备外参矩阵
            R_base_cam = self.get_rotation_matrix(self.config.roll, self.config.pitch, self.config.yaw)
            T_base_cam = np.array([self.config.x_offset, self.config.y_offset, self.config.z_offset])
            
            proj_list_msg = AisProjectedList()
            proj_list_msg.header = img_msg.header
            
            # 用于可视化的临时列表，防止画图逻辑干扰数据发布逻辑
            viz_objects = []

            # === 核心循环：处理所有船只 ===
            for obj in self.latest_ais_msg.objects:
                # 坐标转换 (World -> Camera Body)
                P_world = np.array([obj.rel_x, obj.rel_y, self.config.target_height])
                P_rel = P_world - T_base_cam
                P_body = R_base_cam.T @ P_rel
                
                x, y, z = P_body[0], P_body[1], P_body[2]

                # 只处理前方 (x > 1.0)
                if x > 1.0: 
                    # --- 圆柱投影计算 ---
                    theta = math.atan2(-y, x) # 根据你的实际方向调整正负
                    u = int(self.FX * theta + self.CX)
                    
                    dist_horiz = math.sqrt(x*x + y*y)
                    if dist_horiz < 1.0: dist_horiz = 1.0
                    v = int(self.FY * (-z / dist_horiz) + self.CY)

                    # --- 填充发布消息 ---
                    # 放宽一点范围，保证即使在屏幕外一点点也能被下游收到
                    if -2000 < u < self.img_width + 2000:
                        ap = AisProjected()
                        ap.mmsi = obj.mmsi
                        ap.ship_name = obj.ship_name
                        ap.u = u
                        ap.v = v
                        ap.dist = float(obj.dist)
                        proj_list_msg.objects.append(ap)
                    
                    # --- 收集可视化数据 ---
                    # 只有在画面内的才画
                    if self.enable_viz and 0 <= u < self.img_width and 0 <= v < self.img_height:
                        viz_objects.append({
                            'u': u, 'v': v, 
                            'name': obj.ship_name, 
                            'dist': obj.dist
                        })

            # === 统一绘制 (在循环外绘制，避免逻辑混乱) ===
            if self.enable_viz and cv_img is not None:
                for item in viz_objects:
                    u, v = item['u'], item['v']
                    dist = item['dist']
                    name = item['name']

                    # 1. 动态半径 (近大远小)
                    radius = max(20, int(6000 / dist))
                    radius = min(radius, 120)

                    # 2. 绘制醒目的靶心
                    # 黄色外圈
                    cv2.circle(cv_img, (u, v), radius, (0, 255, 255), 2)
                    # 红色准心
                    cv2.circle(cv_img, (u, v), 6, (0, 0, 255), -1)
                    # 十字准线
                    cv2.line(cv_img, (u - 15, v), (u + 15, v), (0, 0, 255), 1)
                    cv2.line(cv_img, (u, v - 15), (u, v + 15), (0, 0, 255), 1)

                    # 3. 绘制文字 (带距离！)
                    # 格式: "ShipName | 1234m"
                    label = f"{name} | {dist:.0f}m"
                    
                    font_scale = 1.5 # 大字号
                    thickness = 2
                    
                    # 文字位置 (圈的右上方)
                    text_pos = (u + radius + 10, v - 10)

                    # 黑色描边 (背景)
                    cv2.putText(cv_img, label, text_pos, 
                            cv2.FONT_HERSHEY_SIMPLEX, font_scale, (0, 0, 0), thickness + 4)
                    # 黄色字体 (前景)
                    cv2.putText(cv_img, label, text_pos, 
                            cv2.FONT_HERSHEY_SIMPLEX, font_scale, (0, 255, 255), thickness)

                # 发布可视化图
                self.pub_overlay.publish(self.bridge.cv2_to_imgmsg(cv_img, "bgr8"))
            
            # 发布数据消息
            self.pub_pixels.publish(proj_list_msg)

if __name__ == '__main__':
    try:
        node = AisProjectionNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass