#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import json
import numpy as np
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from collections import Counter

# === 科学计算库 (用于标准匹配) ===
# 请确保已安装: pip3 install scipy
from scipy.optimize import linear_sum_assignment

# === 消息类型 ===
from zdiai_msgs.msg import AisProjectedList, AisDataList

class AisFusionFramework:
    def __init__(self):
        rospy.init_node('ais_fusion_node', anonymous=True)
        
        # ========================================================
        # 1. 参数配置 (Parameters)
        # ========================================================
        self.camera_id = rospy.get_param('~camera_id', 'hik1')
        self.img_width = rospy.get_param('~img_width', 5120.0)
        self.img_height = rospy.get_param('~img_height', 1440.0)
        
        # 【核心开关】融合模式选择
        # 0: Vision-First (视觉为主) - 当前默认且已实现
        # 1: AIS-First    (AIS为主)  - 预留
        # 2: Hybrid       (混合模式) - 预留
        self.fusion_mode = rospy.get_param('~fusion_mode', 0)

        # 匹配阈值 (单位: 像素)
        # 只有在偏差小于此值时，才认为视觉框和AIS点是同一个目标
        self.MATCH_THRESH_X = 200  # 水平方向容忍度 (AIS投影误差主要在X轴)
        self.MATCH_THRESH_Y = 150  # 垂直方向容忍度

        # ========================================================
        # 2. 状态变量 (State Variables)
        # ========================================================
        self.latest_yolo = []         # 视觉目标列表 (dict)
        self.latest_ais_pixels = []   # AIS 投影点列表 (object)
        self.ais_data_cache = {}      # AIS 详细信息缓存 {mmsi: dict}
        self.offset_x = 0             # 自动计算出的全局 X 轴偏差 (像素)

        self.bridge = CvBridge()

        # ========================================================
        # 3. 通信接口 (Communication)
        # ========================================================
        # [Input]
        rospy.Subscriber(f'/core_detection/{self.camera_id}/objects', String, self.yolo_cb)
        rospy.Subscriber("/ais/projections/data", AisProjectedList, self.ais_pixel_cb)
        rospy.Subscriber("/zdiai/ais/data", AisDataList, self.raw_ais_cb)
        # [Debug Input]
        rospy.Subscriber(f'/hik1/hik_cam_node/hik_camera1', Image, self.img_cb)

        # [Output]
        # 最终输出给前端/规划的 JSON 话题
        topic_root = f'/detection/fusion_tools/objects/{self.camera_id}'
        self.pub_json = rospy.Publisher(topic_root, String, queue_size=10)
        
        # 调试用的可视化图片话题
        self.pub_debug = rospy.Publisher(f'{topic_root}_debug', Image, queue_size=1)

        rospy.loginfo(f"[{self.camera_id}] Fusion Framework Started. Initial Mode: {self.fusion_mode}")

    # ========================================================
    # 4. 回调函数 (Callbacks)
    # ========================================================
    def raw_ais_cb(self, msg):
        """缓存 AIS 静态/动态信息，用于丰富输出内容"""
        for obj in msg.objects:
            self.ais_data_cache[obj.mmsi] = {
                "mmsi": obj.mmsi, 
                "ship_name": obj.ship_name,
                "dist": round(obj.dist, 1), 
                "type": obj.type,
                "sog": obj.sog, 
                "cog": obj.cog,
                "lat": obj.lat, 
                "lon": obj.lon
            }

    def ais_pixel_cb(self, msg):
        self.latest_ais_pixels = msg.objects

    def yolo_cb(self, msg):
        """
        [主触发器] 每次收到视觉检测结果，触发一次融合计算
        """
        try:
            self.latest_yolo = json.loads(msg.data)
            self.run_pipeline() 
        except Exception as e:
            rospy.logerr(f"Fusion JSON Error: {e}")

    def img_cb(self, msg):
        """仅用于生成调试图"""
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.draw_debug(cv_img)
        except: pass

    # ========================================================
    # 5. 核心组件 (Core Components)
    # ========================================================
    def update_auto_offset(self):
        """
        [自动校准] 利用众数投票法，计算相机安装误差导致的整体 X 轴平移。
        解决 "AIS 整体偏左/偏右" 的问题。
        """
        if not self.latest_yolo or not self.latest_ais_pixels: return
        
        votes = []
        for y in self.latest_yolo:
            for a in self.latest_ais_pixels:
                diff = y['x'] - a.u
                # 只有当两个点粗略对齐(即可能是同一目标)时，才将其偏差计入投票
                if abs(diff) < 500 and abs(y['y'] - a.v) < 200:
                    # 按 50px 分桶投票 (如: 48->50, 52->50)
                    votes.append(round(diff / 50) * 50)
        
        if votes:
            # 找出出现次数最多的偏差值
            best_offset, count = Counter(votes).most_common(1)[0]
            # 只有当样本足够(比如至少有1个匹配对)时才更新
            if count >= 1:
                # 使用滑动平均 (Low-pass Filter) 平滑更新，防止画面抖动
                self.offset_x = int(0.9 * self.offset_x + 0.1 * best_offset)

    def run_pipeline(self):
        """
        [处理流水线] 调度中心
        """
        # 1. 执行自动校准
        self.update_auto_offset()
        
        final_tracks = []

        # 2. 模式选择器 (if-elif-else 架构)
        if self.fusion_mode == 0:
            final_tracks = self.run_vision_first()
        elif self.fusion_mode == 1:
            final_tracks = self.run_ais_first()
        elif self.fusion_mode == 2:
            final_tracks = self.run_hybrid()
        else:
            rospy.logwarn(f"Unknown Mode {self.fusion_mode}, defaulting to Vision First")
            final_tracks = self.run_vision_first()

        # 3. 序列化并发布结果
        msg = String()
        msg.data = json.dumps({"track_info": final_tracks})
        self.pub_json.publish(msg)

    # ========================================================
    # 6. 模式实现: Mode 0 (Vision First) - 已完成
    # ========================================================
    def run_vision_first(self):
        """
        [模式 0: 视觉为主]
        逻辑：
        1. 只要 Vision 看到的框。
        2. 如果 Vision 框能匹配到 AIS，就把 AIS 信息填进去 (融合)。
        3. 如果 Vision 框匹配不到 AIS，就是一个纯视觉目标 (未知船)。
        4. 没被匹配上的 AIS 信号，直接丢弃 (不输出虚框)。
        """
        tracks = []
        
        num_vision = len(self.latest_yolo)
        num_ais = len(self.latest_ais_pixels)
        
        # 记录哪些 Vision 索引已经被匹配了
        matched_vision_indices = set()

        if num_vision > 0 and num_ais > 0:
            # --- Step A: 构建代价矩阵 (Cost Matrix) ---
            # 行: Vision, 列: AIS
            cost_matrix = np.zeros((num_vision, num_ais))
            
            for i, yolo in enumerate(self.latest_yolo):
                for j, ais in enumerate(self.latest_ais_pixels):
                    # 应用自动校准
                    ais_u = ais.u + self.offset_x
                    ais_v = ais.v
                    
                    dx = abs(yolo['x'] - ais_u)
                    dy = abs(yolo['y'] - ais_v)
                    
                    # 阈值判定
                    if dx > self.MATCH_THRESH_X or dy > self.MATCH_THRESH_Y:
                        cost_matrix[i, j] = 10000.0 # 设为无穷大，表示不可匹配
                    else:
                        cost_matrix[i, j] = dx + dy # 使用曼哈顿距离作为 Cost

            # --- Step B: 匈牙利算法求解最优匹配 ---
            row_ind, col_ind = linear_sum_assignment(cost_matrix)
            
            # --- Step C: 处理匹配结果 ---
            for i, j in zip(row_ind, col_ind):
                if cost_matrix[i, j] < 10000.0:
                    # [匹配成功] -> 输出: 视觉框 + AIS数据
                    track = self.make_track(self.latest_yolo[i], self.latest_ais_pixels[j])
                    tracks.append(track)
                    matched_vision_indices.add(i)
        
        # --- Step D: 处理剩下的 Vision (Unmatched) ---
        for i, yolo in enumerate(self.latest_yolo):
            if i not in matched_vision_indices:
                # [匹配失败] -> 输出: 视觉框 + 无数据 (未知船)
                track = self.make_track(yolo, None)
                tracks.append(track)
        
        return tracks

    # ========================================================
    # 7. 模式实现: Mode 1 & 2 (Placeholders) - 预留接口
    # ========================================================
    def run_ais_first(self):
        """[预留] 模式 1: AIS 为主。用于解决视觉看不清的情况。"""
        # TODO: Implement AIS-driven logic here
        return [] 

    def run_hybrid(self):
        """[预留] 模式 2: 混合全输出。用于解决模型漏检。"""
        # TODO: Implement Union logic here (Vision + Unmatched AIS)
        return []

    # ========================================================
    # 8. 辅助工具 (Helper Functions)
    # ========================================================
    def make_track(self, yolo, ais_proj):
        """
        统一构建标准输出对象
        """
        # 1. 归一化 BBox (0.0 ~ 1.0)
        x, y, w, h = yolo['x'], yolo['y'], yolo['w'], yolo['h']
        x1 = max(0.0, min(1.0, (x - w/2) / self.img_width))
        y1 = max(0.0, min(1.0, (y - h/2) / self.img_height))
        x2 = max(0.0, min(1.0, (x + w/2) / self.img_width))
        y2 = max(0.0, min(1.0, (y + h/2) / self.img_height))
        
        track = {
            "track_id": int(yolo.get('id', -1)),
            "label": "ship",
            "bbox": [x1, y1, x2, y2]
        }
        
        # 2. 注入 AIS 信息 (仅当匹配成功时)
        if ais_proj:
            mmsi = ais_proj.mmsi
            # 优先从缓存取全量数据，取不到就用投影点自带的简略数据
            if mmsi in self.ais_data_cache:
                track["ship_info"] = self.ais_data_cache[mmsi]
            else:
                track["ship_info"] = {
                    "mmsi": mmsi, 
                    "ship_name": ais_proj.ship_name, 
                    "dist": ais_proj.dist
                }
                
        return track

    def draw_debug(self, img):
        """绘制调试图层 (Overlay)"""
        overlay = img.copy()
        
        # 绘制 AIS 点 (红色实心圆)
        for ais in self.latest_ais_pixels:
            u = int(ais.u + self.offset_x) # 加上偏差
            v = int(ais.v)
            if 0 < u < self.img_width and 0 < v < self.img_height:
                cv2.circle(overlay, (u, v), 8, (0,0,255), -1)
                cv2.putText(overlay, ais.ship_name, (u+10, v), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,0,255), 2)
        
        # 绘制 YOLO 框 (绿色矩形)
        for y in self.latest_yolo:
            x, y_c, w, h = int(y['x']), int(y['y']), int(y['w']), int(y['h'])
            pt1 = (int(x-w/2), int(y_c-h/2))
            pt2 = (int(x+w/2), int(y_c+h/2))
            cv2.rectangle(overlay, pt1, pt2, (0,255,0), 2)
            # 显示 Track ID
            cv2.putText(overlay, f"ID:{y.get('id')}", (pt1[0], pt1[1]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,0), 2)
        
        # 显示系统状态信息
        info_text = f"Mode: {self.fusion_mode} (Vision-First) | Offset X: {self.offset_x} px"
        cv2.putText(overlay, info_text, (50, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0,255,255), 3)
        
        self.pub_debug.publish(self.bridge.cv2_to_imgmsg(overlay, "bgr8"))

if __name__ == '__main__':
    try:
        AisFusionFramework()
        rospy.spin()
    except rospy.ROSInterruptException: pass