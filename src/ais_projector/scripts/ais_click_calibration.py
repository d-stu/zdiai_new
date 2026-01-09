#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import numpy as np
import math
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from zdiai_msgs.msg import AisDataList

class ClickCalibrationNode:
    def __init__(self):
        rospy.init_node('ais_click_calibration')

        # ==========================================
        # 1. 内参配置 (圆柱投影模型 - 固化)
        # ==========================================
        self.FX = 1642.0  # 圆柱焦距
        self.CX = 2532.0  # 光学中心
        self.CY = 720.0   # 图像高度中心
        self.FY = 1642.0  # 垂直方向近似

        # ==========================================
        # 2. 位移假设 (第一步标定强制为 0)
        # ==========================================
        # 对于1公里外的大船，X/Y 的几米误差可忽略
        self.ASSUME_X = 0.0
        self.ASSUME_Y = 0.0

        self.bridge = CvBridge()
        self.current_img = None
        self.current_ais_list = []
        self.frozen_img = None
        self.frozen_ais_list = []
        self.is_paused = False
        self.pairs = [] # 存储配对点

        self.sub_img = rospy.Subscriber("/hik1/hik_cam_node/hik_camera1", Image, self.img_cb)
        self.sub_ais = rospy.Subscriber("/zdiai/ais/data", AisDataList, self.ais_cb)

        print("\n=== 第一步：远距离姿态解算工具 (Pitch/Yaw/Height) ===")
        print("【操作指南】")
        print(" 1. 播放包含【远距离船只 (>1km)】的数据包")
        print(" 2. 按 [空格] 暂停，点击船只水线，输入对应 AIS ID")
        print(" 3. 凑齐 4-5 个点后，按 [C] 计算")
        print(" 4. 按 [R] 重置，按 [Q] 退出")

    def img_cb(self, msg):
        if not self.is_paused:
            try:
                self.current_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            except: pass

    def ais_cb(self, msg):
        if not self.is_paused:
            self.current_ais_list = msg.objects

    def mouse_callback(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN and self.is_paused:
            print(f"\n选中像素: ({x}, {y})")
            
            if not self.frozen_ais_list:
                print("错误: 当前没有 AIS 数据缓存")
                return

            # 辅助列表：按距离排序
            sorted_ais = sorted(self.frozen_ais_list, key=lambda obj: obj.dist)
            print(f"{'ID':<3} | {'船名':<15} | {'距离(m)':<8} | {'推荐度'}")
            
            for i, obj in enumerate(sorted_ais):
                # 简单过滤：太近的船不适合这一步标定
                note = ""
                if obj.dist < 800: note = "(太近-慎选)"
                else: note = "(*推荐*)"
                
                # 预估 u 坐标 (假设 Yaw=0, 帮助寻找)
                # 假设 Y+向左, theta=atan2(-y, x)
                theta = math.atan2(-obj.rel_y, obj.rel_x)
                pred_u = int(self.FX * theta + self.CX)
                
                print(f"{i:<3d} | {obj.ship_name:<15} | {obj.dist:<8.0f} | u≈{pred_u:<4} {note}")
            
            try:
                user_input = input("请输入 AIS ID (输入 n 取消): ")
                if user_input.lower() == 'n': return
                
                idx = int(user_input)
                if 0 <= idx < len(sorted_ais):
                    target_ais = sorted_ais[idx]
                    # 检查距离
                    if target_ais.dist < 500:
                        print("【警告】这艘船太近了！这一步建议只选远处的船。")
                    
                    self.pairs.append({'u': x, 'v': y, 'ais': target_ais})
                    print(f"✅ 已添加。当前缓存 {len(self.pairs)} 组数据。")
            except: pass

    def calculate(self):
        if len(self.pairs) < 3:
            print("❌ 数据太少，请至少采集 3 个点（建议 5 个）。")
            return

        print("\n========== 开始解算 (3 参数) ==========")
        
        # --- 1. 解算 Yaw (偏航角) ---
        # 公式: Yaw = theta_img - theta_physics
        yaw_samples = []
        
        for p in self.pairs:
            # 物理角度 (假设 X,Y 位移为0)
            # ROS坐标: X前 Y左。圆柱投影: 左侧对应负角度(u小)。
            # 所以 theta = atan2(-y, x)
            phys_theta = math.atan2(-p['ais'].rel_y, p['ais'].rel_x)
            
            # 图像观测角度
            img_theta = (p['u'] - self.CX) / self.FX
            
            # 偏差即为 Yaw
            diff = img_theta - phys_theta
            yaw_samples.append(diff)
            
        # 取平均值
        avg_yaw_rad = np.mean(yaw_samples)
        res_yaw = math.degrees(avg_yaw_rad)

        # --- 2. 解算 Pitch 和 Height ---
        # 线性回归模型: Y = A + B * X
        # (v - CY)/FY = Pitch - Height * (1/dist)
        # 截距 A = Pitch (弧度)
        # 斜率 B = -Height
        
        X_reg = [] # 自变量 1/dist
        Y_reg = [] # 因变量 normalized v
        
        valid_count = 0
        for p in self.pairs:
            dist = p['ais'].dist
            if dist < 100: continue # 再次过滤近处噪点
            
            val_x = 1.0 / dist
            val_y = (p['v'] - self.CY) / self.FY
            
            X_reg.append(val_x)
            Y_reg.append(val_y)
            valid_count += 1
            
        if valid_count < 2:
            print("❌ 有效点不足 (距离太近或数据错误)")
            return
            
        # 执行拟合
        k, b = np.polyfit(X_reg, Y_reg, 1)
        
        res_height = -k
        res_pitch = math.degrees(b)

        print(f"参与计算点数: {len(self.pairs)}")
        print("-" * 30)
        print(f"★ 1. Yaw   (偏航) : {res_yaw:.2f} 度")
        print(f"★ 2. Pitch (俯仰) : {res_pitch:.2f} 度")
        print(f"★ 3. Height(高度) : {res_height:.2f} 米")
        print("-" * 30)
        print("【下一步操作】")
        print("1. 请把这 3 个数值填入 ais_project.launch")
        print("2. 启动投影节点，播放【近处船只】的数据包")
        print("3. 打开 rqt_reconfigure，手动拖动 x_offset 直到近处重合")

    def run(self):
        cv2.namedWindow("Calib", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Calib", 1920, 600)
        cv2.setMouseCallback("Calib", self.mouse_callback)

        while not rospy.is_shutdown():
            if self.is_paused and self.frozen_img is not None:
                # 在冻结画面上画出已选的点
                disp = self.frozen_img.copy()
                for i, p in enumerate(self.pairs):
                    cv2.circle(disp, (p['u'], p['v']), 10, (0, 255, 0), -1)
                    cv2.putText(disp, str(i), (p['u'], p['v']), cv2.FONT_HERSHEY_SIMPLEX, 1, (0,0,0), 2)
                cv2.imshow("Calib", disp)
            elif self.current_img is not None:
                # 直播画面
                disp = self.current_img.copy()
                cv2.putText(disp, "STREAMING (Press SPACE to freeze)", (50, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0,255,0), 3)
                cv2.imshow("Calib", disp)
            
            key = cv2.waitKey(10) & 0xFF
            if key == ord(' '):
                self.is_paused = not self.is_paused
                if self.is_paused:
                    self.frozen_img = self.current_img.copy()
                    self.frozen_ais_list = list(self.current_ais_list)
            elif key == ord('c'):
                self.calculate()
            elif key == ord('r'):
                self.pairs = []
                print("已清空数据点")
            elif key == ord('q'):
                break
        cv2.destroyAllWindows()

if __name__ == '__main__':
    node = ClickCalibrationNode()
    node.run()