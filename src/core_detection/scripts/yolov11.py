#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import cv2
import json
import torch
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge, CvBridgeError
from ultralytics import YOLO

class YoloDetectorNode:
    def __init__(self):
        # 节点名设为匿名，允许同时运行多个同名节点
        rospy.init_node('yolo_detector', anonymous=True)

        # === 1. 动态参数配置 ===
        # [关键] 获取相机 ID (如 hik1, hik2)，用于生成唯一话题名
        self.camera_id = rospy.get_param('~camera_id', 'hik1')
        
        # 输入话题 (如果 launch 文件没指定，就用默认的)
        default_input = f'/{self.camera_id}/hik_cam_node/hik_camera{self.camera_id[-1]}' 
        self.img_topic = rospy.get_param('~image_topic', default_input)
        
        self.model_name = rospy.get_param('~model_name', 'yolo11n.pt') 
        self.conf_thres = rospy.get_param('~conf', 0.5)
        self.enable_track = rospy.get_param('~enable_track', True)
        self.visualize = rospy.get_param('~visualize', True)
        self.target_class = rospy.get_param('~target_class', 8)

        # === 2. 自动生成输出话题名 ===
        # 结果将发布到: /core_detection/hik1/objects
        topic_json = f'/core_detection/{self.camera_id}/objects'
        # 图片将发布到: /core_detection/hik1/overlay
        topic_img = f'/core_detection/{self.camera_id}/overlay'

        rospy.loginfo(f"[{self.camera_id}] 启动检测 | 模型: {self.model_name}")
        rospy.loginfo(f"[{self.camera_id}] 订阅: {self.img_topic}")
        rospy.loginfo(f"[{self.camera_id}] 发布: {topic_json}")

        # === 3. 初始化 YOLO ===
        # 检查 GPU
        device = 'cuda' if torch.cuda.is_available() else 'cpu'
        self.model = YOLO(self.model_name)
        
        # === 4. ROS 通信 ===
        self.bridge = CvBridge()
        self.sub = rospy.Subscriber(self.img_topic, Image, self.image_callback, queue_size=1)
        self.pub_json = rospy.Publisher(topic_json, String, queue_size=1)
        
        if self.visualize:
            self.pub_img = rospy.Publisher(topic_img, Image, queue_size=1)

    def image_callback(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            rospy.logerr(e)
            return

        # 推理 / 追踪
        if self.enable_track:
            results = self.model.track(
                cv_img, persist=True, classes=[self.target_class], 
                conf=self.conf_thres, verbose=False, tracker="bytetrack.yaml"
            )
        else:
            results = self.model.predict(
                cv_img, classes=[self.target_class], 
                conf=self.conf_thres, verbose=False
            )

        result = results[0]
        det_list = []
        
        if result.boxes:
            for box in result.boxes:
                x, y, w, h = box.xywh[0].cpu().numpy()
                conf = float(box.conf[0].cpu().numpy())
                track_id = int(box.id[0].cpu().numpy()) if box.id is not None else -1
                
                det_list.append({
                    "id": track_id, "x": float(x), "y": float(y),
                    "w": float(w), "h": float(h), "conf": conf,
                    "camera_id": self.camera_id # [新增] 把相机来源也写进JSON，方便下游合并
                })
        
        # 发布 JSON (空列表也发，保持心跳)
        json_str = json.dumps(det_list) if det_list else "[]"
        self.pub_json.publish(String(data=json_str))

        # 可视化 (可选)
        if self.visualize:
            annotated_frame = result.plot()
            try:
                out_msg = self.bridge.cv2_to_imgmsg(annotated_frame, "bgr8")
                out_msg.header = msg.header
                self.pub_img.publish(out_msg)
            except: pass

if __name__ == '__main__':
    try:
        YoloDetectorNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass