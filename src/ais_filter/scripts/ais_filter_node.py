#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import json
import math
import time

# 导入自定义消息
# 只要你的 zdiai_msgs 编译通过，这里就能用
from zdiai_msgs.msg import AisDataFiltered, AisDataList, aismessageRecv

class AisFilterNode:
    def __init__(self):
        rospy.init_node('ais_filter_node', anonymous=False)

        # --- 1. 参数配置 ---
        self.publish_rate = rospy.get_param("~publish_rate", 10.0)
        self.connection_timeout = rospy.get_param("~connection_timeout", 5.0)
        self.time_threshold = rospy.get_param("~time_threshold", 60.0) # 允许的数据时间差
        self.dist_threshold = rospy.get_param("~dist_threshold", 5000.0) # 调大一点防止误杀
        
        self.fov_angle = rospy.get_param("~fov_angle", 120.0) 
        self.fov_margin = rospy.get_param("~fov_margin", 20.0)
        self.max_yaw_limit = (self.fov_angle + self.fov_margin) / 2.0
        self.stable_heading= None  # 用于航向稳定化处理,防止航向出现大幅跳变

        self.debug_mode = rospy.get_param("~debug_mode", True)

        # --- 2. 状态缓存 ---
        self.ego_state = {
            'lat': None, 
            'lon': None, 
            'heading': 0.0, 
            'data_time': 0.0,       # 本船数据里的 timestamp
            'last_rcv_time': 0.0    # 系统收到回调的时间
        }
        self.raw_other_ships = [] 
        self.last_other_rcv_time = 0.0

        # --- 3. 订阅与发布 ---
        # 使用 aismessageRecv 类型
        rospy.Subscriber("/rabbitmq_client/owner_ais", aismessageRecv, self.owner_cb)
        rospy.Subscriber("/rabbitmq_client/other_ais", aismessageRecv, self.other_cb)
        
        self.pub = rospy.Publisher("/zdiai/ais/data", AisDataList, queue_size=10)

        rospy.loginfo("[AIS Filter] Node Started. Ready.")

    def parse_timestamp(self, ts_val):
        """兼容秒(10位)和毫秒(13位)"""
        try:
            ts = float(ts_val)
            # 如果大于 100 亿，说明是毫秒，转成秒
            if ts > 10000000000:
                return ts / 1000.0
            return ts
        except:
            return 0.0

    def owner_cb(self, msg):
        """本船数据回调"""
        self.ego_state['last_rcv_time'] = rospy.Time.now().to_sec()
        try:
            data = json.loads(msg.data)
            
            self.ego_state['lat'] = float(data.get('lat', 0))
            self.ego_state['lon'] = float(data.get('lon', 0))
            
            # 获取 SOG (对地航速)
            sog = float(data.get('sog', 0))
            
            # 获取 HDG/COG
            hdg = data.get('hdg', None)
            cog = data.get('cog', 0)
            # 优先用 hdg, 且需有效 (<360)
            raw_heading = float(hdg) if hdg is not None and float(hdg) < 360 else float(cog)

            # --- [核心修改开始] ---
            if self.stable_heading is None:
                self.stable_heading = raw_heading
            else:
                # 1. 计算偏差 (处理 0-360 跨界)
                diff = abs(raw_heading - self.stable_heading)
                if diff > 180:
                    diff = 360 - diff
                
                # 2. 根据船速分情况处理
                if sog < 1.0: 
                    # === 静止/低速状态 (严防死守) ===
                    
                    # [关键设定] 阈值建议设为 5.0 到 8.0 度
                    # 你的噪声是 10度，所以必须设得比 10 小，才能识别出它是“噪声”并拦截
                    if diff > 5.0:
                        # 判定为剧烈跳变噪声 -> 忽略新值，保持旧值
                        pass  # 什么都不做，stable_heading 保持不变
                    else:
                        # 判定为真实缓慢掉头 (diff <= 8.0)
                        # 不要直接赋值！使用“惯性平滑”来更新
                        # 每次只走偏差的 5%，让画面如丝般顺滑
                        delta = raw_heading - self.stable_heading
                        if delta > 180: delta -= 360
                        if delta < -180: delta += 360
                        
                        self.stable_heading += delta * 0.05
                        self.stable_heading = (self.stable_heading + 360) % 360
                else:
                    # === 运动状态 (信任传感器) ===
                    # 船动了，直接跟上，防止延迟
                    self.stable_heading = raw_heading

            # 最终赋值
            self.ego_state['heading'] = self.stable_heading
           

            # 记录时间戳
            self.ego_state['data_time'] = self.parse_timestamp(data.get('timestamp', 0))
            
        except Exception as e:
            rospy.logerr_throttle(5, f"[Owner Parse Error] {e}")

    def other_cb(self, msg):
        """他船数据回调"""
        self.last_other_rcv_time = rospy.Time.now().to_sec()
        try:
            # 这是一个 JSON 数组 [...]
            self.raw_other_ships = json.loads(msg.data)
        except Exception as e:
            rospy.logerr_throttle(5, f"[Other Parse Error] {e}")

    def calculate_relative_pose(self, target_lat, target_lon):
        """经纬度转相对坐标 (Body Frame)"""
        ego_lat = self.ego_state['lat']
        ego_lon = self.ego_state['lon']
        ego_rad = math.radians(self.ego_state['heading'])

        # 纬度 1度 ≈ 111132米
        lat_to_m = 111132.0
        # 经度 1度 ≈ 111132 * cos(lat) 米
        lon_to_m = 111132.0 * math.cos(math.radians(ego_lat))

        d_lat = target_lat - ego_lat
        d_lon = target_lon - ego_lon

        north_dist = d_lat * lat_to_m
        east_dist = d_lon * lon_to_m

        # 旋转矩阵 (顺时针航向: 北=0, 东=90)
        # X轴: 车头, Y轴: 左侧
        rel_x = north_dist * math.cos(ego_rad) + east_dist * math.sin(ego_rad)
        rel_y = north_dist * math.sin(ego_rad) - east_dist * math.cos(ego_rad)
        
        return rel_x, rel_y

    def run(self):
        rate = rospy.Rate(self.publish_rate)
        
        while not rospy.is_shutdown():
            out_msg = AisDataList()
            out_msg.header.stamp = rospy.Time.now()
            out_msg.header.frame_id = "base_link"

            sys_time = rospy.Time.now().to_sec()
            
            # --- 1. 物理连接检查 (看门狗) ---
            # 检查是否有数据流流入 (不管数据内容时间是何时)
            is_owner_connected = (sys_time - self.ego_state['last_rcv_time']) < self.connection_timeout
            
            # 调试输出
            if not is_owner_connected:
                rospy.logwarn_throttle(2, "[Wait] Waiting for Owner AIS data stream...")
            
            # --- 2. 处理逻辑 ---
            # 只要本船有 GPS 且在线，就开始尝试计算
            if is_owner_connected and self.ego_state['lat'] is not None:
                
                # 获取本船的数据时间 (基准时间)
                base_time = self.ego_state['data_time']
                
                processed_count = 0
                for item in self.raw_other_ships:
                    ship_name = "Unknown"
                    try:
                        ship_name = str(item.get('shipName', 'Unknown')).strip()
                        
                        # 提取坐标
                        lat = float(item.get('lat', 0))
                        lon = float(item.get('lon', 0))
                        
                        # 提取时间 (注意 data 里的字段叫 timestampCollect)
                        t_collect = self.parse_timestamp(item.get('timestampCollect', 0))

                        # === Filter 1: 坐标有效性 ===
                        if abs(lat) < 1.0 or abs(lon) < 1.0: continue
                        
                        # === Filter 2: 相对时间同步 (核心修改) ===
                        # 比较 "他船采集时间" 和 "本船当前数据时间"
                        # 如果差值太大，说明这两个数据不是同一时刻的，或者是脏数据
                        if base_time > 0 and t_collect > 0:
                            dt = abs(base_time - t_collect)
                            if dt > self.time_threshold:
                                if self.debug_mode: 
                                    rospy.logdebug(f"DROP [{ship_name}]: Time mismatch ({dt:.1f}s > {self.time_threshold}s)")
                                continue

                        # === 计算相对位置 ===
                        rel_x, rel_y = self.calculate_relative_pose(lat, lon)
                        dist = math.sqrt(rel_x**2 + rel_y**2)

                        # === Filter 3: 距离 ===
                        if dist > self.dist_threshold:
                            if self.debug_mode: rospy.logdebug(f"DROP [{ship_name}]: Too far ({dist:.1f}m)")
                            continue

                        # === Filter 4: FOV ===
                        angle_deg = math.degrees(math.atan2(rel_y, rel_x))
                        if abs(angle_deg) > self.max_yaw_limit:
                            if self.debug_mode: rospy.logdebug(f"DROP [{ship_name}]: Out FOV ({angle_deg:.1f}deg)")
                            continue

                        # === 组装消息 ===
                        ais_obj = AisDataFiltered()
                        
                        # 核心计算值
                        ais_obj.rel_x = float(rel_x)
                        ais_obj.rel_y = float(rel_y)
                        ais_obj.dist = float(dist)
                        ais_obj.bearing = float(angle_deg)

                        # 透传属性 (根据你提供的 JSON 字段)
                        ais_obj.mmsi = int(item.get('mmsi', 0))
                        ais_obj.ship_name = ship_name
                        ais_obj.call_sign = str(item.get('callSign', ''))
                        ais_obj.imo = str(item.get('imo', ''))
                        
                        ais_obj.lat = lat
                        ais_obj.lon = lon
                        ais_obj.heading = float(item.get('hdg', 0))
                        ais_obj.cog = float(item.get('cog', 0))
                        ais_obj.sog = float(item.get('sog', 0))
                        ais_obj.rot = float(item.get('rot', 0))
                        
                        ais_obj.length = float(item.get('length', 0))
                        ais_obj.width = float(item.get('width', 0))
                        ais_obj.draught = float(item.get('draught', 0))
                        
                        ais_obj.type = str(item.get('type', ''))
                        ais_obj.status = str(item.get('status', ''))
                        ais_obj.destination = str(item.get('destination', ''))
                        
                        ais_obj.cpa = float(item.get('cpa', -1.0))
                        ais_obj.tcpa = float(item.get('tcpa', -1.0))
                        ais_obj.timestamp_collect = t_collect

                        out_msg.objects.append(ais_obj)
                        processed_count += 1
                        
                        if self.debug_mode:
                            # 打印成功匹配的船，看看效果
                            rospy.loginfo_throttle(1, f"MATCH: [{ship_name}] Dist={dist:.1f}m, X={rel_x:.1f}, Y={rel_y:.1f}")

                    except Exception as e:
                        continue
                
                # 如果有成功处理的，发布日志
                if processed_count > 0:
                    rospy.loginfo_throttle(5, f"[AIS Filter] Output {processed_count} ships (Sync Base Time: {base_time:.0f})")
            
            self.pub.publish(out_msg)
            rate.sleep()

if __name__ == '__main__':
    try:
        node = AisFilterNode()
        node.run()
    except rospy.ROSInterruptException:
        pass