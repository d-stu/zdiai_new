# --- 计算用的核心数据 (融合节点用) ---
float32 rel_x        # 相对本船车头距离 (米)
float32 rel_y        # 相对本船左侧距离 (米)
float32 dist         # 直线距离
float32 bearing      # 相对方位角 (度)

# --- 透传给前端展示的数据 (最终 JSON 需要) ---
int32 mmsi
string ship_name
string call_sign
string imo
float64 lat          # 原始纬度
float64 lon          # 原始经度
float32 heading      # 船头向
float32 cog          # 航迹向
float32 sog          # 航速
float32 rot          # 转向率
float32 length       # 船长
float32 width        # 船宽
float32 draught      # 吃水
string type          # 类型代码
string status        # 状态代码
string destination   # 目的地
float32 cpa
float32 tcpa
float64 timestamp_collect
