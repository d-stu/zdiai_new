# 对应 JSON 中的 "ship_info" 字段

# 基础信息
string ship_name        # shipName
string mmsi             # mmsi
string call_sign        # callSign
string imo              # imo
string type             # type (类型代码)
string status           # status (状态代码)
string destination      # destination

# 物理属性
float32 length          # length
float32 width           # width
float32 draught         # draught

# 导航信息 (建议统一用 float，尽管原始 JSON 有些是 string)
float64 lat             # lat
float64 lon             # lon
float32 hdg             # hdg (船头朝向)
float32 cog             # cog (航迹向)
float32 sog             # sog (航速)
float32 rot             # rot (转向率)

# 相对关系 (融合计算出的)
float32 rng             # rng (距离)
float32 rbrg            # rbrg (相对方位)
float32 brg             # brg (绝对方位)

# 碰撞预警
float32 cpa             # cpa
float32 tcpa            # tcpa

# 时间戳
float64 timestamp           # timestamp (当前处理时间)
float64 timestamp_collect   # timestampCollect (原始采集时间)
