# src/zdiai_msgs/msg/TrackInfo.msg

# 1. 视觉追踪信息
int32 track_id
string label
float32 score
float32[4] bbox

# 2. 融合的 AIS 信息 (关键修改在这里！)

zdiai_msgs/AisDataFiltered ais_data