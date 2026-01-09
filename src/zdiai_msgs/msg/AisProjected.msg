# src/zdiai_msgs/msg/AisProjected.msg

int32 mmsi          # 唯一身份ID
string ship_name    # 船名
int32 u             # 图像像素坐标 U (横向)
int32 v             # 图像像素坐标 V (纵向)
float32 dist        # 距离 (米), 用于后续画图显示或逻辑判断
