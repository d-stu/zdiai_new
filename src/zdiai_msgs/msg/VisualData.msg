# --- 追踪信息 ---
int32 track_id       # 追踪ID

# --- 检测框 (归一化 0.0 - 1.0) ---
# 对应 JSON 中的 bbox: [ymin, xmin, ymax, xmax] 或 [x, y, w, h]
# 这里为了通用，建议存归一化的中心点和宽高，或者左上角+右下角
float32 x            # 左上角 x (归一化)
float32 y            # 左上角 y (归一化)
float32 w            # 宽 (归一化)
float32 h            # 高 (归一化)

# --- 类别信息 ---
string label         # 类别名 (如 "ship")
float32 score        # 置信度
