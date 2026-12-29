# 前视相机挖掘进度识别结果（仅识别，不参与控制）。
# fill_ratio 为周期内单调融合的相对充满度 0.0~1.0；raw_fill_ratio 为当前帧原始值。
# valid=false 时消费端不得把数值当作新测量；fill_level=0 表示本周期从未获得有效观测。

uint8 STATUS_OK = 0
uint8 STATUS_FRAME_STALE = 1
uint8 STATUS_LOW_CONFIDENCE = 2
uint8 STATUS_OPENING_OCCLUDED = 3
uint8 STATUS_LENS_DIRTY = 4
uint8 STATUS_MODEL_ERROR = 5
uint8 STATUS_NO_EMPTY_REFERENCE = 6
uint8 STATUS_NO_VALID_VIEW = 7
uint8 STATUS_PROJECTION_MISMATCH = 8
uint8 STATUS_JOINTS_STALE = 9

uint8 LEVEL_UNKNOWN = 0
uint8 LEVEL_EMPTY = 1
uint8 LEVEL_LOW = 2
uint8 LEVEL_HALF = 3
uint8 LEVEL_FULL = 4
uint8 LEVEL_HEAPED = 5

std_msgs/Header header
float32 fill_ratio
float32 raw_fill_ratio
float32 fill_rate_per_s
float32 confidence
bool valid
uint8 status
uint8 fill_level
uint32 frame_seq