# 位姿、尺寸使用 DetectedObjectArray.header 的坐标系和采集时间。
uint8 RED=1
uint8 GREEN=2
uint8 BLUE=3

string object_id
uint16 class_id                     # 类别表编号；与实例 ID、分拣颜色分开
uint8 color
geometry_msgs/Pose pose             # 物体几何中心
bool face_yaw_valid                  # 水平规则方块的侧面方向已由可见顶面估计，按 90° 等价
geometry_msgs/Vector3 dimensions    # 物体自身坐标系尺寸，m
bool tracking_uncertain            # 同类关联有歧义；等待后续观测，不据此重置重试次数
