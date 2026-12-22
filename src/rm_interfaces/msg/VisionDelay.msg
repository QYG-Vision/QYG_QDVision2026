# 每个被求解线程取出的共享帧最多一条。时长单位 ms，缺失值用 NaN。
std_msgs/Header header   # 原图时间戳和相机坐标系
uint64 frame             # 共享帧序号，与 LatencyDebug.frame 对应
bool complete            # 已写入目标缓存，TF 失败时为 false
bool tracking            # 本次缓存是否处于跟踪状态
float64 input            # 原图时间戳到检测流程入口，ROS 时间，不计入 vision
float64 detect           # 检测器调用，含模型内部前后处理
float64 pnp              # 提取装甲板位姿
float64 queue            # 共享帧入槽到求解线程取出
float64 lock_wait        # 等待求解状态锁
float64 tf               # 装甲板变换到目标坐标系，含 TF 等待
float64 yaw_pnp          # 求解端装甲板朝向优化，未启用时为 0
float64 tracker          # 跟踪器初始化或更新，含滤波计算
float64 other            # 其余开销，包括调试发布、拷贝、筛选和组装目标
float64 vision           # 检测流程入口到写入目标缓存，单调时钟，未完成时为 NaN
float64 vision_avg       # 近一秒完成帧的 vision 均值
float64 vision_p95       # 近一秒完成帧的 vision 第 95 百分位数
uint32 count             # 近一秒参与统计的完成帧数
