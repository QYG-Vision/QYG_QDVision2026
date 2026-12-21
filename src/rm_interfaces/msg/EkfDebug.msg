# 每块已采用的装甲板一条，双板联合更新共享后验和 NIS。
std_msgs/Header header   # 图像采样时间和目标坐标系
int32 seen               # 同号装甲板总数
int32 used               # 本帧实际采用的板数
int32 plate              # 整车板位，从 0 起编号

# 以下角度均为度，新息为观测减预测，方位角和板面朝向取最短角差。
float64 pnp_yaw          # 优化前的板面朝向
float64 obs_yaw          # 送入 EKF 的板面朝向
float64 pred_yaw         # 匹配板位的预测朝向
float64 err_yaw          # 板面朝向残差
float64 err_bearing      # 装甲板中心方位角残差
float64 err_pitch        # 装甲板中心俯仰角残差
float64 err_dist         # 距离残差，m
float64 r                # 后验基准半径，m
float64 dr               # 后验半径差，m
float64 wz               # 后验自转角速度，°/s
float64 maha             # 当前板与匹配板位的马氏距离平方
float64 nis              # 归一化新息平方，单板 4 维，双板联合 8 维
