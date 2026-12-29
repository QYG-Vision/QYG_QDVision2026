# 单轴角度曲线，单位为度。
float64 ref         # 独立评价角，不含额外前移
float64 mpc_ref     # 含额外前移的 MPC 参考角
float64 plan        # 对齐后的规划角
float64 actual      # 实测角
float64 plan_err    # MPC 参考减规划
float64 track_err   # 规划减实测
float64 err         # 总误差，独立评价角减实测
float64 rmse        # 近一秒总误差的均方根
