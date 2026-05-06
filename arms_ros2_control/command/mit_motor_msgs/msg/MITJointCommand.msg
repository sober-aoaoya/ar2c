# MIT 关节命令消息
# 用于 MIT 电机控制模式
#
# MIT 控制模式说明：
# 电机执行的控制律：tau = kp * (q_des - q) + kd * (dq_des - dq) + tau_ff
#
# 字段说明：
# - name: 关节名称
# - q: 目标位置 (rad)
# - dq: 目标速度 (rad/s)
# - kp: 位置增益/刚度 (Nm/rad)
# - kd: 速度增益/阻尼 (Nm/(rad/s))
# - tau: 前馈力矩 (Nm)

string name   # 关节名称
float64 q     # 目标位置 (rad)
float64 dq    # 目标速度 (rad/s)
float64 kp    # 刚度 (Nm/rad)
float64 kd    # 阻尼 (Nm/(rad/s))
float64 tau   # 前馈力矩 (Nm)
