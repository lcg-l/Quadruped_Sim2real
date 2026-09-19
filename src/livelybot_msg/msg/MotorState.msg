# 电机状态消息：单个电机的状态信息
# Motor State message: Individual motor state information

float32 pos          # 电机当前位置 (rad)
float32 vel          # 电机当前速度 (rad/s)
float32 tau          # 当前估计输出力矩 (N·m)
int8 temperature     # 电机温度 (温度传导慢导致滞后)
