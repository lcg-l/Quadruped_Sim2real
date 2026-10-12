# 高层状态消息：机器人高层状态信息。

IMU imu                    # IMU数据
MotorState[10] motor_state  # 电机状态数组 (最多10个电机)
float32[3] position        # 机器人位置 [x, y, z] (m)
float32[3] velocity        # 机器人速度 [vx, vy, vz] (m/s)
