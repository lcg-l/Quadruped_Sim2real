# IMU消息：惯性测量单元数据
# IMU message: Inertial Measurement Unit data

float32[4] quaternion     # 四元数 [w, x, y, z]
float32[3] gyroscope      # 陀螺仪数据 [wx, wy, wz] (rad/s)
float32[3] accelerometer  # 加速度计数据 [ax, ay, az] (m/s²)
float32[3] rpy            # 欧拉角 [roll, pitch, yaw] (rad)
int8 temperature          # 温度 (°C)