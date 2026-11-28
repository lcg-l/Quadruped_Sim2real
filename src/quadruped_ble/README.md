# quadruped_ble

ROS 2 Humble 四足机器人小程序 BLE 网关。包内保留 FFE0/FFE1/FFE2 GATT UUID，发布
`sim2real_msg/Joy` 到 `/joy_msg`，订阅 `/quadruped/status` 后回传 FSM 和健康状态。

本包不包含 Foxy、`hightorque_*`、旧机器人关节、人脸、颈部、拖拽、调零或电源板控制。
协议、运行方式和安全约束见工作区 [蓝牙控制文档](../../docs/ble.md)。
