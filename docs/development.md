# 开发记录

## 2026-11-28 小程序蓝牙包移植

状态：实现完成，等待安装 ROS 2 Humble 的环境执行完整构建和目标板验收。

范围：

- 新增 ROS 2 Humble `quadruped_ble` 包，保留 FFE0/FFE1/FFE2、小程序摇杆、WiFi、音量、改名和提示音；
- 删除新实现对 Foxy、`hightorque_*`、旧机器人关节、颈部、人脸、拖拽、调零、旧策略和电源板的依赖；
- 小程序动作改为发布 `/joy_msg`，复用四足部署 FSM 与安全门；
- 新增 `/quadruped/status`，回传 FSM 和运行健康状态；
- 新增 `control_input:=physical|ble`，避免实体手柄与蓝牙同时发布；
- 新增独立 `quadruped-ble.service` 管理脚本，完整保留原 `assets`。
- 新增每机控制令牌认证、部署状态陈旧检测和 `/joy_msg` 双发布者运行时拒绝机制。

已执行：

```text
PYTHONPATH=src/quadruped_ble python3 -m pytest -q src/quadruped_ble/test
16 passed

python3 -m py_compile ...
通过

bash -n scripts/deploy.sh scripts/service_manager.sh scripts/ble_start.sh scripts/ble_service_manager.sh
通过

git diff --check
通过
```

完整构建：

```text
./scripts/build.sh
ERROR: install ROS 2 Humble on Ubuntu 22.04 first (see README.md).
```

当前环境未安装 ROS 2 Humble，构建脚本在编译前退出。未执行 BlueZ、NetworkManager、音频、目标板和带动力实机验证。
