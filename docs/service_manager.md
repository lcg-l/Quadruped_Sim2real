# systemd 服务管理

## 1. 前置条件

- Ubuntu 22.04、systemd 和 ROS 2 Humble。
- 工作区已经成功构建并存在 `install/setup.bash`。
- 服务用户可以访问工作区、串口、手柄和 IMU 设备。
- 安装、卸载和覆盖服务需要 root 或 `sudo`。

服务脚本是 `scripts/service_manager.sh`，服务名称为 `quadruped-deploy.service`。

## 2. 安装与启动

```bash
./scripts/service_manager.sh install
./scripts/service_manager.sh start
```

`install` 默认按平台选择后端：RK3588 的视觉和无视觉策略均使用 `npu`；Orin 的无视觉 locomotion、姿态和 Flip 使用 `cpu`，视觉 locomotion 由 `deploy.sh` 单独选择 `gpu`。显式追加 `npu` 或 `cpu` 只覆盖无视觉策略后端。
`install` 会创建并启用 systemd unit，但不会自动启动部署程序。默认服务用户为执行安装命令的用户；也可以显式指定：

```bash
SIM2REAL_SERVICE_USER=robot ./scripts/service_manager.sh install
```
服务的 `ExecStart` 是 `scripts/deploy.sh`，`ExecStop` 是 `scripts/stop.sh`，停止信号为 `SIGINT`。

## 3. 状态、停止和重启

查看状态时会同时显示该 systemd unit 注册的推理后端：

```bash
./scripts/service_manager.sh status
```

输出中的“注册推理后端”来自 unit 的 `ExecStart` 配置，不依赖当前终端环境变量。

```bash
./scripts/service_manager.sh stop
./scripts/service_manager.sh restart
```

`status` 会显示 unit 是否由本脚本管理、是否启用以及当前运行状态。停止失败时应保留现场并检查控制器日志和物理急停。

## 4. 卸载

```bash
./scripts/service_manager.sh uninstall
```

脚本会先停止服务，再禁用并删除本脚本创建的 unit。对于不是本脚本管理的同名 unit，默认拒绝修改。

## 5. 强制接管

只有确认同名服务确实应切换到当前工作区时才使用：

```bash
./scripts/service_manager.sh --force install
./scripts/service_manager.sh --force uninstall
```

`--force` 可能覆盖或删除同名服务配置，不应作为普通故障排查步骤。

## 6. 互斥运行

手动执行 `./scripts/deploy.sh` 与 systemd 服务必须二选一。两者同时运行会竞争 IMU、电机串口和控制权。切换方式是先停止当前方式，再启动另一种方式，并检查节点列表和硬件占用。
