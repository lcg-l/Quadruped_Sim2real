# 部署服务管理器

`scripts/service_manager.sh` 用于将 ROS 2 实机部署入口安装为 systemd 系统服务，
并检查或卸载该服务。服务启动时调用 `scripts/deploy.sh`，停止时调用现有的
`scripts/stop.sh`，因此停止流程仍然会向 ROS 2 launch 进程发送 `SIGINT`，等待控制器
执行正常退出。

## 前置条件

- Ubuntu 22.04、ROS 2 Humble 和 systemd。
- 工作区已经成功构建，且存在 `install/setup.bash`。
- 当前用户能够访问工程目录，并具有串口、输入设备等运行权限。
- 安装服务需要 root 权限；脚本会自动通过 `sudo` 提权，也可以直接使用 root 执行。

默认情况下，服务以执行安装命令的用户运行。需要指定运行用户时，可以设置：

```bash
SIM2REAL_SERVICE_USER=robot ./scripts/service_manager.sh install
```

## 命令

### 安装并启用

```bash
./scripts/service_manager.sh install
```

如果系统中已经存在同名 unit/service，且不是由本脚本管理，默认会拒绝覆盖。确认需要
强制接管时使用：

```bash
./scripts/service_manager.sh --force install
# 或
./scripts/service_manager.sh install --force
```

`--force` 会覆盖同名 unit；如果旧服务正在运行，会先尝试停止旧服务。该选项只适用于
`install` 和 `uninstall`。执行强制安装前，请确认当前服务确实应当切换到本工程的
`deploy.sh` 和 `stop.sh`。

该命令会在 `/etc/systemd/system/quadruped-deploy.service` 创建 unit，执行
`systemctl daemon-reload`，并启用开机自启动。**安装不会立即启动机器人控制程序**；
需要显式执行：

```bash
./scripts/service_manager.sh start
```

安装完成后会输出警告：手动执行 `./scripts/deploy.sh` 与 systemd 服务不能同时使用。
两种部署方式必须二选一，否则可能同时访问电机、IMU 等硬件设备导致冲突。

### 停止服务

```bash
./scripts/service_manager.sh stop
```

该命令等价于 `systemctl stop quadruped-deploy.service`。systemd 会执行 unit 中的
`ExecStop`，即工程内的 `scripts/stop.sh`，而不是直接强制终止 ROS 进程。

### 检查状态

```bash
./scripts/service_manager.sh status
```

状态输出包含服务是否安装、是否启用以及当前是否运行，并附带 systemd 的详细状态。

### 卸载服务

```bash
./scripts/service_manager.sh uninstall
```

如果服务正在运行，脚本会先执行停止流程，并确认服务已经退出；停止失败时不会删除
unit 文件。确认停止后，脚本会禁用服务、删除 unit，并重新加载 systemd 配置。

如果同名 unit 不是由本脚本管理，普通卸载会拒绝操作。确认需要强制卸载时使用：

```bash
./scripts/service_manager.sh --force uninstall
# 或
./scripts/service_manager.sh uninstall --force
```

强制卸载会先停止并禁用同名服务，再删除 `/etc/systemd/system/quadruped-deploy.service`。
如果服务 unit 位于 `/usr/lib/systemd/system` 等外部系统目录，脚本不会直接删除该文件，
而是报告错误。

### 重启服务

```bash
./scripts/service_manager.sh restart
```

重启只适用于已经安装的服务。它会先按 systemd 的停止流程调用 `scripts/stop.sh`，
再重新启动 `scripts/deploy.sh`。

## 手动部署模式

不安装 systemd 服务时，可以继续使用：

```bash
./scripts/deploy.sh
```

在前台运行时按 `Ctrl+C` 退出，或者在另一个终端执行：

```bash
./scripts/stop.sh
```

服务模式和手动模式不能同时使用。服务模式下应通过 `service_manager.sh start`、
`service_manager.sh stop` 或对应的 `systemctl` 命令控制运行；手动模式下不要再启动
systemd 服务。
