# 小程序蓝牙控制

`quadruped_ble` 是 ROS 2 Humble 的独立 BlueZ GATT 进程。它保留小程序使用的
FFE0/FFE1/FFE2 UUID，但机器人接口已经改为当前四足部署工程，不包含 Foxy、
`hightorque_*`、人脸、颈部、拖拽、旧策略或旧电源板依赖。

## 1. 系统边界

```text
微信小程序 -- BLE FFE1/FFE2 --> quadruped_ble -- /joy_msg --> quadruped_deploy_node
                                                    ^                |
                                                    | /quadruped/status
                                                    +----------------+
```

蓝牙节点不访问关节、串口、CAN 或电机后端。所有站起、趴下、步态、空翻和急停请求都转换为
`sim2real_msg/Joy`，由现有 `JoystickInterpreter`、FSM 和安全门处理。

## 2. 输入源互斥

部署 launch 参数 `control_input` 只允许：

- `physical`：默认值，启动实体手柄适配器；
- `ble`：不启动实体手柄适配器，由 `quadruped_ble` 独占 `/joy_msg`。

不得同时运行实体手柄适配器和蓝牙输入，否则释放帧、速度和按键边沿会互相覆盖。

## 3. 小程序协议

| UUID | 方向 | 用途 |
| --- | --- | --- |
| FFE0 | 服务 | 主 GATT 服务 |
| FFE1 | 小程序到机器人 | UTF-8 控制文本 |
| FFE2 | 机器人到小程序 | ACK、错误和状态通知 |

摇杆继续使用 `X:{x},Y:{y},Z:{z},N:{seq}`，建议 20 Hz。板端转换为：

- `l_vertical = X / 1.8`；
- `l_horizontal = -Y / 1.8`；
- `r_horizontal = -Z / 1.5`。

FFE1/FFE2 要求 BlueZ 加密链路，小程序设备必须先完成系统 BLE 配对。连接并订阅 FFE2 后，
还必须发送 `AUTH <token>`；令牌由安装脚本首次生成在
`/var/lib/quadruped_ble/control_token`，权限为 `0600 root:root`。认证前的命令不会刷新控制链路，
也不会发布 `/joy_msg`。同一时刻只允许一个设备持有认证会话，其他设备收到 `ERR:SESSION_BUSY`。
板端使用 `NoInputNoOutput` 的 Just Works 配对代理，因此配对本身不构成控制授权；256 位令牌仍是
必须的第二层认证。令牌不能写入小程序源码或日志，应通过设备初始化流程单独配置。

认证成功后，小程序应每 250 ms 发送一次 `1` 心跳、摇杆包或其他指令。链路 2 秒无下行时蓝牙节点停止
发布 `/joy_msg`；部署节点随后按现有 0.20 秒手柄超时执行受控趴下或故障停止。失联后不能持续
发布全零 Joy，因为那会错误地保持输入“新鲜”。

## 4. 四足命令

| 小程序文本 | 四足语义 |
| --- | --- |
| `M_default` | 握手并请求状态快照 |
| `LT+RT+start`、`ST:standing`、`ST:start` | 请求站起并进入 TROT |
| `BACK`、`ST:sit`、`ST:stop` | 正常趴下并停机 |
| `center`、`M_protect` | 操作员急停，最终锁存 `FAULT_STOP` |
| `LB` | TROT/RUN 切换 |
| `GAIT ON/OFF` | 请求 RUN/TROT；只在当前已经是 TROT/RUN 时接受 |
| `LT+RT+LB`、`HANDSTAND` | 后腿支撑切换 |
| `LT+RT+RB` | INVERTED 切换 |
| `LT+RT+Y/B/X/A` | 前/右/左/后空翻 |
| `sound ON/OFF` | 提示音开关，不接收实时语音流 |
| `V 0..100` | 系统播放音量 |
| `WIFI <SSID> <PASSWORD>` | 通过 NetworkManager 配网 |
| `rename HT_12345678` | 保存为 `QD_12345678`，重启服务后广播生效 |

旧的 `neck0`、`P...Y...`、`locate_face`、`PULL`、`M_resetzero`、`M_tech`、`FSM:*` 和
`POL:*`、`MP ON/OFF`、`LT ON/OFF` 均返回 `ERR:UNSUPPORTED`。

## 5. 状态通知

部署节点通过 Reliable + Transient Local 的 `/quadruped/status` 发布：FSM 状态、generation、
电机反馈健康、IMU 健康、输入新鲜度、执行许可及策略就绪状态。FFE2 主要通知包括：

```text
state:TROT
fsm:4
GAIT OFF
mp:ON
health:motor=1:imu=1:input=1:actuation=1
IP:192.168.1.20
```

`ACK:` 只表示命令已解析并转成输入，不代表动作完成；实际结果以 `state:` 为准。
部署状态超过 0.5 秒未更新时回传 `state:UNAVAILABLE`，并拒绝依赖状态的步态切换。

## 6. 构建与运行

```bash
./scripts/build.sh
./scripts/deploy.sh cpu control_input:=ble
sudo ./scripts/ble_start.sh
```

systemd 安装：

```bash
./scripts/service_manager.sh install -cpu --ble
./scripts/ble_service_manager.sh install
./scripts/service_manager.sh start
./scripts/ble_service_manager.sh start
```

蓝牙服务使用系统 D-Bus 和 BlueZ，当前 systemd unit 以 root 运行。部署服务仍使用原配置用户运行。
两套服务相互独立，蓝牙进程退出不会直接操作硬件。

## 7. 目标板验收

实机前至少验证：BlueZ 广播与断连恢复、FFE1/FFE2 收发、1 秒链路超时、部署节点 0.20 秒
输入超时、站起/趴下、急停锁存、四方向空翻 gate、WiFi 切换后远程管理恢复，以及物理急停。
语音 WAV 的来源和再分发授权尚未在原蓝牙包中记录，对外发布前必须补齐来源清单。
