# Sim2Real 主控板安装、部署与使用指南

本文面向 RI-4438 四足机器人的主控板部署，覆盖板卡系统确认、ROS 2 Humble 安装、源码同步、原生编译、HIM/RUN 与 Flip RKNN 模型准备、设备接入、校零、FSM 操作和停机流程。

文档按以下目标环境编写：

- Rockchip RK3588 或 RK3588S；
- ARM64（`aarch64`）；
- 板厂提供、保留 RKNPU2 内核驱动的 Ubuntu 22.04；
- ROS 2 Humble 原生运行；
- 四路 by-id 电机串口绑定、Yesense `/dev/ttyS7`、可校准的 evdev 手柄。

如果实际板型、系统版本、设备路径或 NPU 驱动不同，应停在对应确认步骤，先形成该板卡的适配方案。不要把本文中的假设直接套到未知硬件上。

> 本文中的命令没有在当前检查主机、ROS 或真实机器人上执行。本文也不授权跳过项目当前的编译、模型、执行器和通信阻断项。

## 0. 当前状态：可以安装，不能进入带动力运行

当前仓库还不能被视为满足实机 RL 运行条件。系统安装、工作区复制、依赖安装和无动力设备检查可以进行；校零、电机使能、站立和 RL 必须等下表全部关闭后再执行。

| 阻断项 | 当前证据 | 进入带动力阶段前的门槛 |
| --- | --- | --- |
| HIM/Flip 板端 RKNN 验证未完成 | 两套模型均已生成主机侧工件和 metadata；Flip metadata 当前 `board_runtime_verified: false` | 分别使用当前板端 Runtime 执行 `rknn_init`、SDK version query 和已知向量推理 |
| RKNN 板端验证未完成 | launch 通过 `policy_root/policy_name/policy.rknn` 和 `policy_root/flip/flip.rknn` 加载产物 | HIM 与 Flip 的 RKNN 转换、板端加载、版本查询和已知向量推理全部通过 |
| 策略合同需成组验证 | profile、metadata、ONNX 与 RKNN 必须属于同一次导出/转换 | 四个文件的合同、哈希和板端推理全部一致 |
| 实机 PD 效果仍需验证 | 当前主机侧增益约 `32.5065/2.06943`，板端增益为零 | 依据固件协议或台架辨识确定有效增益；不要直接照抄或擅调参数 |
| 实際限力仍需验证 | 常规动作已在主机侧限幅至 10 Nm，驱动内部力矩限制仍关闭 | 明确固件饱和机制并验证实际限力 |
| 设备身份尚未登记 | devices.yaml 保存四路 by-id 绑定，serial_id 对应关系尚需逐路实物核对 | 确认四个支持的控制器并逐路核对 `serial_id` 与 FL/FR/RL/RR，再写入真实手柄路径 |
| 电机命令语义未闭合 | 后端使用 `control_type: 12` 的 `0xB0` 力矩命令，实机协议验证 gate 仍关闭 | 用 4438 固件协议和台架测试确认命令、反馈及模式 |
| 停止保障证据不足 | 通信 watchdog 配置为 0，停止缺少设备 ACK/停机状态确认 | 验证硬件急停、驱动断能、通信 watchdog 和停止确认 |

执行器 gate（命令协议、反馈 mode、力矩限制、watchdog）和 RL gate（板端 RKNN、控制增益）
默认均为 `false`；这是当前预期的 fail-closed 状态。安全监视循环配置为 50 Hz。

相关实现见 [robot_backend.cpp](../src/quadruped_deploy/src/robot_backend.cpp)、[robot.h](../src/livelybot_serial/include/livelybot_serial/hardware/robot.h)、[HIM profile](../policy/himloco/config.yaml)、[Flip profile](../policy/flip/config.yaml) 和 [硬件参数](../policy/ri_4438_hardware.yaml)。

## 1. 全流程与职责划分

```mermaid
flowchart LR
    A[训练开发机<br/>原始 checkpoint/NPZ] --> B[训练工程导出<br/>HIM ONNX 或 Flip ONNX]
    B --> C[模型转换机<br/>对应专用 Toolkit2 流程]
    C --> D[RKNN + metadata<br/>复制到主控板工作区]
    E[当前源码工作树<br/>包含未提交改动] --> F[rsync 到主控板]
    F --> G[RK3588/S 主控板<br/>Ubuntu 22.04 + Humble]
    D --> G
    G --> H[原生 ament/colcon 编译]
    H --> I[无动力单项检查]
    I --> J[身份绑定与安全门槛]
    J --> K[校零]
    K --> L[主部署与 FSM]
```

| 工作内容 | 推荐机器 | 结果 |
| --- | --- | --- |
| 训练和原始 `.pt` 管理 | 训练开发机 | checkpoint 保留在训练工程 |
| 导出 HIM ONNX | 训练开发机 | 静态 `float32 [1,282] -> [1,12]` |
| 导出/准备 Flip ONNX 与 NPZ | 训练开发机 | 原始 `obs/time_step` 图、131 帧参考 NPZ |
| HIM ONNX 合同检查、RKNN 转换 | 安装兼容 Toolkit2 的 PC | `policy.rknn` 和 HIM `metadata.yaml` |
| Flip ONNX/NPZ 检查、action-only 提取、RKNN 转换 | 安装兼容 Toolkit2 的 PC | `flip_action.onnx`、`flip.rknn`、参考 CSV 和 Flip `metadata.yaml` |
| ROS 节点、RKNN Runtime、设备驱动 | RK3588/S 主控板 | ARM64 原生可执行程序 |

各阶段的总门槛如下：

| 阶段 | 在哪里执行 | 成功现象 | 不能继续的情况 |
| --- | --- | --- | --- |
| 板卡确认 | 主控板 | `aarch64`、Ubuntu 22.04、RKNPU2 设备和驱动存在 | 板型、架构、系统或 NPU 驱动不符 |
| ROS 安装 | 主控板 | `printenv ROS_DISTRO` 返回 `humble` | apt 源校验失败、包缺失 |
| 源码同步 | 开发机到主控板 | 当前工作树和 IMU 变换均已复制 | 仅拉取远端旧 commit、丢失本地改动 |
| 原生构建 | 主控板 | `colcon build` 全部成功 | 任一编译或链接失败 |
| 模型准备 | 转换 PC 和主控板 | 合同、转换、哈希、板端加载与版本均通过 | 哈希不匹配、RKNN 缺失、版本不兼容 |
| 无动力检查 | 主控板 | 手柄、IMU、12 路反馈分别正确 | 设备缺失、坐标错误、反馈异常 |
| 身份和安全确认 | 台架 | 四腿身份、命令模式、限力、急停、watchdog 有证据 | 任一项未知 |
| 校零与运动 | 受控实机区域 | 姿态、方向、零位逐关节核对 | 支撑、人员、急停或映射未确认 |

## 2. 主控板系统准备

### 2.1 先确认板卡，不先刷系统

在主控板现有系统中执行：

```bash
uname -m
uname -a
. /etc/os-release
echo "$ID $VERSION_ID $VERSION_CODENAME"
dpkg --print-architecture
lscpu
```

本文期望看到：

```text
uname -m                 -> aarch64
dpkg --print-architecture -> arm64
VERSION_CODENAME         -> focal
VERSION_ID               -> 22.04
```

再检查 NPU 节点和驱动：

```bash
ls -l /dev/rknpu*
sudo cat /sys/kernel/debug/rknpu/version
dmesg | grep -i rknpu
```

`/sys/kernel/debug/rknpu/version` 不存在时，先确认板厂 BSP 是否挂载 debugfs、是否包含 RKNPU2 驱动。不要自行换成未知内核或刷入其他板卡的固件。

如果需要重装系统，应从准确板型的厂商支持页选择 Ubuntu 22.04 ARM64 镜像，并按厂商工具和校验方法操作。必须保留匹配该板卡的 bootloader、内核和 NPU 驱动。本文不提供通用 `dd` 或虚构的厂商刷机命令。

本分支目标为 Ubuntu 22.04 / ROS 2 Humble，使用 ament/colcon 构建。

### 2.2 网络与 SSH

先在主控板查看网络：

```bash
ip -br address
hostname -I
ip route
```

如果板上尚未安装 SSH 和 rsync：

```bash
sudo apt update
sudo apt install --no-install-recommends -y openssh-server rsync
sudo systemctl enable --now ssh
systemctl status ssh --no-pager
```

在开发机测试登录：

```bash
ssh BOARD_USER@BOARD_IP
```

把 `BOARD_USER` 和 `BOARD_IP` 换成真实值。确认登录后再传项目，不要在未确认目标地址时执行同步。

## 3. 把当前工作树复制到主控板

当前 IMU 安装变换可能只存在于本地工作树，不能假定远端 Git 仓库已经包含它。因此使用 `rsync` 复制当前文件，而不是只在板端 `git clone` 或 `git pull`。

在开发机设置本次任务变量；不要覆盖 `HOME`：

```bash
export SIM2REAL_LOCAL_WS=/home/sunteng/Sim2real_master
export SIM2REAL_BOARD_USER=robot
export SIM2REAL_BOARD_HOST=192.168.1.100
export SIM2REAL_WS=/home/robot/Sim2real_master
```

先创建远端目录：

```bash
ssh "${SIM2REAL_BOARD_USER}@${SIM2REAL_BOARD_HOST}" "mkdir -p '${SIM2REAL_WS}'"
```

再同步当前工作树：

```bash
rsync -av --progress \
  --exclude build/ \
  --exclude devel/ \
  --exclude logs/ \
  "${SIM2REAL_LOCAL_WS}/" \
  "${SIM2REAL_BOARD_USER}@${SIM2REAL_BOARD_HOST}:${SIM2REAL_WS}/"
```

这里故意不使用 `--delete`，避免误删板端尚未确认的文件。同步结束后，在主控板执行：

```bash
export SIM2REAL_WS=/home/robot/Sim2real_master
test -f "$SIM2REAL_WS/src/yesense_imu/src/yesense_driver.cpp"
test -f "$SIM2REAL_WS/scripts/build_humble.sh"
```

成功条件是两个 `test` 均无输出且退出码为 0。路径不符时先修正 `SIM2REAL_WS`，不要继续安装或构建。

## 4. 在主控板安装 ROS 2 Humble 和依赖

目标系统为 Ubuntu 22.04 Jammy ARM64，保留板厂内核与 RKNPU2 驱动。
按 [ROS 2 Humble 官方安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
配置 ROS 2 apt 软件源，然后安装：

```bash
sudo apt update
sudo apt install ros-humble-ros-base python3-colcon-common-extensions python3-rosdep \
  build-essential cmake libserialport-dev libboost-thread-dev python3-yaml
source /opt/ros/humble/setup.bash
# 仅未初始化 rosdep 的机器执行一次：
sudo rosdep init
rosdep update --rosdistro humble
cd "$SIM2REAL_WS"
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
printenv ROS_DISTRO  # 必须为 humble
colcon --help
```

Humble 不需要 roscore。不要在同一终端 source 多个 ROS 发行版。若切换自旧工作区，
先备份旧的 build/devel/install，再使用新的构建目录。
串口和手柄权限通过 `dialout`、`input` 用户组或设备 udev 规则配置；脚本不会自动 chmod 666：

```bash
sudo usermod -aG dialout,input "$USER"
# 注销并重新登录后生效。
```


## 5. RKNN Runtime、驱动与转换环境

RKNN 有三个不同层次：

| 层次 | 位置 | 本项目用途 |
| --- | --- | --- |
| RKNN Toolkit2 | PC | 将 ONNX 转成 `.rknn` |
| RKNN Runtime `librknnrt.so` | RK3588/S 主控板 | C++ 部署节点加载并执行 `.rknn` |
| RKNPU2 内核驱动 | 主控板 BSP/固件 | 驱动 NPU 硬件 |

官方职责说明见 [Rockchip RKNN Toolkit2](https://github.com/airockchip/rknn-toolkit2)。本项目的 [策略 CMake](../src/quadruped_policy/CMakeLists.txt) 在 ARM64 上直接包含并链接工作区内的 `rknn/rknn_api.h` 和 `rknn/librknnrt.so`，不要把未知版本的 runtime 覆盖到系统目录。

### 5.1 记录板端版本

在主控板工作区执行：

```bash
export SIM2REAL_WS=/home/robot/Sim2real_master
cd "$SIM2REAL_WS"
file rknn/librknnrt.so
strings rknn/librknnrt.so | grep -m1 'librknnrt version'
sudo cat /sys/kernel/debug/rknpu/version
dmesg | grep -i rknpu
```

仓库当前 runtime 是 ARM64 `2.3.2 (429f97ae6b@2025-04-09)`，当前板端驱动为 `0.9.8`。
该组合已通过 1206 帧无动力回放；来源、哈希及验证记录见 `rknn/runtime_version.json`。

最可靠的运行时成对版本应在成功加载模型后通过 `rknn_query(..., RKNN_QUERY_SDK_VERSION, ...)` 取得；官方示例见 [rknn_create_mem_demo.cpp](https://github.com/airockchip/rknn-toolkit2/blob/master/rknpu2/examples/rknn_api_demo/src/rknn_create_mem_demo.cpp)。如果当前程序没有输出这项信息，应在验收工具或日志中补齐后再认定版本闭环。

Rockchip 没有在公开资料中给出覆盖所有 RK3588 板卡的完整 driver/runtime/toolkit 兼容矩阵。官方 FAQ 要求同时检查三者版本，并说明 RKNPU2 驱动随板卡固件升级；见 [RKNN Model Zoo FAQ](https://github.com/airockchip/rknn_model_zoo/blob/main/FAQ_CN.md)。不能把其他板卡的固件、内核驱动或“最新版” runtime 直接替换进来。

### 5.2 准备 PC 端转换环境

先以 Toolkit2 2.3.2 作为与仓库 runtime 相同的基线。它只用于减少变量，仍需在实际板端验证 driver/runtime/toolkit 是否兼容。

从官方 SDK 获取与转换 PC 的系统和 Python 版本匹配的 2.3.2 wheel，然后在转换 PC 创建独立环境：

```bash
export RKNN_VENV=/tmp/sim2real-rknn-venv
export RKNN_WHEEL=/path/to/vendor/rknn_toolkit2-2.3.2-*.whl
python3 -m venv "$RKNN_VENV"
source "$RKNN_VENV/bin/activate"
python -m pip install --upgrade pip
python -m pip install "$RKNN_WHEEL"
python -m pip show rknn-toolkit2
```

不要直接执行不带版本的 `pip install rknn-toolkit2`。wheel 的具体文件名取决于官方包支持的 Python 和主机平台，必须按随 SDK 提供的说明选择。

## 6. 在主控板原生编译工作区

先加载 ROS，并确认仓库 runtime 是 ARM64：

```bash
export SIM2REAL_WS=/home/robot/Sim2real_master
source /opt/ros/humble/setup.bash
cd "$SIM2REAL_WS"
file rknn/librknnrt.so
```

使用原生 Humble 编译：

```bash
./scripts/build_humble.sh
```

也可以使用根目录包装脚本：

```bash
./build.sh
```

两个入口均先加载 `/opt/ros/humble/setup.bash`，然后在工程根目录调用 `colcon build`。
缺少 Humble 或 ament/colcon 时直接报错。可先执行 `./build.sh --dry-run` 预览命令。

构建成功后：

```bash
source /opt/ros/humble/setup.bash
source "$SIM2REAL_WS/install/setup.bash"
ros2 pkg prefix quadruped_deploy
ldd "$SIM2REAL_WS/install/quadruped_deploy/lib/quadruped_deploy/quadruped_deploy_node" | grep rknn
```

成功条件：

- `colcon build` 所有包成功；
- `ros2 pkg prefix` 指向当前工作区；
- `ldd` 能解析到实际构建所链接的 `librknnrt.so`，没有 `not found`。

当前部署、反馈和校零路径使用 SDK 公共反馈快照接口，相关旧编译阻断已解除。
仍必须在当前目标板工作树完成原生 Humble 构建；任何编译或链接失败都是硬阻断。

## 7. 从训练模型生成部署模型

### 7.1 正确的模型边界

HIM/RUN 和 Flip 是两套独立的模型合同。`tools/model_convert/convert_model.sh` 只服务 HIM/RUN；
后空翻必须使用 [Flip 工具](../tools/flip_policy/README.md) 和 [Flip 部署说明](flip_policy_deployment.md)。
不要把 Flip 的 `[1,69]` 模型放入 `policy/himloco`，也不要使用 HIM 的 282 维 observation builder 运行 Flip。

原始训练 `.pt` 留在训练工程中。它通常是训练 checkpoint，不能直接放入主控板，也不能当成仓库转换脚本所说的 TorchScript 输入。

应在训练工程导出包含以下组件的完整 ONNX：

```text
obs_history
  -> observation normalizer
  -> HIM estimator
  -> actor
  -> actions
```

部署合同必须是：

| 项目 | 必须值 |
| --- | --- |
| 输入名 | `obs_history` |
| 输入 dtype/shape | `float32 [1,282]` |
| 含义 | 47 维单帧 × 6 帧，`frame_major_current_first` |
| 输出名 | `actions` |
| 输出 dtype/shape | `float32 [1,12]` |

仓库中的 `policy/himloco/policy.onnx` 保持原始导出不变。转换器会生成
`policy_compatible.onnx`，做两处等价重写——把 `ReduceL2` 展开为
`Mul -> ReduceSum -> Sqrt`，并把观测裁剪 `Min(Max(x, lo), hi)` 化简为
`x - Max(x - hi, 0)`——再用 Toolkit2 2.3.2 生成 `policy.rknn`；
`metadata.yaml` 同时记录兼容图、RKNN 的 SHA256 和 `rknn_compatibility_transform`。

### 7.2 HIM/RUN 模型验证与转换

在已经安装 `onnx` 的转换 PC、仓库根目录中执行：

```bash
./tools/model_convert/convert_model.sh \
  --onnx /path/to/policy.onnx \
  --rknn ./policy/himloco/policy.rknn \
  --metadata ./policy/himloco/metadata.yaml \
  --target rk3588 \
  --validate-only
```

也可以先查看不写文件的计划：

```bash
./tools/model_convert/convert_model.sh \
  --onnx /path/to/policy.onnx \
  --rknn ./policy/himloco/policy.rknn \
  --metadata ./policy/himloco/metadata.yaml \
  --target rk3588 \
  --dry-run
```

实际板卡若为 RK3588S，目标参数应与板型一致。任何动态维度、输入输出名称或形状错误都必须回到导出端处理。

### 7.3 HIM/RUN 转换并复制产物

验证通过后，在转换 PC 的新终端重新设置本地仓库路径。不要假定第 3 节开发机终端中的变量仍然存在。真实转换需要 Python 和 Toolkit2，因此先激活第 5.2 节创建的环境：

```bash
export SIM2REAL_WS=/absolute/path/to/Sim2real_master
export RKNN_VENV=/tmp/sim2real-rknn-venv
test -d "$SIM2REAL_WS" || { echo "本地仓库不存在: $SIM2REAL_WS" >&2; exit 1; }
test -f "$RKNN_VENV/bin/activate" || { echo "RKNN 环境不存在: $RKNN_VENV" >&2; exit 1; }
cd "$SIM2REAL_WS"
source "$RKNN_VENV/bin/activate"

./tools/model_convert/convert_model.sh \
  --onnx /path/to/policy.onnx \
  --rknn ./policy/himloco/policy.rknn \
  --metadata ./policy/himloco/metadata.yaml \
  --target rk3588
```

转换脚本见 [convert_model.sh](../tools/model_convert/convert_model.sh)，合同见 [config.yaml](../policy/himloco/config.yaml) 与 [metadata.yaml](../policy/himloco/metadata.yaml)。`policy.onnx`、`policy_compatible.onnx`、`.rknn` 与 `metadata.yaml` 应作为同一转换批次留档；复制到主控板时至少需要 profile、`.rknn` 和 `metadata.yaml`。

复制本身不依赖 Python 虚拟环境。在转换 PC 当前终端显式设置板端地址和板端工作区；下面三个示例值必须按实机替换：

```bash
export SIM2REAL_BOARD_USER=REPLACE_WITH_BOARD_USER
export SIM2REAL_BOARD_HOST=REPLACE_WITH_BOARD_IP
export SIM2REAL_BOARD_WS=/REPLACE/WITH/BOARD/Sim2real_master

: "${SIM2REAL_BOARD_USER:?请设置板端用户名}"
: "${SIM2REAL_BOARD_HOST:?请设置板端地址}"
: "${SIM2REAL_BOARD_WS:?请设置板端工作区绝对路径}"
case "$SIM2REAL_BOARD_USER:$SIM2REAL_BOARD_HOST:$SIM2REAL_BOARD_WS" in
  *REPLACE*) echo '请先替换全部板端占位值' >&2; exit 1 ;;
esac

RKNN_MODEL="$SIM2REAL_WS/policy/himloco/policy.rknn"
RKNN_METADATA="$SIM2REAL_WS/policy/himloco/metadata.yaml"
test -s "$RKNN_MODEL" || { echo "模型不存在或为空: $RKNN_MODEL" >&2; exit 1; }
test -s "$RKNN_METADATA" || { echo "metadata 不存在或为空: $RKNN_METADATA" >&2; exit 1; }

printf '即将复制到 %s@%s:%s/policy/himloco/\n' \
  "$SIM2REAL_BOARD_USER" "$SIM2REAL_BOARD_HOST" "$SIM2REAL_BOARD_WS"

rsync -av --progress \
  "$RKNN_MODEL" \
  "$RKNN_METADATA" \
  "${SIM2REAL_BOARD_USER}@${SIM2REAL_BOARD_HOST}:${SIM2REAL_BOARD_WS}/policy/himloco/"
```

在转换 PC 和主控板分别记录：

```bash
sha256sum policy/himloco/policy.rknn
sha256sum policy/himloco/metadata.yaml
```

两端哈希必须一致。主 launch 的默认路径见 [deploy_ri_4438.launch.py](../src/quadruped_deploy/launch/deploy_ri_4438.launch.py)。在板端加载成功、查询 SDK 版本并完成已知输入的推理验证之前，不能进入 `RL_ACTIVE`。

### 7.4 Flip 模型验证与转换

从仓库根目录将 NPZ 参考数据转换为运行时 CSV，并执行主机侧校验：

```bash
python3 tools/flip_policy/npz_to_csv.py \
  --input temp/ri4438_backflip.npz \
  --output policy/flip/backflip_reference.csv \
  --force
bash tools/flip_policy/convert_flip_model.sh --validate-only
```

在匹配 RKNN Toolkit2 的转换环境生成板端模型：

```bash
bash tools/flip_policy/convert_flip_model.sh \
  --target rk3588 \
  --force
```

该流程检查 69 维 action-only 合同、动作子图对 `time_step`/参考输出的依赖、131 帧参考数据和 ONNX parity，
再将 `flip.rknn` 与 metadata 写入 `policy/flip/`。目标板至少需要 `flip.rknn`、`backflip_reference.csv`、
`config.yaml` 和 `metadata.yaml`；源 ONNX、action-only ONNX 与 NPZ 建议和同一批次一起留档。

Flip 默认由 launch 注入以下参数，不通过 `policy_name` 切换：

```text
flip_policy_model_path = <policy_root>/flip/flip.rknn
flip_reference_path    = <policy_root>/flip/backflip_reference.csv
```

### 7.5 复制和核对 Flip 产物

复制到主控板后，分别记录文件哈希并与 `policy/flip/metadata.yaml` 核对：

```bash
sha256sum policy/flip/flip.rknn \
  policy/flip/flip_action.onnx \
  policy/flip/backflip_reference.csv \
  policy/flip/metadata.yaml
```

Flip metadata 当前记录 `board_runtime_verified: false`，主机侧转换或构建通过不能替代板端加载、版本查询、
已知向量推理和延迟验证。

## 8. 设备接入与权限

### 8.1 只枚举，不先使能

在主控板执行：

```bash
ls -l /dev/ttyACM*
ls -l /dev/ttyS7
ls -l /dev/input/by-id/
lsusb -nn
id
```

期望设备：

| 设备 | 数量/参数 | 用途 |
| --- | --- | --- |
| `/dev/ttyACM*` | 4 个支持的控制器，配置 4 Mbps | 四组电机/CAN 端口；按 `serial_id` 映射 |
| `/dev/ttyS7` | 1 路，460800 baud | Yesense IMU |
| `/dev/input/by-id/...-joystick` | 1 个唯一路径 | 手柄 手柄 |

先确认 `policy/devices.yaml` 的 Serial_Ports 稳定路径和硬件 YAML 中四个 `serial_id` 与实机一致，
再将 `policy/devices.yaml` 中的手柄 `CONFIGURE_*` 占位值替换为实机路径。数量不符、路径重复/歧义
或串口被其他进程占用时，校验器会 fail closed，不得继续。

### 8.2 使用设备组，不使用 `chmod 777`

检查设备所属组：

```bash
stat -c '%n owner=%U group=%G mode=%a' /dev/ttyACM* /dev/ttyS7 /dev/input/by-id/*-joystick
getent group dialout
getent group input
```

按实际组把运行用户加入 `dialout` 和 `input`：

```bash
sudo usermod -aG dialout "$USER"
getent group input >/dev/null && sudo usermod -aG input "$USER"
```

退出全部登录会话后重新登录，再用 `id` 确认新组生效。不要使用 `chmod 777`。ROS 2 分支的脚本不会更改设备权限；使用设备组或精确匹配的 udev 规则。

如需持久 udev 规则，先逐个获取真实属性：

```bash
udevadm info --query=property --name=/dev/ttyACM0
udevadm info --attribute-walk --name=/dev/ttyACM0
udevadm info --query=property --name=/dev/input/by-id/REPLACE_WITH_REAL_GAMEPAD-joystick
```

规则必须用实机读取的 VID、PID、serial 或物理端口信息，并设置到具体设备组和 `0660`。不要从示例复制虚构属性。

### 8.3 四路电机身份是独立硬门槛

当前 SDK 按 `robot/Serial_Type` 枚举支持的 CDC-ACM 控制器，再读取硬件 YAML 中每个 CAN port 的
`serial_id` 建立拓扑；数量不符、重复、缺失或设备不是支持的控制器时拒绝启动。没有 `Serial_Type`
时才使用 `Serial_Ports` 稳定绑定回退。

因此：

- 日志中的 FL/FR/RL/RR 只是配置标签，不自动证明物理腿身份；
- 一次看到 12 路反馈，只能证明有反馈，不能证明腿和关节映射正确；
- `serial_id` 只解决软件拓扑索引，不能证明标签与实物腿一致；
- 校零和任何运动前，必须把占位值换成真实路径，并逐路做实物核对。

这项没有完成时，文档后面的校零和运动章节只能阅读，不能执行。

## 9. 无动力单项检查

这一步只在 ROS 原生构建已经通过后执行。完整命令见 [运行时诊断指南](./runtime_diagnostics.md)，这里保留顺序和门槛。

1. 启动 ROS 2 节点，检查 `ros2 node list` 和 `ros2 topic list`。
2. 在部署节点未运行的独立环境中检查 `/joy`、`/joy_msg` 和 `/cmd_vel`。
3. 单独启动 Yesense，检查 `/imu/data` 的 header、角速度、加速度、姿态和频率。
4. 比较 `/imu/data` 与厂家原始话题时，先考虑坐标和单位差异。
5. 只有在串口身份和当前编译问题解决后，才运行电机反馈工具。

当前 IMU 驱动已经加入默认绕 X 轴 `+90°` 的安装变换：

```text
[base_x, base_y, base_z] = [imu_x, -imu_z, imu_y]
```

`/imu/data` 默认标记为 `base_link`；角速度为 rad/s，加速度为 m/s²且不去重力，姿态也做了安装补偿。实现见 [yesense_driver.cpp](../src/yesense_imu/src/yesense_driver.cpp)。必须用实际安装方向验证这个 `90/0/0`，不能因为代码存在就假定物理安装一定正确。

主 [deploy.sh](../scripts/deploy.sh) 会启动 IMU、手柄和部署节点，并初始化电机及发送控制帧。它不是观察命令，不能用于本阶段的普通诊断。

## 10. 电机反馈与校零

本节只适用于第 0 节全部阻断项关闭、稳定串口身份已经实现、机器人有机械支撑且物理急停/驱动断能经过验证的环境。

### 10.1 独占反馈检查

确认主部署、校零程序和其他串口进程都未运行后：

```bash
export SIM2REAL_WS=/home/robot/Sim2real_master
cd "$SIM2REAL_WS"
source /opt/ros/humble/setup.bash
source "$SIM2REAL_WS/install/setup.bash"
./scripts/feedback.sh once:=true
```

`feedback.sh` 独占四路串口，不能与主部署或 `set_zero` 并行。即使 12 路都有数值，也必须对照实体逐路确认身份、关节和方向；不要只依据软件标签。

### 10.2 理解两个坐标系

部署层关节角不是底层原始角，关系为：

```text
q_joint = q_raw * direction + motor_zero_angles
```

方向和零位定义见 [ri_4438_hardware.yaml](../policy/ri_4438_hardware.yaml)。因此 `/error_joint_states` 的原始反馈不能与 `/qd_motor_state` 逐项按相同数值比较。

### 10.3 摆好机械姿态

当前正确的四腿校零姿态是：

```text
[hip, thigh, calf] = [0.0, 0.9, -1.8] rad
四条腿重复，共 12 关节
```

`scripts/set_zero.sh` 和真实配置使用的校零姿态均为 `[0, 0.9, -1.8] × 4`；仍需用实物治具和方向检查确认，不能只凭脚本默认值执行。

校零前必须：

- 将机身固定在可靠机械支架上，足端不承重；
- 确认四腿、三个关节和方向逐一对应；
- 使用量具或治具摆到目标角度；
- 清空机器人周围人员和线缆；
- 物理急停或驱动断能在操作者触手可及位置。

### 10.4 执行校零

全部 12 个电机：

```bash
./scripts/set_zero.sh
```

等价的显式写法：

```bash
./scripts/set_zero.sh -1
```

单个电机：

```bash
./scripts/set_zero.sh MOTOR_INDEX
```

`MOTOR_INDEX` 只能是 `0..11`，表示程序中的电机向量索引，不是 CAN ID。脚本完成写入后仍会以约 100 Hz 循环，需要按 `Ctrl+C` 结束。结束后确认进程退出，再独占运行反馈工具复核；不要让反馈、校零和主部署同时占用串口。

任何关节方向、实体身份或零位结果不符合预期，都应停止并回到身份映射检查，不能靠再次批量校零掩盖问题。

## 11. 主部署前的最终验收门槛

在第一次使能前，逐项留下证据：

| 类别 | 必须满足 |
| --- | --- |
| 系统 | RK3588/S、ARM64、Ubuntu 22.04、板厂 RKNPU2 驱动已确认 |
| 构建 | 目标板原生 ament/colcon 全部通过，没有私有接口绕过 |
| HIM 模型 | 完整 HIM、静态 `[1,282] -> [1,12]`、RKNN 与 metadata 哈希一致 |
| Flip 模型 | `flip_action.onnx` 为 `[1,69] -> [1,12]`，参考 CSV 为 131 帧/50 Hz，RKNN 与 metadata 哈希一致 |
| RKNN | HIM 和 Flip 的 toolkit/runtime/driver 版本已记录，板端加载、SDK version query 和已知向量推理通过 |
| 串口 | 四路物理身份稳定，重启进程和系统后仍一致 |
| IMU | `base_link` 坐标、X+90° 安装变换与实物验证一致 |
| 电机模式 | `0xB0` / control_type 12 的固件语义、反馈和故障行为有证据 |
| 控制参数 | 有效 PD、力矩上限和训练合同的差异已评审并台架验证 |
| 安全 | 物理急停/断能、通信 watchdog、停止确认均已验证 |
| 场地 | 机械支撑、限位空间、人员分工和断电权限明确 |

任何一项为“未知”都等同于“不通过”。不要因为节点能启动、能看到 12 路反馈或模型文件存在就进入运动阶段。

## 12. 条件满足后的主启动与 FSM 使用

### 12.1 启动前

1. 机器人保持趴卧并由机械支撑保护。
2. 操作者确认实际物理急停/驱动断能可用。
3. 手柄 速度摇杆回中，手柄电量和接收器正常。
4. 没有反馈、校零或第二个部署进程占用串口。
5. IMU、模型和电机健康门槛均已通过。

在主控板执行：

```bash
export SIM2REAL_WS=/home/robot/Sim2real_master
cd "$SIM2REAL_WS"
source /opt/ros/humble/setup.bash
source "$SIM2REAL_WS/install/setup.bash"
./scripts/deploy.sh
```

这条命令会初始化电机并发送控制帧，不是只读测试。第一次启动应在机械支撑、急停可用和第二名观察人员在场的受控环境中进行。

另开终端只读观察日志和话题，命令见 [运行时诊断指南](./runtime_diagnostics.md)。初始状态应为 `IDLE`；策略和 RL gate 必须 ready 后才可能进入 RUN。

### 12.2 FSM 操作顺序

| 当前状态 | 手柄 操作 | 预期状态 | 说明 |
| --- | --- | --- | --- |
| `IDLE` | LT、RT 均按下到 `> 0.5`，同时保持 Start `> 0.5` | `STAND_TRANSITION`，约 3 秒后 `STAND` | 只有执行器 gate、电机反馈和 IMU 健康才接受 |
| `STAND` | LT、RT 均按下并保持 LB `> 0.5` | `RUN` | 模型和 RL gate 必须有效；LB 释放后才能再次切换 |
| `RUN` | LT、RT 均按下并保持 LB `> 0.5` | `FLIP` 准备态 | 退出行走策略，Flip runner 保持待命 |
| `FLIP` 准备态 | LT、RT 均按下并保持 LB `> 0.5` | `RUN` | 返回行走策略 |
| 任意非故障状态 | LT、RT 均按下并保持 RB `> 0.5` | `SIT_TRANSITION`，约 3 秒后 `SIT` | 参考项目的趴下命令 |
| 任意运行状态 | Back 或 Center | `IDLE` | 软件停止辅助，不等于硬件物理断能保证 |
| 故障 | 自动进入 | `FAULT_STOP` | 状态锁存；排故后重启，不在原进程继续尝试 |

Start、RB、LB 的模式命令必须同时按住两只扳机；Center 是保持型停止命令。先在部署节点未运行的独立手柄检查中确认实际 手柄 映射，部署运行时不要为了“看日志”随意逐键测试。

### 12.3 不同模式下的统一手柄映射

部署 launch 启动一个 `joystick_adapter.py` 节点（ROS 名称 `/joy_teleop`），直接只读采集
Linux 输入事件。它按设备身份、轴及按键码识别北通 BFM/DInput 与 XInput，使用驱动报告的
实际量程将扳机统一为松开 0、按到底 1，将摇杆统一为向前/向左为正。
切换模式或拔插后自动重开设备、重新选择映射，无需手动修改 `joy.yaml`。
断开时停止发布控制消息，由现有状态机执行回到 SIT 的逻辑。

| 实体控件 | 功能（各模式相同） |
| --- | --- |
| LT + RT + Start | 起立 |
| LT + RT + LB | STAND / RUN 切换 |
| LT + RT + RB | 趴下 |
| FLIP 中 LT + RT + A | 触发后空翻 Tracking；131 帧完成后回到 FLIP 准备态 |
| FLIP 中 LT + RT + B/X/Y | 当前无动作，仅保留方向事件桩 |
| 左摇杆上下 / 左右 | 前后 / 横向速度 |
| 右摇杆左右 | 转向速度 |
| Home / Back / 右摇杆点击 | 软件停止并回到 IDLE |

读取 `/joystick_mode` 可查看当前选中的模式，`/joy_msg` 是统一后的输入，`/joy` 是用于诊断的
设备输入（其编号随模式变化）。部署运行时不要启动另一套手柄发布节点。

```bash
ros2 topic echo /joystick_mode
ros2 topic echo /joy_msg
```

如果设备使用未收录的蓝牙、有线或其他布局，程序会明确提示校准，不猜测实体按键。
在部署进程停止后运行以下命令，按终端提示逐个按住实体控件，再按回车。
校准只读取手柄，不发布控制话题；结果按设备签名保存到
`~/.config/sim2real/joystick_profiles.json`，该模式以后自动加载。

```bash
python3 src/quadruped_deploy/scripts/joystick_adapter.py --inspect
python3 src/quadruped_deploy/scripts/joystick_adapter.py --calibrate
```

自定义布局须暴露独立的双扳机、双摇杆、十字轴，以及 A/B/X/Y、LB/RB、Back/Start、Home
和摇杆点击。若某模式根本不向主机报告某个控件，软件无法补出该输入。

## 13. 正常停机

正常停机可在确认支撑和急停可用后按 Center 或 Back 请求软件停止，也不要先运行强制停进程脚本。按以下顺序：

1. 将速度命令归零，确认机器人不再行走。
2. 如果在 `RUN`，同时按住 LT、RT、LB 回到 `STAND`。
3. 同时按住 LT、RT、RB，等待约 3 秒，确认到达 `SIT` 且机械支撑稳定。
4. 按 Center 或 Back，请求软件停止并回到 `IDLE`。
5. 通过实际硬件状态确认电机停止；软件日志不能代替物理确认。
6. 在运行部署的终端按 `Ctrl+C`，等待节点正常退出。
7. 确认机器人安全后，在主控板执行：

```bash
sync
sudo poweroff
```

等待主控板完全关机，再按设备规定断开机器人电源。

仓库的 [stop.sh](../scripts/stop.sh) 会先请求 ROS 正常退出并等待停止帧/串口排空，超时后发送 TERM；
它不会用 SIGKILL 绕过清理。TERM 后仍有进程时脚本返回失败并保持故障可见。当前电机协议没有
STOP ACK，所以脚本成功退出仍不构成电机已物理停止的证明。

## 14. 紧急情况

紧急情况下，优先使用这台机器人实际配备且已验证的物理急停或驱动断能措施。Center、Back 和软件停止脚本只能作为辅助，因为：

- 手柄、ROS 节点或主控板可能已失去响应；
- 当前通信 watchdog 配置为 0；
- 停止命令没有设备 ACK 或停机状态闭环证据；
- 进程可能卡住，且软件发送成功不等于驱动已执行停止。

在没有明确的物理急停/断能方案前，不得进行带动力测试。故障进入 `FAULT_STOP` 后，先断能、固定机器人、读取日志并排除原因，再重启整套部署；不要在锁存状态中反复尝试按钮。

## 15. 常见问题

| 现象 | 处理方向 | 是否可继续 |
| --- | --- | --- |
| 板端不是 `aarch64/focal` | 重新确认板卡和系统方案 | 否 |
| `/dev/rknpu*` 或驱动版本缺失 | 回到板厂 BSP/镜像，不替换未知驱动 | 否 |
| ROS apt SHA256 不通过 | 删除下载文件，核对官方发布页和网络后重下 | 否 |
| `rosdep` 忽略 Humble | 使用 `--rosdistro humble` | 解决后继续 |
| 构建脚本提示缺少 Humble/ament/colcon | 安装原生 ROS 2 Humble 和 `python3-colcon-common-extensions` | 否 |
| ONNX 实际哈希与 metadata 不一致 | 从该 ONNX 重新转换并生成匹配 metadata，不手改哈希 | 否 |
| `policy.rknn` 或 `policy_compatible.onnx` 缺失 | 在受支持 Toolkit2 环境重新生成并完成板端校验 | 否 |
| `librknnrt.so` 或 driver 版本不明 | 记录 toolkit/runtime/driver，并在板端 query | 否 |
| 四个 by-id 口都有反馈但腿不确定 | 保持显式稳定绑定，并逐路实物核对 role | 否 |
| IMU 有数据但轴向不对 | 核对实物安装和 X+90° 参数 | 否 |
| `/qd_motor_state` 与 raw 不相等 | 按 direction 和 zero 公式比较 | 仅诊断 |
| FSM 不接受使能 | 查电机反馈、IMU 健康和组合上升沿 | 不强行绕过 |
| `FAULT_STOP` | 物理断能、排故、重启部署 | 否 |

话题、字段和只读命令统一参考 [运行时诊断指南](./runtime_diagnostics.md)，避免在主部署运行时误把手柄或电机命令当作普通观察操作。

## 16. 部署记录模板

第一次部署时至少记录以下信息：

```text
板卡厂商/型号：
SoC：RK3588 / RK3588S
镜像名称和校验值：
uname -a：
Ubuntu VERSION_ID / VERSION_CODENAME：
RKNPU2 driver version：
librknnrt version：
Toolkit2 version：
ONNX SHA256：
RKNN SHA256：
metadata SHA256：
源码 commit：
本地未提交改动说明：
四路物理串口身份映射：
IMU 实物安装和变换：
有效 Kp/Kd 证据：
力矩限幅证据：
命令模式/固件协议版本：
watchdog 与停止确认结果：
物理急停/断能验证人和日期：
校零复核人和日期：
```

只有记录中的关键安全和兼容性项目都有可复核证据，才把该主控板标记为可用于实机部署。
