# 项目协作说明

## 项目概览

本项目是面向 RI-4530、RI-5036 等四足机器人的 ROS 2 Humble sim-to-real 部署工作区。
主要运行链路由以下部分组成：

- `quadruped_deploy`：高层部署节点、控制循环、FSM 协调、策略调用和运行时日志。
- `quadruped_fsm`：与 ROS、硬件和策略运行时无关的状态机、手柄事件解释和姿态插值库。
- `quadruped_policy`：locomotion/SuperMimic 策略的观测构造、历史帧和 ONNX/RKNN runner。
- `quadruped_flip_policy`：Flip 策略 runner。
- `livelybot_serial`：UART/CAN、电机拓扑、反馈缓存和电机命令传输。
- `livelybot_bringup`：外部硬件库提供的电机反馈和调零工具入口，不要随意修改其源码或 launch 契约。
- `quadruped_config`：工程侧共享配置解析、机器人型号发现和硬件工具参数桥接。
- `yesense_imu`：Yesense IMU 驱动节点。

## 目录职责

- `src/`：ROS 2 包和库源码。
- `config/`：跨机器人共享的设备、硬件、手柄和安全配置。
- `robot/<robot_name>/`：机器人型号专用硬件、软件和策略工件。
- `scripts/`：面向用户的构建、部署、反馈、调零和停止脚本。
- `docs/`：架构、配置、部署和运行时诊断文档。
- `tools/`：模型转换和调试工具。

## ROS 2 架构约定

- 独立进程之间使用 ROS 2 topic；不要把 ROS 2 包误认为 ROS 2 节点。
- FSM、策略 runner 和硬件后端目前是部署进程内的库或对象，不要未经评估就改成 topic 流水线。
- 1 kHz 电机控制闭环应保持进程内直接调用，避免把实时命令路径放入 DDS。
- ROS 回调只负责接收外部输入并更新领域快照；控制线程负责读取快照、生成目标和发送硬件命令。
- 任何涉及硬件停止、故障升级或代际编号的修改，都必须检查线程同步、陈旧结果和停止路径。
- 不要让策略、FSM 或硬件库隐式创建新的 ROS 节点；新增 ROS 接口时应明确其所有者和生命周期。

## 配置约定

- 配置组合和 YAML 展平逻辑统一放在 `quadruped_config`，不要在 `quadruped_deploy`、脚本或硬件工具中复制实现。
- 新增同一控制族的机器人型号时，优先添加 `robot/<robot_name>/` 配置目录；不要在 launch 中新增型号白名单或 `if robot_name == ...` 分支。
- 有效机器人型号目录至少需要 `hardware/config.yaml`。
- 现有硬件工具使用 `config/devices.yaml` 与型号硬件配置的合并结果。
- `src/livelybot_bringup` 被视为外部库接口。除非用户明确要求，不修改其中的源码、参数契约或 launch 文件。
- 修改配置字段时，检查 C++ 参数读取、Python launch、硬件工具脚本、文档和测试是否保持一致。
- 路径优先通过 `SIM2REAL_CONFIG_ROOT`、`SIM2REAL_ROBOT_ROOT` 和 `SIM2REAL_ROBOT_NAME` 配置；默认机器人为 `ri_4530`。

## 修改规范

- 修改前先阅读相关 `AGENTS.md`、`package.xml`、`CMakeLists.txt`、launch 文件和测试；只阅读完成任务所需的代码范围。
- 优先使用 `rg` 精确搜索，不要无目的地全文读取大型源文件。
- 手工修改文件使用 `apply_patch`，不要用 shell 重定向或 Python 脚本直接覆盖文件。
- 默认使用 ASCII；已有中文文档或明确需要中文时才加入非 ASCII 内容。
- 不要撤销用户已有的未提交修改；无关修改应保留并忽略。
- 保持改动范围最小，避免顺手重构与任务无关的模块。
- 不要把构建目录、安装目录、日志、Python 缓存或临时参数文件提交到版本库。

## 构建与测试

目标环境是 Ubuntu 22.04、ROS 2 Humble 和 `colcon`。

构建：

```bash
./scripts/build.sh
```

运行测试：

```bash
./scripts/build.sh --test
```

Python 测试也可以直接运行：

```bash
python3 -m pytest
```

只修改 Python 配置或 launch 时，至少检查：

- `python3 -m py_compile`；
- `python3 -m pytest` 中相关测试；
- `git diff --check`；
- shell 脚本使用 `bash -n` 检查。

涉及硬件的测试不得在没有用户明确授权和硬件准备的情况下自动执行。优先使用配置解析测试、单元测试、模拟后端和 launch 参数检查。

## 硬件安全

- `deploy`、`motor_feedback` 和 `motor_set_zero` 可能访问相同 UART/CAN 设备，不要并行启动。
- 调零前必须确认机械姿态、电机方向、反馈身份和硬件配置正确。
- 修改电机发送、停止、反馈健康、限幅或故障升级逻辑时，应同时检查所有停止路径和锁顺序。
- 不要为了测试绕过电机保护、反馈校验或停止确认逻辑。
- 工具脚本的硬件互斥锁必须保留，除非用户明确要求改变资源管理方式。

## 交付要求

完成代码修改后说明：

1. 修改了哪些文件以及每个文件的目的；
2. 执行了哪些构建或测试；
3. 哪些测试因环境、硬件或依赖限制未执行；
4. 是否存在需要用户手动验证的 ROS 2、串口、CAN、模型或运行时行为。



## 来自用户的额外提示
1. 在修改本文件时，请不要删改本段落，尽管其内容可能和上述内容重合
2. 如果遇到上述内容与本内容重合的，可考虑清除上方相关内容
3. 请保证该段落位于本文件最后

### 工作区提示
1. 项目规模目前十分庞大，经测试如果你采取大量通读代码的工作模式，在256k上下文限制下会频繁溢出，频繁压缩的同时降低工作效率。因此，在工作时请尽可能采用精确搜索的方式进行工作，非必要不直接阅读代码文件全文,尽管这可能降低你的工作速度
2. 优先让我来执行构建步骤，你的沙箱环境在进行构建操作时经常会出现问题。如果你要尝试构建任务，请至多尝试一次，失败后不再次尝试构建。如果构建操作是完成任务必须进行的步骤之一，请在此暂停任务执行并要求我执行构建，让我反馈给你情况以后再继续任务

### 工具提示
1. 开发环境有安装pytest，调用命令是python3 -m pytest。如果无法使用且尝试其他方式调用工具无效，请优先暂停工作并让我检修环境
2. 如果你需要额外的工具来进行任务，或者当前环境下某些之前可以使用的工具无法再次使用，请优先暂停任务，向我提出请求安装该工具/修复环境并给出合理的安装/修复/检查步骤，而不是擅自采用其他绕弯路的方法完成任务
### 杂项提示
1. 要求生成提交信息时，请使用约定式提交，类型和作用域使用英文，内容优先使用中文。如："feat(hello): 你好世界"
2. 编写CPP代码时必须为外部能调用的函数配上合理的doxygen注释。
	- 至少要包含brief,param[in/out],retval/return三个内容，函数没有参数时允许没有param内容
	- tag和具体内容之间使用tab分隔
	- 可选details具体介绍函数
	- 可选note记录笔记说明
	- 可选attention记录重要信息
	- 例子如下
```cpp
/**
 * @brief	将CAN端口添加到外部向量
 * @param[in]	_CANport 外部CAN端口指针向量
 * @details	将当前CAN板的所有CAN端口添加到指定的外部向量中
 * @return	none
 */
void canboard::push_CANport(std::vector<canport*> *_CANport)
{
    for (canport *c : CANport)
    {
        _CANport->push_back(c);
    }
}
```
3. 编写python代码时也必须为外部能调用的函数添加合理格式的注释