# Quadruped Sim2real

## 目录

```text
config/                         通用配置
robot/<robot>/{hardware,software,policy}/
scripts/                        构建、运行、停止、调零与反馈脚本
tools/model_convert/locomotion/  locomotion 模型转换
tools/model_convert/flips/       flips 模型转换
tools/debug/                     调试工具
src/                             ROS 2 软件包
docs/                            架构、部署、配置、模型和诊断文档
```

## 构建

```bash
./scripts/build.sh
```

需要直接调用 RKNN C API 的 ROS 2 包应依赖 `rknn_runtime`，不要再引用策略包目录下的私有路径：

```cmake
find_package(rknn_runtime REQUIRED)
ament_target_dependencies(my_target rknn_runtime)
```

这样即可使用 `#include <rknn_api.h>`，并通过 `rknn_runtime::rknn_runtime`
链接统一安装的 `librknnrt.so`。包内提供的运行时适用于 RK3588/aarch64；非 ARM
主机可关闭各策略包的 RKNN 选项进行纯逻辑测试。

## 部署与停止

```bash
./scripts/deploy.sh npu
./scripts/stop.sh
```

## 调零与反馈

```bash
./scripts/moter_set_zero.sh
./scripts/moter_feedback.sh
```

## 文档

从 [文档入口](docs/README.md) 开始。主控板部署、配置参考、模型转换、运行时诊断和 systemd 服务管理均已按当前目录结构整理。
