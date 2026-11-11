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

## 部署与停止

```bash
./scripts/deploy.sh cpu
./scripts/stop.sh
```

## 调零与反馈

```bash
./scripts/moter_set_zero.sh
./scripts/moter_feedback.sh
```

## 自启服务

```bash
./scripts/service_manager.sh install -cpu
```

## 文档

从 [文档入口](docs/README.md) 开始。主控板部署、配置参考、模型转换、运行时诊断和 systemd 服务管理均已按当前目录结构整理。