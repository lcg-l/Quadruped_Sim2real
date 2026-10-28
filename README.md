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
```

## 构建

```bash
./scripts/build.sh
```

## 部署与停止

```bash
./scripts/deploy.sh
./scripts/stop.sh
```

## 调零与反馈

```bash
./scripts/moter_set_zero.sh
./scripts/moter_feedback.sh
```
