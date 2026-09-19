#!/usr/bin/env python3

import argparse
import csv
import os
import signal
import sys
import threading
from dataclasses import dataclass
from typing import List, Optional

DEFAULT_OUTPUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motor_error_logs")

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError as exc:
    raise SystemExit(
        "缺少 matplotlib，请先安装 python3-matplotlib 或在当前 Python 环境中安装 matplotlib"
    ) from exc

try:
    import message_filters
    import rospy
    from sensor_msgs.msg import JointState
except ImportError as exc:
    raise SystemExit(
        "缺少 ROS Python 依赖，请先 source /opt/ros/noetic/setup.bash 和工作区 devel/setup.bash"
    ) from exc


@dataclass
class Sample:
    time_rel: float
    joint_names: List[str]
    actual: List[float]
    target: List[float]
    error: List[float]
    velocity: List[float]


class MotorErrorRecorder:
    def __init__(self, state_topic: str, target_topic: str, output_dir: str, slop: float) -> None:
        self.state_topic = state_topic
        self.target_topic = target_topic
        self.output_dir = output_dir
        self.slop = slop

        self.samples: List[Sample] = []
        self.samples_lock = threading.Lock()
        self.joint_names: Optional[List[str]] = None
        self.start_stamp: Optional[float] = None
        self.stop_requested = False
        self.collecting = True

        self.state_sub = message_filters.Subscriber(self.state_topic, JointState)
        self.target_sub = message_filters.Subscriber(self.target_topic, JointState)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.state_sub, self.target_sub],
            queue_size=100,
            slop=self.slop,
            allow_headerless=False,
        )
        self.sync.registerCallback(self._callback)

    def _callback(self, state_msg: JointState, target_msg: JointState) -> None:
        if not self.collecting:
            return

        actual = list(state_msg.position)
        target = list(target_msg.position)

        if not actual or not target:
            rospy.logwarn_throttle(2.0, "收到空的 JointState，跳过本次样本")
            return

        if len(actual) != len(target):
            rospy.logwarn_throttle(
                2.0,
                "目标和实际关节数量不一致: state=%d target=%d",
                len(actual),
                len(target),
            )
            return

        velocity = list(state_msg.velocity) if len(state_msg.velocity) == len(actual) else [0.0] * len(actual)
        error = [target[i] - actual[i] for i in range(len(actual))]

        stamp = state_msg.header.stamp.to_sec()
        if stamp == 0.0:
            stamp = rospy.Time.now().to_sec()

        with self.samples_lock:
            if not self.collecting:
                return

            if self.joint_names is None:
                if state_msg.name and len(state_msg.name) == len(actual):
                    self.joint_names = list(state_msg.name)
                else:
                    self.joint_names = [f"j{i}" for i in range(len(actual))]

            if self.start_stamp is None:
                self.start_stamp = stamp

            self.samples.append(
                Sample(
                    time_rel=stamp - self.start_stamp,
                    joint_names=list(self.joint_names),
                    actual=actual,
                    target=target,
                    error=error,
                    velocity=velocity,
                )
            )

    def request_stop(self, *_args) -> None:
        self.stop_requested = True
        rospy.signal_shutdown("stop requested")

    def run(self, duration: float) -> int:
        signal.signal(signal.SIGINT, self.request_stop)
        signal.signal(signal.SIGTERM, self.request_stop)

        rospy.loginfo("开始记录电机误差: state=%s target=%s", self.state_topic, self.target_topic)

        if duration > 0:
            end_time = rospy.Time.now().to_sec() + duration
            rate = rospy.Rate(20)
            while not rospy.is_shutdown() and not self.stop_requested:
                if rospy.Time.now().to_sec() >= end_time:
                    break
                rate.sleep()
        else:
            rospy.spin()

        return self.flush()

    def flush(self) -> int:
        self.collecting = False
        self.state_sub.unregister()
        self.target_sub.unregister()

        with self.samples_lock:
            samples = list(self.samples)

        if not samples:
            rospy.logerr("没有采集到任何同步样本，请确认 /qd_motor_state 和 /qd_motor_target 正在发布")
            return 1

        os.makedirs(self.output_dir, exist_ok=True)

        csv_path = os.path.join(self.output_dir, "motor_errors.csv")
        summary_path = os.path.join(self.output_dir, "motor_error_summary.png")

        self._write_csv(csv_path, samples)
        self._write_summary_plot(summary_path, samples)
        self._write_joint_plots(samples)

        rospy.loginfo("已保存 %d 条样本到 %s", len(samples), self.output_dir)
        rospy.loginfo("CSV: %s", csv_path)
        rospy.loginfo("汇总图: %s", summary_path)
        return 0

    def _write_csv(self, csv_path: str, samples: List[Sample]) -> None:
        joint_names = samples[0].joint_names
        with open(csv_path, "w", newline="") as csv_file:
            writer = csv.writer(csv_file)
            header = ["time"]
            for joint_name in joint_names:
                header.extend([
                    f"{joint_name}_actual",
                    f"{joint_name}_target",
                    f"{joint_name}_error",
                    f"{joint_name}_velocity",
                ])
            writer.writerow(header)

            for sample in samples:
                row = [f"{sample.time_rel:.6f}"]
                for index in range(len(joint_names)):
                    row.extend([
                        f"{sample.actual[index]:.9f}",
                        f"{sample.target[index]:.9f}",
                        f"{sample.error[index]:.9f}",
                        f"{sample.velocity[index]:.9f}",
                    ])
                writer.writerow(row)

    def _write_summary_plot(self, plot_path: str, samples: List[Sample]) -> None:
        joint_names = samples[0].joint_names
        times = [sample.time_rel for sample in samples]

        fig, ax = plt.subplots(figsize=(16, 8))
        for index, joint_name in enumerate(joint_names):
            errors = [sample.error[index] for sample in samples]
            ax.plot(times, errors, label=joint_name, linewidth=1.2)

        ax.set_title("Motor Position Error Summary")
        ax.set_xlabel("Time [s]")
        ax.set_ylabel("Target - Actual [rad]")
        ax.grid(True, linestyle="--", alpha=0.3)
        ax.legend(loc="upper right", ncol=2, fontsize=8)
        fig.tight_layout()
        fig.savefig(plot_path, dpi=160)
        plt.close(fig)

    def _write_joint_plots(self, samples: List[Sample]) -> None:
        joint_names = samples[0].joint_names
        times = [sample.time_rel for sample in samples]

        for index, joint_name in enumerate(joint_names):
            actual = [sample.actual[index] for sample in samples]
            target = [sample.target[index] for sample in samples]
            error = [sample.error[index] for sample in samples]

            fig, axes = plt.subplots(2, 1, figsize=(14, 8), sharex=True)

            axes[0].plot(times, actual, label="actual", linewidth=1.5)
            axes[0].plot(times, target, label="target", linewidth=1.2)
            axes[0].set_ylabel("Position [rad]")
            axes[0].set_title(joint_name)
            axes[0].grid(True, linestyle="--", alpha=0.3)
            axes[0].legend(loc="upper right")

            axes[1].plot(times, error, color="tab:red", linewidth=1.4)
            axes[1].set_xlabel("Time [s]")
            axes[1].set_ylabel("Error [rad]")
            axes[1].grid(True, linestyle="--", alpha=0.3)

            fig.tight_layout()
            safe_name = joint_name.replace("/", "_")
            fig.savefig(os.path.join(self.output_dir, f"{safe_name}_error.png"), dpi=160)
            plt.close(fig)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="记录每个电机的目标位置、实际位置和差值，并生成图表")
    parser.add_argument("--state-topic", default="/qd_motor_state", help="实际关节状态话题")
    parser.add_argument("--target-topic", default="/qd_motor_target", help="目标关节状态话题")
    parser.add_argument("--duration", type=float, default=10.0, help="记录时长，秒。<=0 表示直到 Ctrl+C")
    parser.add_argument("--output-dir", default=DEFAULT_OUTPUT_DIR, help="CSV 和图表输出目录")
    parser.add_argument("--slop", type=float, default=0.03, help="目标和状态话题的时间同步容差，单位秒")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    rospy.init_node("motor_error_recorder", anonymous=True)

    recorder = MotorErrorRecorder(
        state_topic=args.state_topic,
        target_topic=args.target_topic,
        output_dir=args.output_dir,
        slop=args.slop,
    )
    return recorder.run(args.duration)


if __name__ == "__main__":
    sys.exit(main())