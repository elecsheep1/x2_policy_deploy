#!/usr/bin/env python3
"""只读采集 X2 关节与 IMU 状态，不发布控制命令。"""

import argparse
import json
import time
from collections import Counter
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import Imu
from aimdk_msgs.msg import JointStateArray


TOPICS = (
    ("/aima/hal/joint/arm/state", JointStateArray),
    ("/aima/hal/joint/leg/state", JointStateArray),
    ("/aima/hal/joint/waist/state", JointStateArray),
    ("/aima/hal/imu/torso/state", Imu),
    ("/aima/hal/imu/chest/state", Imu),
)


class StateRecorder(Node):
    def __init__(self, output_dir):
        super().__init__("x2_sysid_state_recorder")

        self.output_dir = output_dir
        self.started_mono_ns = time.monotonic_ns()
        self.started_wall_ns = time.time_ns()
        self.counts = Counter()
        self.finished = False

        # 大缓冲减少逐条写盘次数。
        self.file = (output_dir / "states.jsonl").open(
            "w",
            encoding="utf-8",
            buffering=1024 * 1024,
        )

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.subscriptions_kept = []
        for topic, message_type in TOPICS:
            sub = self.create_subscription(
                message_type,
                topic,
                lambda msg, topic=topic: self.record(topic, msg),
                qos,
            )
            self.subscriptions_kept.append(sub)

        self.create_timer(1.0, self.report)
        self.get_logger().info(f"Recording to {output_dir}")

    def record(self, topic, msg):
        # 先取接收时间，再做消息转换。
        receive_mono_ns = time.monotonic_ns()
        receive_wall_ns = time.time_ns()

        row = {
            "topic": topic,
            "receive_monotonic_ns": receive_mono_ns,
            "receive_wall_ns": receive_wall_ns,
            "message": message_to_ordereddict(msg),
        }

        self.file.write(
            json.dumps(
                row,
                ensure_ascii=False,
                separators=(",", ":"),
                allow_nan=False,
            )
            + "\n"
        )
        self.counts[topic] += 1

    def report(self):
        elapsed = (
            time.monotonic_ns() - self.started_mono_ns
        ) / 1e9

        text = " | ".join(
            f"{topic}: {self.counts[topic]} "
            f"({self.counts[topic] / max(elapsed, 1e-9):.1f} Hz avg)"
            for topic, _ in TOPICS
        )
        self.get_logger().info(text)
        self.file.flush()

    def finish(self, completed, error=None):
        if self.finished:
            return
        self.finished = True

        ended_mono_ns = time.monotonic_ns()
        self.file.flush()
        self.file.close()

        summary = {
            "completed_duration": completed,
            "error": error,
            "started_wall_ns": self.started_wall_ns,
            "duration_s": (
                ended_mono_ns - self.started_mono_ns
            ) / 1e9,
            "message_counts": {
                topic: self.counts[topic]
                for topic, _ in TOPICS
            },
            "qos": {
                "reliability": "best_effort",
                "durability": "volatile",
                "history": "keep_last",
                "depth": 100,
            },
        }

        (self.output_dir / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2)
            + "\n",
            encoding="utf-8",
        )


def main():
    parser = argparse.ArgumentParser(
        description=__doc__
    )
    parser.add_argument(
        "--output",
        type=Path,
        required=True,
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=60.0,
    )
    args, ros_args = parser.parse_known_args()

    if not 0.0 < args.duration < float("inf"):
        parser.error("--duration 必须为正的有限数")

    # 不覆盖之前的数据。
    args.output.mkdir(parents=True, exist_ok=False)

    rclpy.init(args=ros_args)
    node = StateRecorder(args.output)
    completed = False
    error = None

    try:
        deadline = time.monotonic() + args.duration

        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                completed = True
                break

            rclpy.spin_once(
                node,
                timeout_sec=min(0.1, remaining),
            )

    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        error = repr(exc)
        raise
    finally:
        node.finish(completed, error)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

        print(f"数据已保存：{args.output.resolve()}")


if __name__ == "__main__":
    main()