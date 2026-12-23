import argparse
import json
import os
import signal
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from ros_robot_controller_msgs.msg import MotorsState
    from rosidl_runtime_py.convert import message_to_ordereddict
    from tf2_ros import Buffer, TransformException, TransformListener
except ImportError:
    rclpy = None
    PoseStamped = PoseWithCovarianceStamped = Twist = Odometry = MotorsState = None
    LaserScan = None
    Node = object
    Buffer = TransformException = TransformListener = None

    def message_to_ordereddict(_msg):
        raise RuntimeError("ROS 2 Python packages are not available")

def normalize(value: Any) -> Any:
    if isinstance(value, dict):
        return {key: normalize(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [normalize(item) for item in value]
    return value

def utc_now() -> str:
    return datetime.now().astimezone().isoformat(timespec="milliseconds")

def safe_name(value: str) -> str:
    return value.strip("/").replace("/", "_") or "root"

def parse_tf_pair(value: str) -> tuple[str, str]:
    if ":" not in value:
        raise argparse.ArgumentTypeError("TF pairs must use SOURCE:TARGET, for example map:odom")
    source_frame, target_frame = value.split(":", 1)
    source_frame = source_frame.strip()
    target_frame = target_frame.strip()
    if not source_frame or not target_frame:
        raise argparse.ArgumentTypeError("TF pair source and target frames must be non-empty")
    return source_frame, target_frame

class NavDebugCollector(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("nav_debug_collector")
        self.args = args
        self.run_dir = self.make_run_dir(Path(args.log_dir).expanduser())
        self.files = {}
        self.collecting = False
        self.goal_monotonic = None
        self.topic_subscriptions = []
        self.stop_requested = False
        self.message_counts = {}
        self.tf_files = {}
        self.tf_timer = None
        self.tf_pairs = self.build_tf_pairs()

        self.goal_file = self.open_log("goal_pose")
        self.cmd_vel_nav_file = self.open_log("cmd_vel_nav")
        self.controller_file = self.open_log("controller_cmd_vel")
        self.set_motor_file = self.open_log("ros_robot_controller_set_motor")
        self.odom_file = self.open_log("odom")
        self.odom_raw_file = self.open_log("odom_raw_twist")
        self.odom_rf2o_file = self.open_log("odom_rf2o")
        self.scan_raw_header_file = self.open_log("scan_raw_header")
        self.amcl_pose_file = self.open_log("amcl_pose")
        self.timeline_file = self.open_log("timeline")
        self.meta_file = self.open_text_log("topic_info")
        self.init_tf_logs()
        self.write_meta()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.goal_subscription = self.create_subscription(
            PoseStamped,
            args.goal_topic,
            self.goal_callback,
            10,
        )
        self.init_topic_subscriptions()

        print(f"Waiting for one message on {args.goal_topic} ...", flush=True)
        print(f"Logs will be written to: {self.run_dir}", flush=True)
        print("Debug topic subscriptions are ready. Collection is paused until goal arrives.", flush=True)

    def make_run_dir(self, log_root: Path) -> Path:
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        run_dir = log_root / f"nav_debug_{timestamp}"
        run_dir.mkdir(parents=True, exist_ok=False)
        return run_dir

    def open_log(self, name: str):
        path = self.run_dir / f"{name}.jsonl"
        file_obj = path.open("a", encoding="utf-8", buffering=1)
        self.files[name] = file_obj
        return file_obj

    def open_text_log(self, name: str):
        path = self.run_dir / f"{name}.txt"
        file_obj = path.open("a", encoding="utf-8", buffering=1)
        self.files[name] = file_obj
        return file_obj

    def write_meta(self) -> None:
        self.meta_file.write(f"started_at: {utc_now()}\n")
        self.meta_file.write(f"goal_topic: {self.args.goal_topic}\n")
        self.meta_file.write(f"cmd_vel_nav_topic: {self.args.cmd_vel_nav_topic}\n")
        self.meta_file.write(f"cmd_vel_topic: {self.args.cmd_vel_topic}\n")
        self.meta_file.write(f"set_motor_topic: {self.args.set_motor_topic}\n")
        self.meta_file.write(f"odom_topic: {self.args.odom_topic}\n")
        self.meta_file.write(f"odom_raw_topic: {self.args.odom_raw_topic}\n")
        self.meta_file.write(f"odom_rf2o_topic: {self.args.odom_rf2o_topic}\n")
        self.meta_file.write(f"scan_raw_topic: {self.args.scan_raw_topic}\n")
        self.meta_file.write(f"amcl_pose_topic: {self.args.amcl_pose_topic}\n")
        self.meta_file.write(f"tf_source_frame: {self.args.tf_source_frame}\n")
        self.meta_file.write(f"tf_target_frames: {', '.join(self.args.tf_target_frames)}\n")
        self.meta_file.write(
            "extra_tf_pairs: "
            + ", ".join(f"{source}->{target}" for source, target in self.args.extra_tf_pairs)
            + "\n"
        )
        self.meta_file.write(f"tf_sample_rate: {self.args.tf_sample_rate}\n")
        self.meta_file.write(f"duration: {self.args.duration}\n\n")

    def build_tf_pairs(self) -> list[tuple[str, str]]:
        pairs = [(self.args.tf_source_frame, target_frame) for target_frame in self.args.tf_target_frames]
        pairs.extend(self.args.extra_tf_pairs)
        unique_pairs = []
        seen = set()
        for source_frame, target_frame in pairs:
            key = (source_frame, target_frame)
            if key not in seen:
                seen.add(key)
                unique_pairs.append(key)
        return unique_pairs

    def init_tf_logs(self) -> None:
        for source_frame, target_frame in self.tf_pairs:
            source_name = safe_name(source_frame)
            target_name = safe_name(target_frame)
            self.tf_files[(source_frame, target_frame)] = self.open_log(f"tf_{source_name}_to_{target_name}")

    def elapsed_from_goal(self) -> float | None:
        if self.goal_monotonic is None:
            return None
        return round(time.monotonic() - self.goal_monotonic, 6)

    def write_payload_record(self, file_obj, topic: str, payload: Any) -> None:
        record = {
            "received_at": utc_now(),
            "elapsed_from_goal_sec": self.elapsed_from_goal(),
            "topic": topic,
            "message": normalize(payload),
        }
        file_obj.write(json.dumps(record, ensure_ascii=False) + "\n")
        if file_obj is not self.timeline_file:
            self.timeline_file.write(json.dumps(record, ensure_ascii=False) + "\n")
        self.message_counts[topic] = self.message_counts.get(topic, 0) + 1

    def write_record(self, file_obj, topic: str, msg: Any, payload: Any = None) -> None:
        if payload is None:
            payload = message_to_ordereddict(msg)
        self.write_payload_record(file_obj, topic, payload)

    def goal_callback(self, msg: PoseStamped) -> None:
        if self.collecting:
            self.write_record(self.goal_file, self.args.goal_topic, msg)
            return

        self.collecting = True
        self.goal_monotonic = time.monotonic()
        self.write_record(self.goal_file, self.args.goal_topic, msg)
        self.meta_file.write(f"{utc_now()} goal received, collection enabled\n")
        print("Goal received. Collection enabled:", flush=True)
        self.print_collection_files()
        self.start_tf_timer()

        if self.args.duration > 0:
            self.create_timer(self.args.duration, self.request_stop)
            print(f"Collecting for {self.args.duration:g} seconds...", flush=True)
        else:
            print("Collecting until Ctrl-C...", flush=True)

    def init_topic_subscriptions(self) -> None:
        self.topic_subscriptions.extend(
            [
                self.create_subscription(
                    Twist,
                    self.args.cmd_vel_nav_topic,
                    self.cmd_vel_nav_callback,
                    100,
                ),
                self.create_subscription(
                    Twist,
                    self.args.cmd_vel_topic,
                    self.cmd_vel_callback,
                    100,
                ),
                self.create_subscription(
                    MotorsState,
                    self.args.set_motor_topic,
                    self.set_motor_callback,
                    100,
                ),
                self.create_subscription(
                    Odometry,
                    self.args.odom_topic,
                    self.odom_callback,
                    100,
                ),
                self.create_subscription(
                    Odometry,
                    self.args.odom_raw_topic,
                    self.odom_raw_callback,
                    100,
                ),
                self.create_subscription(
                    Odometry,
                    self.args.odom_rf2o_topic,
                    self.odom_rf2o_callback,
                    100,
                ),
                self.create_subscription(
                    LaserScan,
                    self.args.scan_raw_topic,
                    self.scan_raw_callback,
                    100,
                ),
                self.create_subscription(
                    PoseWithCovarianceStamped,
                    self.args.amcl_pose_topic,
                    self.amcl_pose_callback,
                    100,
                ),
            ]
        )

        for topic, path in [
            (self.args.cmd_vel_nav_topic, self.run_dir / "cmd_vel_nav.jsonl"),
            (self.args.cmd_vel_topic, self.run_dir / "controller_cmd_vel.jsonl"),
            (self.args.set_motor_topic, self.run_dir / "ros_robot_controller_set_motor.jsonl"),
            (self.args.odom_topic, self.run_dir / "odom.jsonl"),
            (self.args.odom_raw_topic, self.run_dir / "odom_raw_twist.jsonl"),
            (self.args.odom_rf2o_topic, self.run_dir / "odom_rf2o.jsonl"),
            (self.args.scan_raw_topic, self.run_dir / "scan_raw_header.jsonl"),
            (self.args.amcl_pose_topic, self.run_dir / "amcl_pose.jsonl"),
        ]:
            self.meta_file.write(f"{utc_now()} subscribed {topic} -> {path}\n")

    def cmd_vel_nav_callback(self, msg: Twist) -> None:
        if not self.collecting:
            return
        self.write_record(self.cmd_vel_nav_file, self.args.cmd_vel_nav_topic, msg)

    def cmd_vel_callback(self, msg: Twist) -> None:
        if not self.collecting:
            return
        self.write_record(self.controller_file, self.args.cmd_vel_topic, msg)

    def set_motor_callback(self, msg: MotorsState) -> None:
        if not self.collecting:
            return
        self.write_record(self.set_motor_file, self.args.set_motor_topic, msg)

    def odom_callback(self, msg: Odometry) -> None:
        if not self.collecting:
            return
        self.write_record(
            self.odom_file,
            self.args.odom_topic,
            msg,
            message_to_ordereddict(msg.twist.twist),
        )

    def odom_raw_callback(self, msg: Odometry) -> None:
        if not self.collecting:
            return
        self.write_record(
            self.odom_raw_file,
            self.args.odom_raw_topic,
            msg,
            message_to_ordereddict(msg.twist.twist),
        )

    def odom_rf2o_callback(self, msg: Odometry) -> None:
        if not self.collecting:
            return
        self.write_record(self.odom_rf2o_file, self.args.odom_rf2o_topic, msg)

    def scan_raw_callback(self, msg: LaserScan) -> None:
        if not self.collecting:
            return
        payload = {
            "header": message_to_ordereddict(msg.header),
            "angle_min": msg.angle_min,
            "angle_max": msg.angle_max,
            "angle_increment": msg.angle_increment,
            "range_min": msg.range_min,
            "range_max": msg.range_max,
            "ranges_count": len(msg.ranges),
        }
        self.write_payload_record(self.scan_raw_header_file, self.args.scan_raw_topic, payload)

    def amcl_pose_callback(self, msg: PoseWithCovarianceStamped) -> None:
        if not self.collecting:
            return
        self.write_record(self.amcl_pose_file, self.args.amcl_pose_topic, msg)

    def start_tf_timer(self) -> None:
        if self.tf_timer is not None or self.args.tf_sample_rate <= 0:
            return
        self.tf_timer = self.create_timer(1.0 / self.args.tf_sample_rate, self.sample_tf)

    def sample_tf(self) -> None:
        if not self.collecting:
            return

        for source_frame, target_frame in self.tf_pairs:
            topic = f"tf:{source_frame}->{target_frame}"
            try:
                transform = self.tf_buffer.lookup_transform(
                    source_frame,
                    target_frame,
                    rclpy.time.Time(),
                )
                payload = message_to_ordereddict(transform)
                payload["status"] = "ok"
            except TransformException as exc:
                payload = {
                    "status": "error",
                    "source_frame": source_frame,
                    "target_frame": target_frame,
                    "error": str(exc),
                }
            self.write_payload_record(self.tf_files[(source_frame, target_frame)], topic, payload)

    def print_collection_files(self) -> None:
        for topic, path in [
            (self.args.cmd_vel_nav_topic, self.run_dir / "cmd_vel_nav.jsonl"),
            (self.args.cmd_vel_topic, self.run_dir / "controller_cmd_vel.jsonl"),
            (self.args.set_motor_topic, self.run_dir / "ros_robot_controller_set_motor.jsonl"),
            (self.args.odom_topic, self.run_dir / "odom.jsonl"),
            (self.args.odom_raw_topic, self.run_dir / "odom_raw_twist.jsonl"),
            (self.args.odom_rf2o_topic, self.run_dir / "odom_rf2o.jsonl"),
            (self.args.scan_raw_topic, self.run_dir / "scan_raw_header.jsonl"),
            (self.args.amcl_pose_topic, self.run_dir / "amcl_pose.jsonl"),
            ("all topics", self.run_dir / "timeline.jsonl"),
        ]:
            self.meta_file.write(f"{utc_now()} collecting {topic} -> {path}\n")
            print(f"  {topic} -> {path}", flush=True)

        for source_frame, target_frame in self.tf_pairs:
            source_name = safe_name(source_frame)
            target_name = safe_name(target_frame)
            path = self.run_dir / f"tf_{source_name}_to_{target_name}.jsonl"
            topic = f"tf:{source_frame}->{target_frame}"
            self.meta_file.write(f"{utc_now()} collecting {topic} -> {path}\n")
            print(f"  {topic} -> {path}", flush=True)

    def request_stop(self) -> None:
        self.stop_requested = True

    def close_logs(self) -> None:
        self.meta_file.write("\nmessage_counts:\n")
        for topic, count in sorted(self.message_counts.items()):
            self.meta_file.write(f"  {topic}: {count}\n")
        for file_obj in self.files.values():
            file_obj.flush()
            file_obj.close()

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Wait for a Nav2 goal and collect debug topics into JSONL logs."
    )
    parser.add_argument("--goal-topic", default="/goal_pose")
    parser.add_argument("--cmd-vel-nav-topic", default="/cmd_vel_nav")
    parser.add_argument("--cmd-vel-topic", default="/controller/cmd_vel")
    parser.add_argument("--set-motor-topic", default="/motor_cmd")
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--odom-raw-topic", default="/odom_raw")
    parser.add_argument("--odom-rf2o-topic", default="/odom_rf2o")
    parser.add_argument("--scan-raw-topic", default="/scan")
    parser.add_argument("--amcl-pose-topic", default="/amcl_pose")
    parser.add_argument("--tf-source-frame", default="base_footprint")
    parser.add_argument(
        "--tf-target-frames",
        nargs="*",
        default=["lidar_frame", "base_laser"],
        help="Frames to sample with the same order as: tf2_echo SOURCE TARGET",
    )
    parser.add_argument(
        "--tf-sample-rate",
        type=float,
        default=5.0,
        help="TF samples per second after the goal arrives. 0 disables TF sampling.",
    )
    parser.add_argument(
        "--extra-tf-pairs",
        nargs="*",
        type=parse_tf_pair,
        default=[("map", "odom"), ("odom", "base_footprint")],
        help="Extra TF pairs as SOURCE:TARGET. Defaults: map:odom odom:base_footprint",
    )
    parser.add_argument("--duration", type=float, default=0.0, help="0 means run until Ctrl-C")
    parser.add_argument(
        "--log-dir",
        default=os.path.expanduser("~/ros2_ws/nav_debug_logs"),
    )
    return parser.parse_args()

def main() -> int:
    args = parse_args()
    if rclpy is None:
        print(
            "ROS 2 Python packages are not available. "
            "Source your ROS 2 workspace first, for example: "
            "source /opt/ros/$ROS_DISTRO/setup.bash && source ~/ros2_ws/install/setup.bash",
            file=sys.stderr,
        )
        return 1

    rclpy.init()
    node = NavDebugCollector(args)

    def handle_signal(_signum, _frame):
        node.request_stop()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    try:
        while rclpy.ok() and not node.stop_requested:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        print(f"Done. Logs are in: {node.run_dir}", flush=True)
        node.close_logs()
        node.destroy_node()
        rclpy.shutdown()

    return 0

if __name__ == "__main__":
    sys.exit(main())
