import argparse
import json
import signal
import sys
import time
from pathlib import Path

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
except ImportError:
    rclpy = None
    Twist = None
    Node = object

def make_twist(payload: dict) -> Twist:
    msg = Twist()
    linear = payload.get("linear", {})
    angular = payload.get("angular", {})
    msg.linear.x = float(linear.get("x", 0.0))
    msg.linear.y = float(linear.get("y", 0.0))
    msg.linear.z = float(linear.get("z", 0.0))
    msg.angular.x = float(angular.get("x", 0.0))
    msg.angular.y = float(angular.get("y", 0.0))
    msg.angular.z = float(angular.get("z", 0.0))
    return msg

def load_records(path: Path) -> list[tuple[float, Twist]]:
    records = []
    with path.open("r", encoding="utf-8") as file_obj:
        for line_number, line in enumerate(file_obj, start=1):
            line = line.strip()
            if not line:
                continue
            record = json.loads(line)
            elapsed = record.get("elapsed_from_goal_sec")
            if elapsed is None:
                continue
            try:
                records.append((float(elapsed), make_twist(record["message"])))
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"bad record at {path}:{line_number}: {exc}") from exc
    records.sort(key=lambda item: item[0])
    return records

class CmdVelReplayer(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("nav_cmd_vel_replayer")
        self.args = args
        self.publisher = self.create_publisher(Twist, args.publish_topic, 10)
        self.stop_requested = False

    def request_stop(self) -> None:
        self.stop_requested = True

    def publish_stop(self) -> None:
        self.publisher.publish(Twist())

    def replay_once(self, records: list[tuple[float, Twist]]) -> None:
        last_elapsed = records[0][0]
        for elapsed, msg in records:
            if self.stop_requested or not rclpy.ok():
                break
            delay = max(0.0, (elapsed - last_elapsed) / self.args.speed)
            if delay:
                time.sleep(delay)
            self.publisher.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.0)
            last_elapsed = elapsed

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Replay recorded controller_cmd_vel.jsonl as geometry_msgs/Twist."
    )
    parser.add_argument("log_file", help="Path to controller_cmd_vel.jsonl")
    parser.add_argument(
        "--publish-topic",
        default="/sim_cmd_vel",
        help="Default is /sim_cmd_vel. Use /controller/cmd_vel only when it is safe.",
    )
    parser.add_argument("--speed", type=float, default=1.0, help="Replay speed multiplier")
    parser.add_argument("--loop", action="store_true", help="Replay repeatedly until Ctrl-C")
    parser.add_argument("--no-stop", action="store_true", help="Do not publish zero Twist at the end")
    return parser.parse_args()

def main() -> int:
    args = parse_args()
    if args.speed <= 0:
        print("--speed must be greater than 0", file=sys.stderr)
        return 2
    if rclpy is None:
        print(
            "ROS 2 Python packages are not available. Source your ROS 2 environment first.",
            file=sys.stderr,
        )
        return 1

    records = load_records(Path(args.log_file).expanduser())
    if not records:
        print(f"No replayable Twist records found in {args.log_file}", file=sys.stderr)
        return 1

    rclpy.init()
    node = CmdVelReplayer(args)

    def handle_signal(_signum, _frame):
        node.request_stop()

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    try:
        print(
            f"Replaying {len(records)} Twist records to {args.publish_topic} "
            f"at {args.speed:g}x speed.",
            flush=True,
        )
        while rclpy.ok() and not node.stop_requested:
            node.replay_once(records)
            if not args.loop:
                break
    finally:
        if not args.no_stop:
            node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()

    return 0

if __name__ == "__main__":
    sys.exit(main())
