import os
import argparse
import math
import statistics
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

PROBE_FRAME_PREFIX = "image_jitter_probe:"

def percentile(values, percent):
    if not values:
        return None
    ordered = sorted(values)
    position = (len(ordered) - 1) * percent / 100.0
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight

def metric(values):
    if not values:
        return "n/a"
    return (
        f"mean={statistics.fmean(values):.3f} "
        f"p50={percentile(values, 50):.3f} "
        f"p95={percentile(values, 95):.3f} "
        f"max={max(values):.3f}"
    )

def make_qos(depth, reliability):
    reliability_policy = (
        ReliabilityPolicy.RELIABLE
        if reliability == "reliable"
        else ReliabilityPolicy.BEST_EFFORT
    )
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=reliability_policy,
        durability=DurabilityPolicy.VOLATILE,
    )

class SampleWindow:
    def __init__(self):
        self.lock = threading.Lock()
        self.publish_times_ns = []
        self.arrival_times_ns = []
        self.source_times_ns = []
        self.sequences = []
        self.latencies_ms = []
        self.callback_ms = []

    def add_publish(self, timestamp_ns):
        with self.lock:
            self.publish_times_ns.append(timestamp_ns)

    def add_receive(
        self, arrival_ns, source_ns, sequence, latency_ms, callback_ms
    ):
        with self.lock:
            self.arrival_times_ns.append(arrival_ns)
            self.source_times_ns.append(source_ns)
            self.sequences.append(sequence)
            self.latencies_ms.append(latency_ms)
            self.callback_ms.append(callback_ms)

    def take_publish_times(self):
        with self.lock:
            values = self.publish_times_ns
            self.publish_times_ns = []
        return values

    def take_receive(self):
        with self.lock:
            values = (
                self.arrival_times_ns,
                self.source_times_ns,
                self.sequences,
                self.latencies_ms,
                self.callback_ms,
            )
            self.arrival_times_ns = []
            self.source_times_ns = []
            self.sequences = []
            self.latencies_ms = []
            self.callback_ms = []
        return values

def intervals_ms(timestamps_ns):
    return [
        (current - previous) / 1_000_000.0
        for previous, current in zip(timestamps_ns, timestamps_ns[1:])
    ]

def report_publish(node, label, samples):
    publish_times = samples.take_publish_times()
    intervals = intervals_ms(publish_times)
    if not intervals:
        return
    hz = 1000.0 / statistics.fmean(intervals)
    node.get_logger().info(
        f"{label} samples={len(publish_times)} hz={hz:.2f} "
        f"interval_ms[{metric(intervals)}]"
    )

class ProbePublisher(Node):
    def __init__(self, args, qos, samples):
        super().__init__("image_jitter_probe_pub", namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.args = args
        self.samples = samples
        self.publisher = self.create_publisher(Image, args.topic, qos)
        self.message = Image()
        self.message.height = args.height
        self.message.width = args.width
        self.message.encoding = "bgr8"
        self.message.is_bigendian = 0
        self.message.step = args.width * 3
        self.message.data = bytes(self.message.step * args.height)
        self.running = True
        self.sequence = 0
        self.thread = threading.Thread(target=self._publish_loop, daemon=True)
        self.thread.start()
        self.create_timer(args.window, self._report)
        self.get_logger().info(
            f"controlled publisher: {args.topic}, {args.width}x{args.height}, "
            f"{args.fps:.1f} Hz, payload={len(self.message.data)} bytes"
        )

    def _publish_loop(self):
        period_ns = max(1, int(1_000_000_000 / self.args.fps))
        deadline_ns = time.perf_counter_ns() + period_ns
        while self.running and rclpy.ok():
            remaining_ns = deadline_ns - time.perf_counter_ns()
            if remaining_ns > 0:
                time.sleep(remaining_ns / 1_000_000_000.0)

            publish_ns = time.perf_counter_ns()
            self.sequence += 1
            self.message.header.stamp = self.get_clock().now().to_msg()
            self.message.header.frame_id = f"{PROBE_FRAME_PREFIX}{self.sequence}"
            self.samples.add_publish(publish_ns)
            self.publisher.publish(self.message)

            deadline_ns += period_ns
            now_ns = time.perf_counter_ns()
            if now_ns - deadline_ns >= period_ns:
                deadline_ns = now_ns + period_ns

    def _report(self):
        report_publish(self, "PUB", self.samples)

    def stop(self):
        self.running = False
        self.thread.join(timeout=2.0)

class ProbeSubscriber(Node):
    def __init__(self, args, qos, samples):
        super().__init__("image_jitter_probe_sub", namespace=os.environ.get('ROS_NAMESPACE', ''))
        self.args = args
        self.samples = samples
        message_type = CompressedImage if args.topic.endswith("/compressed") else Image
        self.subscription = self.create_subscription(
            message_type, args.topic, self._on_image, qos
        )
        self.create_timer(args.window, self._report)
        self.get_logger().info(
            f"timing subscriber: {args.topic}, report window={args.window:.1f}s"
        )

    def _on_image(self, message):
        callback_start_ns = time.perf_counter_ns()
        wall_arrival_ns = time.time_ns()
        stamp = message.header.stamp
        source_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        sequence = None
        if message.header.frame_id.startswith(PROBE_FRAME_PREFIX):
            try:
                sequence = int(message.header.frame_id[len(PROBE_FRAME_PREFIX):])
            except ValueError:
                sequence = None

        latency_ms = None
        if source_ns > 0:
            latency_ms = (wall_arrival_ns - source_ns) / 1_000_000.0

        if self.args.log_every_frame:
            self.get_logger().info(
                f"frame arrival, bytes={len(message.data)}, seq={sequence}"
            )
        if self.args.callback_work_ms > 0:
            time.sleep(self.args.callback_work_ms / 1000.0)

        callback_ms = (time.perf_counter_ns() - callback_start_ns) / 1_000_000.0
        self.samples.add_receive(
            callback_start_ns,
            source_ns if source_ns > 0 else None,
            sequence,
            latency_ms,
            callback_ms,
        )

    def _report(self):
        arrivals, sources, sequences, latencies, callbacks = self.samples.take_receive()
        arrival_intervals = intervals_ms(arrivals)
        source_intervals = intervals_ms([value for value in sources if value is not None])
        valid_latencies = [value for value in latencies if value is not None]
        valid_sequences = [value for value in sequences if value is not None]
        lost = 0
        out_of_order = 0
        for previous, current in zip(valid_sequences, valid_sequences[1:]):
            if current > previous + 1:
                lost += current - previous - 1
            elif current <= previous:
                out_of_order += 1

        if not arrivals:
            self.get_logger().warn("SUB no messages in this window")
            return

        hz = 1000.0 / statistics.fmean(arrival_intervals) if arrival_intervals else 0.0
        self.get_logger().info(
            f"SUB samples={len(arrivals)} hz={hz:.2f} lost={lost} "
            f"out_of_order={out_of_order} "
            f"arrival_ms[{metric(arrival_intervals)}] "
            f"source_ms[{metric(source_intervals)}] "
            f"latency_ms[{metric(valid_latencies)}] "
            f"callback_ms[{metric(callbacks)}]"
        )

class InstrumentedPublisher:
    def __init__(self, delegate, node, samples):
        self.delegate = delegate
        self.node = node
        self.samples = samples
        self.sequence = 0

    def publish(self, message):
        self.sequence += 1
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.frame_id = f"{PROBE_FRAME_PREFIX}{self.sequence}"
        self.samples.add_publish(time.perf_counter_ns())
        self.delegate.publish(message)

def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("pub", "sub", "both", "face"))
    parser.add_argument("--topic", default="image_jitter_probe")
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--depth", type=int, default=5)
    parser.add_argument(
        "--reliability", choices=("best_effort", "reliable"), default="best_effort"
    )
    parser.add_argument("--window", type=float, default=5.0)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--log-every-frame", action="store_true")
    parser.add_argument("--callback-work-ms", type=float, default=0.0)
    return parser.parse_args(rclpy.utilities.remove_ros_args()[1:])

def run_face_mode(args, qos):
    from example.face_track.face_track_node import FaceTrackNode

    input_args = argparse.Namespace(**vars(args))
    input_args.topic = "usb_cam/image_raw"
    output_args = argparse.Namespace(**vars(args))
    output_args.topic = "image_result/compressed"

    input_samples = SampleWindow()
    face_publish_samples = SampleWindow()
    output_samples = SampleWindow()
    executor = SingleThreadedExecutor()
    input_node = ProbePublisher(input_args, qos, input_samples)
    face_node = FaceTrackNode()
    face_node.enable_display = False
    output_node = ProbeSubscriber(output_args, qos, output_samples)

    face_node.result_pub = InstrumentedPublisher(
        face_node.result_pub, face_node, face_publish_samples
    )
    face_node.create_timer(
        args.window,
        lambda: report_publish(face_node, "FACE_PUB", face_publish_samples),
    )
    with face_node.lock:
        face_node.is_running = True

    executor.add_node(input_node)
    executor.add_node(face_node)
    executor.add_node(output_node)
    deadline = time.monotonic() + args.duration if args.duration > 0 else None

    try:
        while rclpy.ok() and (deadline is None or time.monotonic() < deadline):
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        input_node.stop()
        face_node.running = False
        face_node.set_exit_pose = lambda: None
        time.sleep(0.1)

        output_node._report()
        report_publish(face_node, "FACE_PUB", face_publish_samples)
        input_node._report()

        for node in (output_node, face_node, input_node):
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()

def main():
    args = parse_args()
    if args.fps <= 0 or args.width <= 0 or args.height <= 0 or args.depth <= 0:
        raise SystemExit("fps, width, height and depth must be positive")

    rclpy.init()
    qos = make_qos(args.depth, args.reliability)
    if args.mode == "face":
        try:
            run_face_mode(args, qos)
        finally:
            rclpy.shutdown()
        return

    samples = SampleWindow()
    executor = SingleThreadedExecutor()
    publisher_node = None
    subscriber_node = None

    try:
        if args.mode in ("pub", "both"):
            publisher_node = ProbePublisher(args, qos, samples)
            executor.add_node(publisher_node)
        if args.mode in ("sub", "both"):
            subscriber_node = ProbeSubscriber(args, qos, samples)
            executor.add_node(subscriber_node)

        deadline = time.monotonic() + args.duration if args.duration > 0 else None
        while rclpy.ok() and (deadline is None or time.monotonic() < deadline):
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if publisher_node is not None:
            publisher_node.stop()
        if subscriber_node is not None:
            subscriber_node._report()
            executor.remove_node(subscriber_node)
            subscriber_node.destroy_node()
        if publisher_node is not None:
            publisher_node._report()
            executor.remove_node(publisher_node)
            publisher_node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
