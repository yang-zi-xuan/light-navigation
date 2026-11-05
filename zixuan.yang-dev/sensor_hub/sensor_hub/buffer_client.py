"""Small command-line client for the generic buffer service."""
from __future__ import annotations

import argparse
import json

import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message
from sensor_hub_msgs.srv import GetBuffer


class BufferClient(Node):
    def __init__(self):
        super().__init__("sensor_hub_buffer_client")
        self.client = self.create_client(GetBuffer, "/sensors/buffer/get")

    def request(self, args):
        if not self.client.wait_for_service(timeout_sec=args.timeout):
            raise RuntimeError("/sensors/buffer/get service is unavailable")
        request = GetBuffer.Request()
        request.stream_name = args.stream
        request.query = args.query
        request.count = args.count
        if args.start is not None:
            request.has_start_timestamp = True
            request.start_timestamp_ns = args.start
        if args.end is not None:
            request.has_end_timestamp = True
            request.end_timestamp_ns = args.end
        if args.target is not None:
            request.has_target_timestamp = True
            request.target_timestamp_ns = args.target
        if args.max_age is not None:
            request.has_max_age = True
            request.max_age_seconds = args.max_age
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=args.timeout)
        if not future.done():
            raise RuntimeError("buffer request timed out")
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(response.error if response else "buffer request failed")
        result = [{
            "stream_name": sample.stream_name,
            "source_topic": sample.source_topic,
            "message_type": sample.message_type,
            "time_source": sample.time_source,
            "sensor_timestamp_valid": sample.sensor_timestamp_valid,
            "sensor_timestamp_ns": sample.sensor_timestamp_ns,
            "receive_timestamp_ns": sample.receive_timestamp_ns,
            "sequence": sample.sequence,
            "valid": sample.valid,
            "age_seconds": sample.age_seconds,
            "serialized_size": len(sample.serialized_data),
        } for sample in response.samples]
        if args.decode:
            for item, sample in zip(result, response.samples):
                message_class = get_message(sample.message_type)
                item["data"] = message_to_ordereddict(
                    deserialize_message(bytes(sample.serialized_data), message_class)
                )
        return result


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("stream")
    parser.add_argument("--query", choices=("latest", "last_n", "range", "nearest"), default="latest")
    parser.add_argument("--count", type=int, default=1)
    parser.add_argument("--start", type=int)
    parser.add_argument("--end", type=int)
    parser.add_argument("--target", type=int)
    parser.add_argument("--max-age", type=float)
    parser.add_argument("--decode", action="store_true", help="在本进程中反序列化标准 ROS 消息（默认只输出元数据）")
    parser.add_argument("--timeout", type=float, default=3.0)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = BufferClient()
    try:
        print(json.dumps(node.request(parsed), ensure_ascii=False, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()
