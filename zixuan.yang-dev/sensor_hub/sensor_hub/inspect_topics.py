"""Print live ROS topic names and types."""
import rclpy
from rclpy.node import Node


def main(args=None):
    rclpy.init(args=args)
    node = Node("sensor_hub_topic_inspector")
    try:
        for name, types in sorted(node.get_topic_names_and_types()):
            print("{}\t{}".format(name, ",".join(types)))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
