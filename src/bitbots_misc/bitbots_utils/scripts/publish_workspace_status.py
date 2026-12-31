#!/usr/bin/env python3
import json

import rclpy
from bitbots_tts.speak import speak
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from bitbots_msgs.msg import TTS


def load_workspace_status(path: str) -> tuple[str, str]:
    """
    Reads and validates the workspace status file, which is written by the deploy tool.

    :param path: Path to the workspace status file.
    :return: The raw content of the file and the friendly name of the workspace version.
    :raises OSError: If the file cannot be read.
    :raises ValueError: If the content is not a valid workspace status.
    """
    with open(path, encoding="utf-8") as f:
        content = f.read()
    parsed = json.loads(content)
    try:
        name = parsed["__WORKSPACE__"]["name"]
    except (KeyError, TypeError) as e:
        raise ValueError("missing entry '__WORKSPACE__.name'") from e
    if not isinstance(name, str) or not name.strip():
        raise ValueError("entry '__WORKSPACE__.name' is not a non-empty string")
    return content, name


class WorkspaceStatusPublisher(Node):
    def __init__(self):
        super().__init__("WorkspaceStatusPublisher")

        # Declare and get parameters
        self.declare_parameter("workspace_status_path", rclpy.Parameter.Type.STRING)
        self.declare_parameter("publish_topic", "/workspace_status")
        self.workspace_status_path: str = self.get_parameter("workspace_status_path").value
        self.publish_topic: str = self.get_parameter("publish_topic").value

    def publish_status(self) -> bool:
        """
        Publishes and speaks the workspace status.

        :return: False if there is no valid workspace status to publish.
        """
        # Read workspace status file
        self.get_logger().debug(f"Reading workspace status from '{self.workspace_status_path}'...")
        try:
            workspace_status, workspace_name = load_workspace_status(self.workspace_status_path)
        except FileNotFoundError:
            self.get_logger().error(
                f"The workspace status file '{self.workspace_status_path}' does not exist. "
                "It is created by the deploy tool. The workspace status will not be published."
            )
            return False
        except (OSError, ValueError) as e:
            self.get_logger().error(
                f"The workspace status file '{self.workspace_status_path}' is not usable: {e}. "
                "The workspace status will not be published."
            )
            return False

        # Create publisher
        self.get_logger().debug(f"Creating publisher at '{self.publish_topic}'...")
        self.pub = self.create_publisher(
            String, self.publish_topic, qos_profile=QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.get_logger().info("Creating speak publisher...")
        self.speak_pub = self.create_publisher(TTS, "/speak", 1)

        # Publish workspace status
        self.get_logger().debug("Publishing workspace status...")
        self.pub.publish(String(data=workspace_status))
        self.get_logger().info("Published workspace status.")

        # Speak workspace status
        self.get_logger().debug("Speaking workspace status...")
        speak(f"Using software version: ~ {workspace_name}!", self.speak_pub, 30)
        self.get_logger().info("Spoke workspace status.")
        return True


def main(args=None):
    rclpy.init(args=args)
    node = WorkspaceStatusPublisher()
    try:
        if node.publish_status():
            # Keep the publisher alive for later rosbag recording
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
