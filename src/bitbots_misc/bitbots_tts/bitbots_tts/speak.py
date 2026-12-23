from rclpy.publisher import Publisher

from bitbots_msgs.msg import TTS


def speak(text: str, publisher: Publisher, priority: int = 20, speaking_active: bool = True) -> None:
    """Utility method which can be used by other classes to easily publish a message."""
    if speaking_active:
        msg = TTS()
        msg.priority = priority
        msg.text = text
        publisher.publish(msg)
