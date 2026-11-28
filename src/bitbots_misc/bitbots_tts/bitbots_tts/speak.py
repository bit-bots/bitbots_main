"""Helper to request speech output from nodes of the core stack (``bitbots_core``)."""

from typing import Any

from bitbots_core.msgs.bitbots_msgs import TTS


def speak(text: str, publisher: Any, priority: int = 20, speaking_active: bool = True) -> None:
    """Utility method which can be used by other classes to easily publish a message."""
    if speaking_active:
        msg = TTS()
        msg.priority = priority
        msg.text = text
        publisher.publish(msg)
