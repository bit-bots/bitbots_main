import subprocess
import sys
from unittest.mock import Mock

from bitbots_tts.speak import speak
from rclpy.publisher import Publisher


def test_import_does_not_require_audio():
    # Use a fresh interpreter, as other tests might have imported soundcard already
    code = "import sys; import bitbots_tts.speak; sys.exit('soundcard' in sys.modules)"
    subprocess.run([sys.executable, "-c", code], check=True)


def test_speak_publishes_message():
    publisher = Mock(spec=Publisher)
    speak("Hello", publisher, priority=30)
    msg = publisher.publish.call_args.args[0]
    assert msg.text == "Hello"
    assert msg.priority == 30


def test_speak_inactive():
    publisher = Mock(spec=Publisher)
    speak("Hello", publisher, speaking_active=False)
    publisher.publish.assert_not_called()
