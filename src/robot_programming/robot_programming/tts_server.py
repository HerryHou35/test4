"""
TTS Service Server — wraps pyttsx3 as a ROS 2 Service.

Service: /robot_speak  (robot_programming/srv/Speak)
  Request  — string text   : words to speak
  Response — bool success  : True if speech was queued
             string message: status or error detail

The service response returns immediately after spawning a daemon thread
for the actual pyttsx3 speech.  A global lock serialises concurrent speech
requests so two calls never overlap through the speakers.
"""

import threading

import rclpy
from rclpy.node import Node
from robot_programming_interfaces.srv import Speak
import pyttsx3

# Prevent overlapping speech across concurrent service calls
_tts_lock = threading.Lock()


class TtsServer(Node):
    def __init__(self):
        super().__init__('tts_server')

        self.srv = self.create_service(
            Speak, '/robot_speak', self._handle_speak
        )

        self.get_logger().info(
            'TTS Server ready — /robot_speak service available.'
        )

    # ------------------------------------------------------------------
    # Service callback
    # ------------------------------------------------------------------
    def _handle_speak(self, request, response):
        text = request.text.strip()
        if not text:
            response.success = False
            response.message = 'Empty text — nothing to speak.'
            return response

        self.get_logger().info(f'TTS request: "{text}"')

        # Offload pyttsx3 to a daemon thread so the service returns instantly
        thread = threading.Thread(
            target=self._speak_worker,
            args=(text,),
            daemon=True,
        )
        thread.start()

        response.success = True
        response.message = f'Queued: "{text}"'
        return response

    # ------------------------------------------------------------------
    # Worker: runs pyttsx3 on a background thread
    # ------------------------------------------------------------------
    def _speak_worker(self, text):
        with _tts_lock:
            try:
                engine = pyttsx3.init()
                voices = engine.getProperty('voices')
                for voice in voices:
                    if "EN" in voice.id.upper() or "ENGLISH" in voice.id.upper():
                        engine.setProperty('voice', voice.id)
                        break
                engine.setProperty('rate', 150)
                engine.say(text)
                engine.runAndWait()
                del engine
            except Exception as e:
                self.get_logger().error(f'TTS engine error: {e}')


# ------------------------------------------------------------------
# Entry point
# ------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = TtsServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
