"""Webcam palm open/closed detection, published on /hand_state.

States: 'open' (>=3 fingers extended), 'closed' (fist), 'none' (no hand in frame).
Ambiguous poses keep the current state so the output never chatters.
"""
import sys

import cv2
import mediapipe as mp
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

FINGER_TIP_IDS = [8, 12, 16, 20]
FINGER_PIP_IDS = [6, 10, 14, 18]
EXTENDED_MARGIN = 0.02   # normalized image units; tip must be clearly above the pip joint
OPEN_MIN_EXTENDED = 3
STABLE_FRAMES = 5        # frames a new state must persist before it is published
FRAME_RATE_HZ = 30.0
REPUBLISH_PERIOD_S = 1.0


class GestureNode(Node):

    def __init__(self):
        super().__init__('gesture_node')
        self.declare_parameter('camera_index', 0)
        self.declare_parameter('show_preview', True)
        camera_index = int(self.get_parameter('camera_index').value)
        self.show_preview = bool(self.get_parameter('show_preview').value)

        self.capture = cv2.VideoCapture(camera_index)
        if not self.capture.isOpened() and sys.platform == 'win32':
            # The default backend sometimes fails on Windows; DirectShow is reliable.
            self.capture = cv2.VideoCapture(camera_index, cv2.CAP_DSHOW)
        if not self.capture.isOpened():
            raise RuntimeError(
                f'cannot open camera {camera_index} — check camera permission '
                '(macOS: terminal/VS Code; Windows: Settings > Privacy > Camera)')

        self.hands = mp.solutions.hands.Hands(
            max_num_hands=1,
            model_complexity=0,
            min_detection_confidence=0.6,
            min_tracking_confidence=0.5)
        self.drawer = mp.solutions.drawing_utils

        self.publisher = self.create_publisher(String, 'hand_state', 10)
        self.state = 'none'
        self.candidate = 'none'
        self.candidate_frames = 0
        self.frame_timer = self.create_timer(1.0 / FRAME_RATE_HZ, self.on_frame)
        self.republish_timer = self.create_timer(REPUBLISH_PERIOD_S, self.republish)
        self.get_logger().info('watching the webcam — show an open palm or a fist')

    def classify(self, landmarks):
        extended = 0
        for tip_id, pip_id in zip(FINGER_TIP_IDS, FINGER_PIP_IDS):
            tip = landmarks.landmark[tip_id]
            pip = landmarks.landmark[pip_id]
            if tip.y < pip.y - EXTENDED_MARGIN:
                extended += 1
        if extended >= OPEN_MIN_EXTENDED:
            return 'open'
        if extended == 0:
            return 'closed'
        return None  # ambiguous

    def on_frame(self):
        ok, frame = self.capture.read()
        if not ok:
            self.get_logger().warning('camera frame grab failed', throttle_duration_sec=5.0)
            return
        frame = cv2.flip(frame, 1)
        results = self.hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))

        if results.multi_hand_landmarks:
            hand = results.multi_hand_landmarks[0]
            observed = self.classify(hand) or self.state  # ambiguous -> hold current
            if self.show_preview:
                self.drawer.draw_landmarks(
                    frame, hand, mp.solutions.hands.HAND_CONNECTIONS)
        else:
            observed = 'none'

        self.debounce(observed)

        if self.show_preview:
            cv2.putText(frame, f'state: {self.state}', (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
            cv2.imshow('hand gesture', frame)
            cv2.waitKey(1)

    def debounce(self, observed):
        if observed == self.candidate:
            self.candidate_frames += 1
        else:
            self.candidate = observed
            self.candidate_frames = 1
        if self.candidate_frames >= STABLE_FRAMES and self.candidate != self.state:
            self.state = self.candidate
            self.publish_state()
            self.get_logger().info(f'hand state -> {self.state}')

    def republish(self):
        self.publish_state()

    def publish_state(self):
        message = String()
        message.data = self.state
        self.publisher.publish(message)

    def destroy_node(self):
        self.capture.release()
        self.hands.close()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = GestureNode()
    except RuntimeError as error:
        print(f'gesture_node failed to start: {error}')
        rclpy.shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
