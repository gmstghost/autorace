# GDK_BACKEND=x11 /usr/bin/python3 /home/jibak/turtlebot3_ws/src/autorace/autorace/intersection_debug.py
# 표지판 판독을 실시간으로 확인하는 도구. 카메라만 구독하고 아무것도 발행하지 않아 주행에 영향이 없다.
# 키: q 종료 / r 통계 초기화 / s 현재 원본 프레임 저장
import time

import rclpy                                                    # type: ignore
from rclpy.node import Node                                     # type: ignore
from rclpy.qos import qos_profile_sensor_data                   # type: ignore
from sensor_msgs.msg import CompressedImage                     # type: ignore
from cv_bridge import CvBridge                                  # type: ignore

import cv2
import numpy as np

from autorace import detector as dr
from autorace import color_params as cpr


WINDOW = 'intersection_debug'
MIN_DRAW_AREA = 100     # 이보다 작은 파란 점은 노이즈로 보고 그리지 않음

GREEN = (0, 255, 0)
YELLOW = (0, 255, 255)
RED = (0, 0, 255)
WHITE = (255, 255, 255)
CYAN = (255, 255, 0)


def put_text(img, text, pos, color=WHITE, scale=0.5):
    (w, h), baseline = cv2.getTextSize(text, cv2.FONT_HERSHEY_DUPLEX, scale, 1)
    x, y = pos
    cv2.rectangle(img, (x - 2, y - h - 2), (x + w + 2, y + baseline), (0, 0, 0), -1)
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_DUPLEX, scale, color, 1)


class IntersectionDebug(Node):
    def __init__(self):
        super().__init__('intersection_debug')
        self.declare_parameter('image_topic', '/csi_camera_1/compressed')
        self.declare_parameter('confirm_frames', 5)     # intersection 노드와 같은 값으로 맞출 것
        self.declare_parameter('min_sign_area', dr.MIN_SIGN_AREA)

        self.confirm_frames = max(1, self.get_parameter('confirm_frames').value)
        self.min_sign_area = self.get_parameter('min_sign_area').value
        image_topic = self.get_parameter('image_topic').value

        self.bridge = CvBridge()
        self.running = True
        self.fps = 0.0
        self.last_time = None
        self.frames_since_check = 0
        self.snapshot_count = 0
        self.reset_stats()

        self.create_subscription(CompressedImage, image_topic, self.image_callback, qos_profile_sensor_data)
        self.create_timer(2.0, self.check_stream)
        self.get_logger().info(f'Listening on {image_topic}  (q: quit, r: reset, s: save frame)')


    def reset_stats(self):
        self.stats = {'left': 0, 'right': 0, 'conflict': 0, 'none': 0}
        self.streak_direction = None
        self.streak = 0


    def check_stream(self):
        if self.frames_since_check == 0:
            self.get_logger().warn('No image received. Check image_topic.')
        self.frames_since_check = 0


    def image_callback(self, img):
        self.frames_since_check += 1
        self.update_fps()

        src = self.bridge.compressed_imgmsg_to_cv2(img, "bgr8")
        dst = cv2.GaussianBlur(src, (5, 5), 0)
        hsv = cv2.cvtColor(dst, cv2.COLOR_BGR2HSV)
        blue = cv2.inRange(hsv, cpr.MIN_BLU_SIGN, cpr.MAX_BLU_SIGN)

        objects = dr.inspect_blue_objects(blue, self.min_sign_area)
        visible = [obj for obj in objects if obj['area'] >= MIN_DRAW_AREA]

        view = src.copy()
        for obj in visible:
            self.draw_object(view, obj, hsv, blue)

        result = self.classify_frame(objects)
        self.update_stats(result)
        self.draw_hud(view, result, len(visible))

        cv2.imshow(WINDOW, view)
        self.handle_key(cv2.waitKey(1) & 0xFF, src)


    def update_fps(self):
        now = time.monotonic()
        if self.last_time is not None and now > self.last_time:
            self.fps = 0.9 * self.fps + 0.1 / (now - self.last_time)
        self.last_time = now


    def classify_frame(self, objects):
        directions = {obj['direction'] for obj in objects if obj['direction'] is not None}
        if len(directions) > 1:
            return 'conflict'
        return directions.pop() if directions else 'none'


    def update_stats(self, result):
        self.stats[result] += 1
        if result in ('left', 'right') and result == self.streak_direction:
            self.streak += 1
        elif result in ('left', 'right'):
            self.streak_direction, self.streak = result, 1
        else:
            self.streak_direction, self.streak = None, 0


    def draw_object(self, view, obj, hsv, blue):
        x, y, w, h = obj['bbox']
        accepted = obj['direction'] is not None
        color = GREEN if accepted else RED
        cv2.drawContours(view, [obj['contour']], -1, color, 2)

        title = obj['direction'].upper() if accepted else f"X {obj['reason']}"
        details = [f"area {obj['area']:.0f}  round {obj['circularity']:.2f}"]
        if obj['ratio'] is not None:
            details.append(f"arrow {obj['ratio']:.2f} ({dr.MIN_ARROW_RATIO}-{dr.MAX_ARROW_RATIO})")
        if obj['tail_offset'] is not None:
            details.append(f"tail {obj['tail_offset']:+.2f} (min {dr.MIN_TAIL_OFFSET})")

        pixels = hsv[y:y + h, x:x + w][blue[y:y + h, x:x + w] > 0]
        if len(pixels):
            hue, sat, val = np.median(pixels, axis=0).astype(int)
            details.append(f"HSV {hue} {sat} {val}")

        if obj['arrow'] is not None:
            self.draw_arrow(view, obj)

        text_x = min(x, view.shape[1] - 190)
        text_y = y + h + 18 if y + h + 18 * (len(details) + 1) < view.shape[0] else max(y - 18 * len(details), 80)
        put_text(view, title, (text_x, text_y), color, 0.6)
        for i, line in enumerate(details, start=1):
            put_text(view, line, (text_x, text_y + 18 * i), WHITE, 0.42)


    # 판단 근거 표시: 화살표 외곽선, 꼬리 영역, 화살표 중앙(흰색)과 꼬리 위치(노란색)
    def draw_arrow(self, view, obj):
        arrow = obj['arrow']
        cv2.drawContours(view, [arrow], -1, CYAN, 1)

        x, y, w, h = cv2.boundingRect(arrow)
        tail_top = y + h - max(1, h // 4)
        cv2.rectangle(view, (x, tail_top), (x + w, y + h), YELLOW, 1)

        if obj['tail_offset'] is not None:
            middle = x + (w - 1) / 2
            tail_x = int(middle + obj['tail_offset'] * w)
            cv2.line(view, (int(middle), tail_top), (int(middle), y + h), WHITE, 1)
            cv2.line(view, (tail_x, tail_top), (tail_x, y + h), YELLOW, 2)


    def draw_hud(self, view, result, object_count):
        if self.streak >= self.confirm_frames:
            text, color = f'CONFIRM {self.streak_direction.upper()} ({self.streak})', GREEN
        elif self.streak > 0:
            text, color = f'{self.streak_direction.upper()} {self.streak}/{self.confirm_frames}', YELLOW
        elif result == 'conflict':
            text, color = 'CONFLICT: LEFT AND RIGHT', RED
        elif object_count == 0:
            text, color = 'NO BLUE OBJECT', WHITE
        else:
            text, color = 'NO VALID SIGN', RED

        stats = self.stats
        put_text(view, text, (10, 28), color, 0.7)
        put_text(view, f"FPS {self.fps:.1f}", (10, 50))
        put_text(view, f"L {stats['left']}  R {stats['right']}  conflict {stats['conflict']}  none {stats['none']}", (10, 70))


    def handle_key(self, key, src):
        if key == ord('q'):
            self.running = False
        elif key == ord('r'):
            self.reset_stats()
            self.get_logger().info('Stats reset')
        elif key == ord('s'):
            self.snapshot_count += 1
            path = f'intersection_debug_{int(time.time())}_{self.snapshot_count}.jpg'
            cv2.imwrite(path, src)
            self.get_logger().info(f'Saved {path}')


def main(args=None):
    rclpy.init(args=args)
    node = IntersectionDebug()
    try:
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
