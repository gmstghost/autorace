import rclpy                                                    # type: ignore
from rclpy.qos import qos_profile_sensor_data                   # type: ignore
from rclpy.lifecycle import LifecycleNode                       # type: ignore
from rclpy.lifecycle import State, TransitionCallbackReturn     # type: ignore
from std_msgs.msg import String                                 # type: ignore
from sensor_msgs.msg import CompressedImage                     # type: ignore
from cv_bridge import CvBridge                                  # type: ignore

import cv2
import time

from autorace import detector as dr
from autorace import color_params as cpr
from autorace import debug_view as view


class Intersection(LifecycleNode):
    def __init__(self):
        super().__init__('intersection')
        self.declare_parameter('confirm_frames', 5)     # 방향 확정에 필요한 연속 프레임 수
        self.declare_parameter('hold_sec', 30.0)        # 방향 확정 후 갈림길 통과까지 방향을 유지할 시간
        self.declare_parameter('min_sign_area', dr.MIN_SIGN_AREA)
        self.declare_parameter('image_topic', '/csi_camera_1/compressed')
        self.declare_parameter('debug_view', True)

        self.bridge = CvBridge()
        self.is_active = False
        self.candidate = None
        self.candidate_count = 0
        self.direction = None
        self.hold_timer = None
        self.hold_start = None
        self.paused = False     # 빨간불(stop) 동안 검출 중지

        self.sub_image = None
        self.sub_line_motor = None
        self.pub_result = None
        self.pub_mission_state = None
        self.pub_direction = None

        self.get_logger().info('Lifecycle node created.')


    # Unconfigured -> Inactive
    def on_configure(self, state: State):
        self.get_logger().info('Configuring...')
        self.confirm_frames = max(1, self.get_parameter('confirm_frames').value)
        self.hold_sec = self.get_parameter('hold_sec').value
        self.min_sign_area = self.get_parameter('min_sign_area').value
        image_topic = self.get_parameter('image_topic').value

        self.debug_view = self.get_parameter('debug_view').value
        self.win = 'intersection'
        self.view_mode = 1      # 1: main, 2: tile
        self.last_t = None

        self.pub_result = self.create_lifecycle_publisher(CompressedImage, '/detect/image_output/compressed', 1)
        self.pub_mission_state = self.create_lifecycle_publisher(String, '/mission_state', 10)
        self.pub_direction = self.create_lifecycle_publisher(String, '/direction', 10)

        self.sub_image = self.create_subscription(CompressedImage, image_topic, self.image_callback, qos_profile_sensor_data)
        self.sub_line_motor = self.create_subscription(String, '/line_motor_state', self.line_motor_callback, 10)

        self.get_logger().info('Configuring Complete')
        return TransitionCallbackReturn.SUCCESS


    # Inactive -> Active
    def on_activate(self, state: State):
        self.get_logger().info('Activating...')
        self.candidate = None
        self.candidate_count = 0
        self.direction = None
        self.paused = False
        self.is_active = True

        if self.debug_view:
            cv2.namedWindow(self.win, cv2.WINDOW_AUTOSIZE)
            cv2.moveWindow(self.win, 660, 0)    # line_tracing 창 옆

        self.get_logger().info('Activating Complete')
        return super().on_activate(state)


    # Active -> Inactive
    def on_deactivate(self, state: State):
        self.get_logger().info('Deactivating...')
        self.is_active = False
        self.release_direction()
        cv2.destroyAllWindows()
        self.get_logger().info('Deactivating Complete')
        return super().on_deactivate(state)


    # Inactive -> Unconfigured
    def on_cleanup(self, state: State):
        self.get_logger().info('CleanUp...')
        for attr in ('sub_image', 'sub_line_motor'):
            sub = getattr(self, attr)
            if sub is not None:
                self.destroy_subscription(sub)
                setattr(self, attr, None)

        for attr in ('pub_result', 'pub_mission_state', 'pub_direction'):
            pub = getattr(self, attr)
            if pub is not None:
                self.destroy_publisher(pub)
                setattr(self, attr, None)
        self.get_logger().info('CleanUp Complete')
        return super().on_cleanup(state)


    # Any -> Finalized
    def on_shutdown(self, state: State):
        self.get_logger().info('Shutting down...')
        self.is_active = False
        cv2.destroyAllWindows()
        return super().on_shutdown(state)


    def image_callback(self, img):
        if not self.is_active:
            return

        src = self.bridge.compressed_imgmsg_to_cv2(img, "bgr8")

        # 1) 판단 + 방향 발행 (시각화보다 먼저) / 방향 확정 후나 빨간불 정지 중에는 검출 생략
        blue, signs = None, []
        if self.direction is None and not self.paused:
            blue, signs = self.detect_sign(src)
            # 서로 다른 방향이 동시에 보이면 어느 쪽인지 알 수 없으므로 판단하지 않음
            directions = {sign['direction'] for sign in signs}
            self.update_direction(directions.pop() if len(directions) == 1 else None)

        # 2) 시각화: 창이 켜져 있거나 결과 토픽 구독자가 있을 때만
        need_topic = self.pub_result.get_subscription_count() > 0
        if self.debug_view or need_topic:
            self.show_debug(src, blue, signs, need_topic)

    # 빨간불(stop)이면 확정된 방향을 풀고 검출을 멈춤, 다시 play를 받으면 처음부터 검출
    def line_motor_callback(self, msg):
        if not self.is_active:
            return

        if msg.data == 'stop':
            self.release_direction()        # 유지 중인 방향이 있으면 straight 발행
            self.direction = None
            self.candidate = None
            self.candidate_count = 0
            self.paused = True
            self.get_logger().info('Red light: direction reset, detection paused')
        elif msg.data == 'play' and self.paused:
            self.paused = False
            self.get_logger().info('Green light: detection restarted')

    def detect_sign(self, src):
        dst = cv2.GaussianBlur(src, (5, 5), 0)
        hsv = cv2.cvtColor(dst, cv2.COLOR_BGR2HSV)
        blue = cv2.inRange(hsv, cpr.MIN_BLU_SIGN, cpr.MAX_BLU_SIGN)
        return blue, dr.detect_arrow_signs(blue, self.min_sign_area)

    def show_debug(self, src, blue, signs, need_topic):
        # 마스크 오버레이 (실제 표지판 파랑과 대비되는 노랑) / 방향 확정 후에는 마스크 없음
        if blue is not None:
            view.overlay_masks(src, [(blue, view.YELLOW)])

        # 표지판 박스: 현재 후보 방향과 같으면 초록, 다르면 흰색
        for sign in signs:
            x, y, w, h = sign['bbox']
            c = view.GREEN if sign['direction'] == self.candidate else view.WHITE
            cv2.rectangle(src, (x, y), (x + w, y + h), c, 2)
            cv2.putText(src, sign['direction'].upper(), (x, y - 5), view.FONT, 0.5, c, 1, cv2.LINE_AA)

        # HUD
        now = time.perf_counter()
        fps = 1.0 / (now - self.last_t) if self.last_t else 0.0
        self.last_t = now
        if self.paused:
            state, sc = 'PAUSED', view.RED
        elif self.direction is not None:
            state, sc = f'GO {self.direction.upper()}', view.GREEN
        elif self.candidate is not None:
            state, sc = f'{self.candidate.upper()} {self.candidate_count}/{self.confirm_frames}', view.YELLOW
        else:
            state, sc = 'SEARCHING', view.WHITE
        if self.hold_start is not None:
            hold = f'{max(0.0, self.hold_sec - (time.monotonic() - self.hold_start)):.1f}s'
        else:
            hold = '-'
        view.draw_hud(src, [
            (f'STATE {state}', sc),
            (f'SIGNS {len(signs)}', view.WHITE),
            (f'HOLD  {hold}', view.WHITE),
            (f'FPS   {fps:.0f}', view.WHITE),
        ])

        if need_topic:
            self.pub_result.publish(self.bridge.cv2_to_compressed_imgmsg(src, 'jpg'))

        if not self.debug_view:
            return

        # view_mode (방향 확정 후에는 마스크가 없으므로 메인만)
        if self.view_mode == 2 and blue is not None:
            frame = view.tile([src, blue], ['main', 'blue'])
        else:
            frame = src
        cv2.imshow(self.win, frame)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord('1'), ord('2')):
            self.view_mode = key - ord('0')
        elif key == ord('q'):
            cv2.destroyAllWindows()
            rclpy.shutdown()

    # 같은 방향이 연속으로 confirm_frames번 감지되면 방향을 한 번만 확정
    def update_direction(self, direction):
        if direction is None or direction != self.candidate:
            self.candidate = direction
            self.candidate_count = 0

        if direction is None:
            return

        self.candidate_count += 1
        if self.candidate_count < self.confirm_frames:
            return

        self.direction = direction
        self.get_logger().info(f'Direction confirmed: {direction}')
        self.publish_direction(direction)
        self.hold_timer = self.create_timer(self.hold_sec, self.finish)
        self.hold_start = time.monotonic()

    # 갈림길을 통과할 시간이 지나면 일반 주행으로 되돌리고 미션 완료를 보냄
    def finish(self):
        self.release_direction()
        msg = String()
        msg.data = 'intersection'
        self.pub_mission_state.publish(msg)
        self.get_logger().info('Intersection mission complete')

    def release_direction(self):
        if self.hold_timer is None:
            return
        self.destroy_timer(self.hold_timer)
        self.hold_timer = None
        self.hold_start = None
        self.publish_direction('straight')

    def publish_direction(self, direction):
        msg = String()
        msg.data = direction
        self.pub_direction.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Intersection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
