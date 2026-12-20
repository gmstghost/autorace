import rclpy                                                    # type: ignore
from rclpy.qos import QoSProfile, qos_profile_sensor_data       # type: ignore
from rclpy.lifecycle import LifecycleNode                       # type: ignore
from rclpy.lifecycle import State, TransitionCallbackReturn     # type: ignore
from std_msgs.msg import String                                 # type: ignore
from sensor_msgs.msg import CompressedImage                     # type: ignore
from cv_bridge import CvBridge                                  # type: ignore
from geometry_msgs.msg import TwistStamped                      # type: ignore

import cv2
import time

from autorace import detector as dr
from autorace import color_params as cpr
from autorace import debug_view as view

# 클래스 정의
class Line_tracing(LifecycleNode):
    def __init__(self):
        super().__init__('line_tracing')
        self.declare_parameter('image_topic', '/csi_camera_1/compressed')
        self.get_logger().info('Lifecycle node created.')
        self.activate = False
        self.declare_parameter('debug_view', True)


    # Unconfigured ➔ Inactive
    def on_configure(self, state: State):
        self.get_logger().info('Configuring...')
        self.qos_profile = QoSProfile(depth=10)

        self.mission_state_publisher = self.create_lifecycle_publisher(String, '/mission_state', self.qos_profile)
        self.direction_publisher = self.create_lifecycle_publisher(String, '/direction', self.qos_profile)
        self.cmd_vel_publisher = self.create_lifecycle_publisher(TwistStamped, '/cmd_vel', self.qos_profile)
        image_topic = self.get_parameter('image_topic').value
        self.img_subscriber = self.create_subscription(CompressedImage, image_topic, self.img_callback, qos_profile_sensor_data)
        self.line_motor_subscriber = self.create_subscription(String, '/line_motor_state', self.line_motor_callback, self.qos_profile)
        self.direction_subscriber = self.create_subscription(String, '/direction', self.direction_callback, self.qos_profile)

        self.cv_bridge = CvBridge()
        self.motor_enabled = False
        self.direction = None   # 갈림길 진행 방향 ('left', 'right', None)

        self.kp = 0.012         # 각도 오차에 대한 P 게인
        self.base_speed = 0.1   # 전진 기본 속도 (m/s)

        self.debug_view = self.get_parameter('debug_view').value
        self.win = 'line_tracing'
        self.view_mode = 1      # 1: main, 2: 2x2 tile
        self.last_t = None

        self.get_logger().info('Configuring Complete')
        return TransitionCallbackReturn.SUCCESS


    # Inactive ➔ Active
    def on_activate(self, state: State):
        self.get_logger().info('Activating...')
        self.activate = True

        self.mission_state_publisher.on_activate(state)
        self.direction_publisher.on_activate(state)
        self.cmd_vel_publisher.on_activate(state)

        if self.debug_view:
            cv2.namedWindow(self.win, cv2.WINDOW_AUTOSIZE)
            cv2.moveWindow(self.win, 0, 0)

        self.get_logger().info('Activating Complete')
        return super().on_activate(state)


    # Active ➔ Inactive
    def on_deactivate(self, state: State):
        self.get_logger().info('Deactivating...')
        self.activate = False

        self.stop()     # 퍼블리셔 비활성화 전에 정지 명령 발행

        self.mission_state_publisher.on_deactivate(state)
        self.direction_publisher.on_deactivate(state)
        self.cmd_vel_publisher.on_deactivate(state)

        cv2.destroyAllWindows()
        self.get_logger().info('Deactivating Complete')
        return super().on_deactivate(state)


    # Inactive ➔ Unconfigured
    def on_cleanup(self, state: State):
        self.get_logger().info('CleanUp...')
        self.destroy_publisher(self.mission_state_publisher)
        self.destroy_publisher(self.direction_publisher)
        self.destroy_publisher(self.cmd_vel_publisher)
        self.destroy_subscription(self.img_subscriber)
        self.destroy_subscription(self.line_motor_subscriber)
        self.destroy_subscription(self.direction_subscriber)
        self.get_logger().info('CleanUp Complete')
        return super().on_cleanup(state)


    # Any ➔ Finalized
    def on_shutdown(self, state: State):
        self.get_logger().info('Shutdowning...')
        self.activate = False
        cv2.destroyAllWindows()
        self.get_logger().info('Shutdowning Complete')
        return super().on_shutdown(state)


    def line_motor_callback(self, msg):
        if msg.data == 'play':
            self.motor_enabled = True
        elif msg.data == 'stop':
            self.motor_enabled = False
            self.stop()


    def direction_callback(self, msg):
        self.direction = msg.data if msg.data in ('left', 'right') else None


    def make_mask(self, hsv):
        yellow = cv2.inRange(hsv, cpr.MIN_YEL_LINE, cpr.MAX_YEL_LINE)
        white = cv2.inRange(hsv, cpr.MIN_WHI_LINE, cpr.MAX_WHI_LINE)
        k = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
        white = cv2.dilate(white, k)
        return cv2.bitwise_or(yellow, white), yellow, white


    # 이미지 토픽 콜백
    def img_callback(self, img):
        if not self.activate:
            return

        src = self.cv_bridge.compressed_imgmsg_to_cv2(img, "bgr8")
        h, w = src.shape[:2]
        roi_h = int(h*4/7) 
        roi = src[roi_h:, :]

        # 이미지 필터링 및 HSV 이진화
        dst = cv2.GaussianBlur(roi, (5, 5), 0)
        hsv = cv2.cvtColor(dst, cv2.COLOR_BGR2HSV)
        thresh, yellow, white = self.make_mask(hsv)

        cur_pos = (w / 2, roi.shape[0])
        lanes = dr.lane_detect(yellow, white, cur_pos, lane_width=300, direction=self.direction)

        # Lane tracing
        if not self.motor_enabled:
            self.stop()
        elif lanes is not None and "theta" in lanes:
            theta = lanes["theta"]

            twist_msg = TwistStamped()
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            twist_msg.header.frame_id = 'base_link'
            twist_msg.twist.linear.x = self.base_speed
            twist_msg.twist.angular.z = -self.kp * theta
            self.cmd_vel_publisher.publish(twist_msg)
        else:
            self.stop()
            self.get_logger().warn('LANE NOT DETECTED', throttle_duration_sec=0.5)

        # 시각화
        if self.debug_view:
            self.show_debug(src, roi, roi_h, thresh, yellow, white, lanes)


    def show_debug(self, src, roi, roi_h, thresh, yellow, white, lanes):
        h, w = src.shape[:2]
        lanes = lanes or {}
        lc, rc, tp = lanes.get("left_center"), lanes.get("right_center"), lanes.get("target_point")
        theta = lanes.get("theta")

        # mask on roi
        view.overlay_masks(roi, [(yellow, view.MAGENTA), (white, view.GREEN)])
        if tp is not None: view.draw_marker(roi, tp, view.RED, 5)
        if lc is not None: view.draw_marker(roi, lc, view.YELLOW)
        if rc is not None: view.draw_marker(roi, rc, view.WHITE)
        cv2.line(src, (0, roi_h), (w, roi_h), (255, 0, 0), 1)
        cv2.line(src, (w // 2, roi_h), (w // 2, h), view.CYAN, 1)

        # HUD
        now = time.perf_counter()
        fps = 1.0 / (now - self.last_t) if self.last_t else 0.0
        self.last_t = now
        WHITE, GREEN, RED = view.WHITE, view.GREEN, view.RED
        width = f'{rc[0] - lc[0]:.0f}' if lc is not None and rc is not None else '-'
        view.draw_hud(src, [
            (f'MOTOR {"PLAY" if self.motor_enabled else "STOP"}', GREEN if self.motor_enabled else RED),
            (f'MODE  {lanes.get("mode", "none")}', WHITE),
            (f'DIR   {self.direction or "-"}', WHITE),
            (f'THETA {theta:.1f}' if theta is not None else 'THETA -', WHITE),
            (f'ANG.Z {-self.kp * theta:.3f}' if theta is not None else 'ANG.Z -', WHITE),
            (f'WIDTH {width}', WHITE),
            (f'FPS   {fps:.0f}', WHITE),
        ])

        # view_mode
        if self.view_mode == 2:
            frame = view.tile([src, thresh, yellow, white], ['main', 'thresh', 'yellow', 'white'])
        else:
            frame = src
        cv2.imshow(self.win, frame)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord('1'), ord('2')):
            self.view_mode = key - ord('0')
        elif key == ord('q'):
            self.stop()
            cv2.destroyAllWindows()
            rclpy.shutdown()

    def stop(self):
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = 'base_link'
        self.cmd_vel_publisher.publish(twist_msg)


def main(args=None):
    rclpy.init(args=args)
    node = Line_tracing()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard Interrupt (SIGINT)')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()