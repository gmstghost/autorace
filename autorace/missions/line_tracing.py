import rclpy                                                    # type: ignore
from rclpy.qos import QoSProfile, qos_profile_sensor_data       # type: ignore
from rclpy.lifecycle import LifecycleNode                       # type: ignore
from rclpy.lifecycle import State, TransitionCallbackReturn     # type: ignore
from std_msgs.msg import String                                 # type: ignore
from sensor_msgs.msg import CompressedImage                     # type: ignore
from cv_bridge import CvBridge                                  # type: ignore
from geometry_msgs.msg import TwistStamped                      # type: ignore

import cv2

from autorace import detector as dr
from autorace import color_params as cpr


# 클래스 정의
class Line_tracing(LifecycleNode):
    def __init__(self):
        super().__init__('line_tracing')
        self.declare_parameter('image_topic', '/csi_camera_1/compressed')
        self.get_logger().info('Lifecycle node created.')
        self.activate = False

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

        self.get_logger().info('Configuring Complete')
        return TransitionCallbackReturn.SUCCESS


    # Inactive ➔ Active
    def on_activate(self, state: State):
        self.get_logger().info('Activating...')
        self.activate = True

        self.mission_state_publisher.on_activate(state)
        self.direction_publisher.on_activate(state)
        self.cmd_vel_publisher.on_activate(state)

        self.get_logger().info('Activating Complete')
        return super().on_activate(state)


    # Active ➔ Inactive
    def on_deactivate(self, state: State):
        self.get_logger().info('Deactivating...')
        self.activate = False

        self.mission_state_publisher.on_activate(state)
        self.direction_publisher.on_activate(state)
        self.cmd_vel_publisher.on_activate(state)

        self.stop()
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

        # lane width check
        if lanes is not None:
            lc, rc = lanes.get("left_center"), lanes.get("right_center")
            if lanes["mode"] == "both":
                # height: reliability num
                self.get_logger().info(f'LANE Width: {rc[0]-lc[0]}    height: {abs(lc[1]-rc[1])}', throttle_duration_sec=0.5)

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

            # 목표점 시각화
            tp = lanes.get("target_point")
            
            if tp is not None:
                cv2.circle(roi, tuple(int(v) for v in tp), 5, (0, 0, 255), -1)

            # 노란색 / 흰색 기준점 시각화
            lc, rc = lanes.get("left_center"), lanes.get("right_center")
            if lc is not None:
                cv2.circle(roi, tuple(int(v) for v in lc), 4, (0, 255, 255), -1)
            if rc is not None:
                cv2.circle(roi, tuple(int(v) for v in rc), 4, (255, 255, 255), -1)

            self.get_logger().info(
                f'theta={theta:.1f}  angular.z={-self.kp * theta:.3f}',
                throttle_duration_sec=0.5)
        else:
            self.stop()
            self.get_logger().warn('LANE NOT DETECTED', throttle_duration_sec=0.5)

        cv2.line(src, (0, int(h * 0.5)), (w, int(h * 0.5)), (255, 0, 0), 1)
        cv2.line(src, (w // 2, int(h * 0.5)), (w // 2, h), (255, 255, 0), 1)

        cv2.imshow('cam', src)
        cv2.imshow('thresh', thresh)
        cv2.imshow('yellow', yellow)
        cv2.imshow('white', white)

        if cv2.waitKey(1) & 0xFF == ord('q'):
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