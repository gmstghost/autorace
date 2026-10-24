import rclpy                                                    # type: ignore
from rclpy.qos import QoSProfile                                # type: ignore
from rclpy.lifecycle import LifecycleNode                       # type: ignore
from rclpy.lifecycle import State, TransitionCallbackReturn     # type: ignore
from std_msgs.msg import String                                 # type: ignore
from sensor_msgs.msg import CompressedImage                     # type: ignore
from cv_bridge import CvBridge                                  # type: ignore
from geometry_msgs.msg import TwistStamped                      # type: ignore

import cv2

from autorace import detector as dr


# 클래스 정의
class Line_tracing(LifecycleNode):
    def __init__(self):
        super().__init__('line_tracing')
        self.get_logger().info('Lifecycle node created.')
        self.activate = False

    # Unconfigured ➔ Inactive
    def on_configure(self, state: State):
        self.get_logger().info('Configuring...')
        self.qos_profile = QoSProfile(depth=10)

        self.mission_state_publisher = self.create_lifecycle_publisher(String, '/mission_state', self.qos_profile)
        self.direction_publisher = self.create_lifecycle_publisher(String, '/direction', self.qos_profile)
        self.line_motor_publisher = self.create_lifecycle_publisher(String, '/line_motor_state', self.qos_profile)
        self.cmd_vel_publisher = self.create_lifecycle_publisher(TwistStamped, '/cmd_vel', self.qos_profile)
        self.action_subscriber = self.create_subscription(String, '/line_tracing_action', self.check_action, self.qos_profile)
        self.img_subscriber = self.create_subscription(CompressedImage, '/csi_camera1/compressed', self.img_callback, self.qos_profile)

        self.cv_bridge = CvBridge()

        # 라인트레이싱 제어 변수
        self.kp = 0.012         # 각도 오차에 대한 P 게인
        self.base_speed = 0.1   # 전진 기본 속도 (m/s)

        self.get_logger().info('Configuring Complete')
        return TransitionCallbackReturn.SUCCESS

    # Inactive ➔ Active
    def on_activate(self, state: State):
        self.get_logger().info('Activating...')
        self.activate = True
        self.get_logger().info('Activating Complete')
        return super().on_activate(state)

    # Active ➔ Inactive
    def on_deactivate(self, state: State):
        self.get_logger().info('Deactivating...')
        self.activate = False
        self.stop()
        cv2.destroyAllWindows()
        self.get_logger().info('Deactivating Complete')
        return super().on_deactivate(state)

    # Inactive ➔ Unconfigured
    def on_cleanup(self, state: State):
        self.get_logger().info('CleanUp...')
        self.destroy_publisher(self.mission_state_publisher)
        self.destroy_publisher(self.direction_publisher)
        self.destroy_publisher(self.line_motor_publisher)
        self.destroy_publisher(self.cmd_vel_publisher)
        self.destroy_subscription(self.img_subscriber)
        self.destroy_subscription(self.action_subscriber)
        self.get_logger().info('CleanUp Complete')
        return super().on_cleanup(state)

    # Any ➔ Finalized
    def on_shutdown(self, state: State):
        self.get_logger().info('Shutdowning...')
        self.activate = False
        cv2.destroyAllWindows()
        self.get_logger().info('Shutdowning Complete')
        return super().on_shutdown(state)

    # 이미지 토픽 콜백
    def img_callback(self, img):
        if not self.activate:
            return

        src = self.cv_bridge.compressed_imgmsg_to_cv2(img, "bgr8")
        h, w = src.shape[:2]

        # roi
        roi = src[int(h * 0.5):h, 0:w]

        # 이미지 필터링 및 이진화
        dst = cv2.GaussianBlur(roi, (5, 5), 0)
        gray = cv2.cvtColor(dst, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, 180, 255, cv2.THRESH_BINARY)
        lane_info = dr.lane_detect(thresh, cam_w=w, cam_h=roi.shape[0], line_num=2, lane_width=300)

        # Lane tracing
        if lane_info is not None and "theta" in lane_info:
            theta = lane_info["theta"]

            twist_msg = TwistStamped()
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            twist_msg.twist.linear.x = self.base_speed
            twist_msg.twist.angular.z = -self.kp * theta
            self.cmd_vel_publisher.publish(twist_msg)

            # 목표점 시각화
            if lane_info["target_point"] is not None:
                cv2.circle(roi, lane_info["target_point"], 5, (0, 0, 255), -1)
        else:
            self.stop()

        cv2.imshow('cam', src)
        cv2.imshow('thresh', thresh)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.stop()
            cv2.destroyAllWindows()
            rclpy.shutdown()

    def stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.cmd_vel_publisher.publish(msg)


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