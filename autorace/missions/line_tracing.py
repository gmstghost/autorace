import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.lifecycle import LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn
from std_msgs.msg import String
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion

import numpy as np
import cv2
import math

from autorace import detector as dr
from autorace import tracker as tr

# 클래스 정의
class Line_tracing(LifecycleNode):
    def __init__(self):
        super().__init__('line_tracing')     # 메소드 상속
        self.get_logger().info('Lifecycle node created.')
        self.activate = False 

    # Unconfigured ➔ Inactive
    def on_configure(self, state: State):
        self.get_logger().info('Configuring...')
        self.qos_profile = QoSProfile(depth=10)
        
        self.mission_state_publisher = self.create_lifecycle_publisher(String, '/mission_state', self.qos_profile)
        self.odom_sbuscriber = self.create_subscription(Odometry, '/odom', self.odom_callback, self.qos_profile)
        self.CompressedImage = self.create_subscription(CompressedImage, '/csi_camera1/compressed', self.img_callback, self.qos_profile)
        self.get_logger().info("real node mode")
        self.create_subscription(String, '/line_tracing_action', self.check_action, self.qos_profile)
        self.direction_publisher = self.create_lifecycle_publisher(String, '/direction', self.qos_profile)
        self.line_motor_publisher = self.create_lifecycle_publisher(String, '/line_motor_state', self.qos_profile)
        self.cmd_vel_publisher = self.create_lifecycle_publisher(TwistStamped, '/cmd_vel', self.qos_profile)
        
        self.checkpoint = False
        self.checkpoint_num = 0
        self.s_x, self.s_y = 0, 0
        self.s_roll, self.s_pitch, self.s_yaw = 0, 0, 0
        self.left_parking = True
        
        self.cv_bridge = CvBridge()

        # 라인트레이싱 제어 변수
        self.kp = 0.012         # 각도 오차에 대한 P 게인
        self.base_speed = 0.1   # 전진 기본 속도 (m/s)
        
        self.get_logger().info('Configuring Complete')
        return TransitionCallbackReturn.SUCCESS

    # Inactive ➔ Active (초기화 대기)
    def on_activate(self, state: State):
        self.get_logger().info('Activating...')
        self.activate = True
        self.mission_state_publisher.on_activate(state)
        self.direction_publisher.on_activate(state)
        self.line_motor_publisher.on_activate(state)
        self.cmd_vel_publisher.on_activate(state)
        
        self.get_logger().info('Activating Complete')
        return super().on_activate(state)

    # Active ➔ Inactive (일시 중지)
    def on_deactivate(self, state: State):
        self.get_logger().info('Deactivating...')
        self.activate = False
        self.mission_state_publisher.on_deactivate(state)
        self.direction_publisher.on_deactivate(state)
        self.line_motor_publisher.on_deactivate(state)
        self.cmd_vel_publisher.on_deactivate(state)
        cv2.destroyAllWindows()
        
        self.get_logger().info('Deactivating Complete')
        return super().on_deactivate(state)

    # Inactive ➔ Unconfigured (초기화)
    def on_cleanup(self, state: State):
        self.get_logger().info('CleanUp...')
        
        self.destroy_publisher(self.mission_state_publisher)
        self.destroy_publisher(self.direction_publisher)
        self.destroy_publisher(self.line_motor_publisher)
        self.destroy_publisher(self.cmd_vel_publisher)
        
        self.get_logger().info('CleanUp Complete')
        return super().on_cleanup(state)

    # Any ➔ Finalized (종료)
    def on_shutdown(self, state: State):
        self.get_logger().info('Shutdowning...')
        self.activate = False
        
        self.destroy_publisher(self.mission_state_publisher)
        self.destroy_publisher(self.direction_publisher)
        self.destroy_publisher(self.line_motor_publisher)
        self.destroy_publisher(self.cmd_vel_publisher)
        
        cv2.destroyAllWindows()
        self.get_logger().info('Shutdowning Complete')
        return super().on_shutdown(state)

    # 이미지 토픽 콜백
    def img_callback(self, img):
        if not self.activate:
            return

        src = self.cv_bridge.compressed_imgmsg_to_cv2(img, "bgr8")
        h, w = src.shape[:2]

        # 카메라 하단 영역 ROI 추출
        roi_h_start, roi_h_end = int(h * 0.5), h
        roi = src[roi_h_start:roi_h_end, 0:w]

        # 이미지 필터링 및 이진화
        dst = cv2.GaussianBlur(roi, (5, 5), 0)
        gray = cv2.cvtColor(dst, cv2.COLOR_BGR2GRAY)
        _, thresh = cv2.threshold(gray, 180, 255, cv2.THRESH_BINARY)
        lane_info = dr.lane_detect(thresh, cam_w=w, cam_h=roi.shape[0], line_num=2, lane_width=300)

        # Lane tracing
        if self.checkpoint_num == 0:
            if lane_info is not None and "theta" in lane_info:
                theta = lane_info["theta"]
                
                # TwistStamped 구조에 맞춰 속도 및 각속도 계산
                twist_msg = TwistStamped()
                twist_msg.header.stamp = self.get_clock().now().to_msg()
                twist_msg.twist.linear.x = self.base_speed
                twist_msg.twist.angular.z = -self.kp*theta
                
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
            self.destroy_node()
            rclpy.shutdown()

    # Subscriber func for nav_msgs/Odometry
    def odom_callback(self, odom):
        if not self.activate:
            return

        if not self.checkpoint:
            self.s_x, self.s_y = odom.pose.pose.position.x, odom.pose.pose.position.y
            orientation_q = odom.pose.pose.orientation
            orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
            (self.s_roll, self.s_pitch, self.s_yaw) = euler_from_quaternion(orientation_list)
            self.checkpoint = True
        else:
            orientation_q = odom.pose.pose.orientation
            orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
            (c_roll, c_pitch, c_yaw) = euler_from_quaternion(orientation_list)
            
            c_x, c_y = odom.pose.pose.position.x, odom.pose.pose.position.y
            distance = math.sqrt((c_x - self.s_x)**2 + (c_y - self.s_y)**2)
            rotation = np.rad2deg(c_yaw - self.s_yaw)

            # 주차 구역 접근까지 라인트레이싱 실행
            if self.checkpoint_num == 0:
                if distance >= 0.9:
                    self.checkpoint = False
                    msg = String()
                    msg.data = 'line_tracing'
                    self.checkpoint_num += 1
                    self.line_motor_publisher.publish(msg)
                    self.stop()

            # 주차 구역 진입
            elif self.checkpoint_num == 1:
                if distance >= 0.4:
                    self.checkpoint = False
                    self.checkpoint_num += 1
                    self.stop()
                else:
                    self.go_straight()

            elif self.checkpoint_num == 2:
                if rotation <= -90:
                    self.checkpoint = False
                    self.checkpoint_num += 1
                    self.stop()
                else:
                    self.turn_right()

            elif self.checkpoint_num == 4:
                if distance >= 0.3:
                    self.checkpoint = False
                    self.checkpoint_num += 1
                    self.stop()
                else:
                    self.back_straight() if self.left_parking else self.go_straight()
            
            elif self.checkpoint_num == 5:
                if distance >= 0.3:
                    self.checkpoint = False
                    self.checkpoint_num += 1
                    self.stop()
                else:
                    self.go_straight() if self.left_parking else self.back_straight()

            elif self.checkpoint_num == 6:
                if rotation <= -90:
                    self.checkpoint = False
                    self.checkpoint_num += 1
                    self.stop()
                else:
                    self.turn_right()

            elif self.checkpoint_num == 7:
                if distance >= 0.25:
                    msg = String()
                    msg.data = 'left'
                    self.direction_publisher.publish(msg)
                    msg.data = 'play'
                    self.line_motor_publisher.publish(msg)
                    msg.data = 'line_tracing'
                    self.activate = False
                    cv2.destroyAllWindows()
                    self.mission_state_publisher.publish(msg)
                else:
                    self.go_straight()
                        
    def go_straight(self):
        msg = TwistStamped()
        msg.linear.x = 0.1
        self.cmd_vel_publisher.publish(msg)
        
    def back_straight(self):
        msg = TwistStamped()
        msg.linear.x = -0.1
        self.cmd_vel_publisher.publish(msg)

    def turn_right(self):
        msg = TwistStamped()
        msg.angular.z = -0.5
        self.cmd_vel_publisher.publish(msg)
    
    def turn_left(self):
        msg = TwistStamped()
        msg.angular.z = 0.5
        self.cmd_vel_publisher.publish(msg)
        
    def stop(self):
        msg = TwistStamped()
        self.cmd_vel_publisher.publish(msg)
    
    def check_action(self, msg):
        self.checkpoint_num -= 9
        
def main(args=None):
    rclpy.init(args=args)
    node = Line_tracing()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard Interrupt (SIGINT)')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

