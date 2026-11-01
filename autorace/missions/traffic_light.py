import rclpy                                                    # type: ignore
from rclpy.qos import QoSProfile                                # type: ignore
from rclpy.lifecycle import LifecycleNode                       # type: ignore
from rclpy.lifecycle import State, TransitionCallbackReturn     # type: ignore
from sensor_msgs.msg import CompressedImage                     # type: ignore
from cv_bridge import CvBridge                                  # type: ignore
from geometry_msgs.msg import TwistStamped                      # type: ignore

import cv2

from autorace import color_params as cpr


class TrafficLight(LifecycleNode):
    def __init__(self):
        super().__init__('traffic_light')
        self.declare_parameter('is_calibration_mode', False)
        self.declare_parameter('frame_skip', 3)

        self.bridge = CvBridge()
        self.is_active = False
        self.frame_count = 0

        self.sub_image = None
        self.pub_result = None
        self.pub_mask_red = None
        self.pub_mask_green = None
        self.pub_twist = None

        self.get_logger().info('Lifecycle node created.')


    # Unconfigured -> Inactive
    def on_configure(self, state: State):
        self.get_logger().info('Configuring...')
        self.is_calibration_mode = self.get_parameter('is_calibration_mode').value
        self.frame_skip = max(1, self.get_parameter('frame_skip').value)
        self.frame_count = 0

        self.pub_result = self.create_lifecycle_publisher(CompressedImage, '/detect/image_output/compressed', 1)
        self.pub_twist = self.create_lifecycle_publisher(TwistStamped, '/cmd_vel', 10)

        if self.is_calibration_mode:
            self.pub_mask_red = self.create_lifecycle_publisher(CompressedImage, '/detect/image_output_sub1/compressed', 1)
            self.pub_mask_green = self.create_lifecycle_publisher(CompressedImage, '/detect/image_output_sub3/compressed', 1)

        self.qos_profile = QoSProfile(depth=10)
        self.sub_image = self.create_subscription(CompressedImage, '/csi_camera_1/compressed', self.image_callback, self.qos_profile)

        self.get_logger().info('Configuring Complete')
        return TransitionCallbackReturn.SUCCESS


    # Inactive -> Active
    def on_activate(self, state: State):
        self.get_logger().info('Activating...')
        self.is_active = True
        self.get_logger().info('Activating Complete')
        return super().on_activate(state)


    # Active -> Inactive
    def on_deactivate(self, state: State):
        self.get_logger().info('Deactivating...')
        self.is_active = False
        self.get_logger().info('Deactivating Complete')
        return super().on_deactivate(state)


    # Inactive -> Unconfigured
    def on_cleanup(self, state: State):
        self.get_logger().info('CleanUp...')
        if self.sub_image is not None:
            self.destroy_subscription(self.sub_image)
            self.sub_image = None
            
        # 퍼블리셔 정리 목록에 pub_twist 추가
        for attr in ('pub_result', 'pub_mask_red', 'pub_mask_green', 'pub_twist'):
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
        return super().on_shutdown(state)


    def hsv_mask(self, hsv):
        red = cv2.inRange(hsv,cpr.MIN_RED_HSV,cpr.MAX_RED_HSV)
        green = cv2.inRange(hsv,cpr.MIN_GRE_HSV,cpr.MAX_GRE_HSV)
        return cv2.bitwise_or(red, green), red, green
    

    def image_callback(self, img):
        if not self.is_active:
            return

        src = self.bridge.compressed_imgmsg_to_cv2(img, "bgr8")
        dst = cv2.GaussianBlur(src, (5, 5), 10)
        hsv = cv2.cvtColor(dst, cv2.COLOR_BGR2HSV)
        thresh, mask_red, mask_green = self.hsv_mask(hsv)
        masks = {'red': mask_red, 'green': mask_green}
        detected_color = None
        
        for color, text_color, mask_pub in (
            ('red',   (255, 255, 255), self.pub_mask_red),
            ('green', (255, 255, 255), self.pub_mask_green),
        ):
            mask = masks[color]
            
            if mask_pub is not None:
                mask_pub.publish(self.bridge.cv2_to_compressed_imgmsg(mask, 'jpg'))

            blurred = cv2.GaussianBlur(mask, (5, 5), 0)
            circle = self.find_circle(blurred)
            
            if circle is not None:
                self.get_logger().info(f'{color} detected')
                x, y, r = circle
                
                padding = 5
                top_left = (x - r - padding, y - r - padding)
                bottom_right = (x + r + padding, y + r + padding)
                
                cv2.rectangle(src, top_left, bottom_right, text_color, 2)
                text_pos = (top_left[0], top_left[1] - 5)
                cv2.putText(src, color.upper(), text_pos, cv2.FONT_HERSHEY_DUPLEX, 0.5, text_color, 1)
                
                detected_color = color

        self.pub_result.publish(self.bridge.cv2_to_compressed_imgmsg(src, 'jpg'))

        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = "base_link"
        
        if detected_color == 'red':
            twist_msg.twist.linear.x = 0.0  # 정지
        elif detected_color == 'green':
            twist_msg.twist.linear.x = 0.0  # 전진 
        else:
            twist_msg.twist.linear.x = 0.0  # 신호 미감지
            
        if self.pub_twist is not None:
            self.pub_twist.publish(twist_msg)

        cv2.imshow('cam', src)
        cv2.imshow('red', mask_red)
        cv2.imshow('green', mask_green)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.stop()
            cv2.destroyAllWindows()
            rclpy.shutdown()

    def stop(self):
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = 'base_link'
        self.cmd_vel_publisher.publish(twist_msg)

    def find_circle(self, mask):
        params = cv2.SimpleBlobDetector_Params()
        params.minThreshold = 0
        params.maxThreshold = 255
        params.filterByColor = True
        params.blobColor = 255              # 흰색 blob 검출 (마스크 반전 불필요)
        params.filterByArea = True
        params.minArea = 100
        params.maxArea = 50000
        params.filterByCircularity = True
        params.minCircularity = 0.5
        params.filterByConvexity = True
        params.minConvexity = 0.7

        detector = cv2.SimpleBlobDetector_create(params)
        keypoints = detector.detect(mask)
        height, width = mask.shape[:2]
        x_min, x_max = 0, width
        y_min, y_max = height // 3, 2 * height // 3

        for kp in keypoints:
            x, y = int(kp.pt[0]), int(kp.pt[1])
            radius = int(kp.size / 2)
            if x_min < x < x_max and y_min < y < y_max:
                return (x, y, radius)
        return None


def main(args=None):
    rclpy.init(args=args)
    node = TrafficLight()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()