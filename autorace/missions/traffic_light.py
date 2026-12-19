import rclpy                                                    # type: ignore
from rclpy.qos import qos_profile_sensor_data                    # type: ignore
from rclpy.lifecycle import LifecycleNode                       # type: ignore
from rclpy.lifecycle import State, TransitionCallbackReturn     # type: ignore
from std_msgs.msg import String                                 # type: ignore
from sensor_msgs.msg import CompressedImage                     # type: ignore
from cv_bridge import CvBridge                                  # type: ignore

import cv2

from autorace import color_params as cpr


class TrafficLight(LifecycleNode):
    def __init__(self):
        super().__init__('traffic_light')
        self.declare_parameter('is_calibration_mode', False)
        self.declare_parameter('frame_skip', 3)
        self.declare_parameter('confirm_frames', 5)     # 초록불 확정에 필요한 연속 프레임 수
        self.declare_parameter('image_topic', '/csi_camera_1/compressed')

        self.bridge = CvBridge()
        self.is_active = False
        self.frame_count = 0
        self.green_count = 0
        self.green_confirmed = False
        self.red_count = 0
        self.red_stopped = False
    
        self.sub_image = None
        self.pub_result = None
        self.pub_mask_red = None
        self.pub_mask_green = None
        self.pub_mission_state = None
        self.pub_line_motor = None

        self.get_logger().info('Lifecycle node created.')


    # Unconfigured -> Inactive
    def on_configure(self, state: State):
        self.get_logger().info('Configuring...')
        self.is_calibration_mode = self.get_parameter('is_calibration_mode').value
        self.frame_skip = max(1, self.get_parameter('frame_skip').value)
        self.confirm_frames = max(1, self.get_parameter('confirm_frames').value)
        image_topic = self.get_parameter('image_topic').value
        self.frame_count = 0

        self.pub_result = self.create_lifecycle_publisher(CompressedImage, '/detect/image_output/compressed', 1)
        self.pub_mission_state = self.create_lifecycle_publisher(String, '/mission_state', 10)
        self.pub_line_motor = self.create_lifecycle_publisher(String, '/line_motor_state', 10)

        if self.is_calibration_mode:
            self.pub_mask_red = self.create_lifecycle_publisher(CompressedImage, '/detect/image_output_sub1/compressed', 1)
            self.pub_mask_green = self.create_lifecycle_publisher(CompressedImage, '/detect/image_output_sub3/compressed', 1)

        self.sub_image = self.create_subscription(CompressedImage, image_topic, self.image_callback, qos_profile_sensor_data)

        self.get_logger().info('Configuring Complete')
        return TransitionCallbackReturn.SUCCESS


    # Inactive -> Active
    def on_activate(self, state: State):
        self.get_logger().info('Activating...')
        self.green_count = 0
        self.green_confirmed = False
        self.is_active = True
        self.get_logger().info('Activating Complete')
        return super().on_activate(state)


    # Active -> Inactive
    def on_deactivate(self, state: State):
        self.get_logger().info('Deactivating...')
        self.is_active = False
        cv2.destroyAllWindows()
        self.get_logger().info('Deactivating Complete')
        return super().on_deactivate(state)


    # Inactive -> Unconfigured
    def on_cleanup(self, state: State):
        self.get_logger().info('CleanUp...')
        if self.sub_image is not None:
            self.destroy_subscription(self.sub_image)
            self.sub_image = None
            
        for attr in ('pub_result', 'pub_mask_red', 'pub_mask_green', 'pub_mission_state', 'pub_line_motor'):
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
        best_area = 0

        for color, text_color, mask_pub in (
            ('red',   (255, 255, 255), self.pub_mask_red),
            ('green', (255, 255, 255), self.pub_mask_green),
        ):
            mask = masks[color]

            if mask_pub is not None:
                mask_pub.publish(self.bridge.cv2_to_compressed_imgmsg(mask, 'jpg'))

            result = self.find_area(mask)

            if result is not None:
                area, (x, y, w, h) = result
                self.get_logger().info(f'{color} detected (area={area:.0f})')

                padding = 5
                top_left = (x - padding, y - padding)
                bottom_right = (x + w + padding, y + h + padding)

                cv2.rectangle(src, top_left, bottom_right, text_color, 2)
                text_pos = (top_left[0], top_left[1] - 5)
                cv2.putText(src, color.upper(), text_pos, cv2.FONT_HERSHEY_DUPLEX, 0.5, text_color, 1)

                # 두 색이 동시에 잡히면 넓이가 더 큰 쪽을 신호로 판단
                if area > best_area:
                    best_area = area
                    detected_color = color

        self.pub_result.publish(self.bridge.cv2_to_compressed_imgmsg(src, 'jpg'))

        self.update_signal(detected_color)

        cv2.imshow('cam', src)
        cv2.imshow('red', mask_red)
        cv2.imshow('green', mask_green)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            cv2.destroyAllWindows()
            rclpy.shutdown()

    # 초록불이 연속으로 confirm_frames번 감지되면 출발 신호와 미션 완료를 한 번만 보냄
    # RED 재감지시 정지메시지 전송
    def update_signal(self, color):
        if self.green_confirmed and color == 'green':
            self.red_stopped = False
            return
        elif self.red_stopped and color == 'red':
            self.green_confirmed = False
            return
        
        self.green_count = self.green_count + 1 if color == 'green' else 0
        self.red_count = self.red_count + 1 if color == 'red' else 0

        if self.red_count >= self.confirm_frames:
            self.red_stopped = True
            self.get_logger().info('RED DETECTED        STOP')
            msg = String()
            msg.data = 'stop'
            self.pub_line_motor.publish(msg)

        if self.green_count >= self.confirm_frames:
            self.green_confirmed = True
            self.get_logger().info('Green light confirmed')
            msg = String()
            msg.data = 'play'
            self.pub_line_motor.publish(msg)

            msg = String()
            msg.data = 'traffic_light'
            self.pub_mission_state.publish(msg)

    # 화면 가운데 1/3 영역에서 가장 큰 색 영역을 찾고, 넓이가 임계값 범위 안이면 (넓이, 바운딩박스) 반환
    def find_area(self, mask):
        min_area = 100
        max_area = 50000

        height = mask.shape[0]
        y_min, y_max = height//3, 2*height//3
        roi = mask[y_min:y_max, :]

        contours, _ = cv2.findContours(roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None

        largest = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(largest)
        if not (min_area <= area <= max_area):
            return None

        x, y, w, h = cv2.boundingRect(largest)
        return area, (x, y + y_min, w, h)
    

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