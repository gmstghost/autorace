import numpy as np
import cv2

import rclpy                                                    # type: ignore
from rclpy.qos import QoSProfile                                # type: ignore
from rclpy.lifecycle import LifecycleNode                       # type: ignore
from rclpy.lifecycle import State, TransitionCallbackReturn     # type: ignore
from std_msgs.msg import String                                 # type: ignore
from sensor_msgs.msg import CompressedImage                     # type: ignore
from cv_bridge import CvBridge                                  # type: ignore
from geometry_msgs.msg import TwistStamped                      # type: ignore

class ColorPicker(Node):
    def __init__(self):
        super().__init__('color_picker_node')
        
        self.subscription = self.create_subscription(CompressedImage,'/csi_camera_1/compressed',self.image_callback,10)
        
        self.bridge = CvBridge()
        
        self.hsv_val = np.array([0, 0, 0, 0, 0, 0])
        self.cnt = 1
        self.current_hsv = None
        
        cv2.namedWindow("blended")
        cv2.setMouseCallback("blended", self.mouse_event)
        
        self.get_logger().info("Color Picker ROS 2 Node Started. Waiting for images...")

    def mouse_event(self, event, x, y, flags, param):
        if event == cv2.EVENT_FLAG_LBUTTON and self.current_hsv is not None:
            click_hsv = self.current_hsv[y, x]

            if self.cnt == 1:
                self.hsv_val = np.append(click_hsv, click_hsv)
            else:
                tmp1 = np.minimum(self.hsv_val[:3], click_hsv)
                tmp2 = np.maximum(self.hsv_val[3:], click_hsv)
                self.hsv_val = np.append(tmp1, tmp2)

            self.get_logger().info(f"==================== {self.cnt} ====================")
            self.get_logger().info(f"MIN HSV CHANGED: {self.hsv_val[:3]}")
            self.get_logger().info(f"MAX HSV CHANGED: {self.hsv_val[3:]}")
            self.cnt += 1

    def image_callback(self, msg):
        try:
            # CompressedImage -> BGR
            np_arr = np.frombuffer(msg.data, np.uint8)
            src = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if src is None:
                return
        except Exception as e:
            self.get_logger().error(f"Failed to decode compressed image: {e}")
            return
        
        self.current_hsv = cv2.cvtColor(src, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(self.current_hsv, self.hsv_val[:3], self.hsv_val[3:])
        mask2 = np.zeros_like(src)
        mask2[mask > 0] = [127, 127, 255]

        blended = cv2.addWeighted(src, 1.0, mask2, 0.5, 0)
        cv2.imshow("blended", blended)

        # 키입력 처리
        key = cv2.waitKey(1) & 0xFF
        if key == ord('r'):
            self.cnt = 1
            self.hsv_val = np.array([0, 0, 0, 0, 0, 0])
            self.get_logger().info("Reset HSV range.")
        elif key == ord('q'):
            self.get_logger().info("Pressed 'Q', shutting down...")
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = ColorPicker()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()