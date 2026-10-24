import rclpy                                    # type: ignore
from rclpy.node import Node                     # type: ignore
from rclpy.qos import qos_profile_sensor_data   # type: ignore
from sensor_msgs.msg import CompressedImage     # type: ignore
from cv_bridge import CvBridge                  # type: ignore

import cv2
import numpy as np

from autorace import detector as dr

MIN_WHI_LINE = np.array([25, 164, 166])
MAX_WHI_LINE = np.array([33, 255, 249])

MIN_YEL_LINE = np.array([26, 121, 159])
MAX_YEL_LINE = np.array([35, 254, 255])


class LaneTest(Node):
    def __init__(self):
        super().__init__('lane_test')
        self.cv_bridge = CvBridge()
        self.kp = 0.012
        self.create_subscription(CompressedImage,'/csi_camera_1/compressed',self.img_callback,qos_profile_sensor_data)
        self.get_logger().info('Lane test started. Press q to quit.')
 
    def make_mask(self, hsv):
        g = lambda n: cv2.getTrackbarPos(n, 'thresh')
        yellow = cv2.inRange(hsv,np.array(MIN_YEL_LINE),np.array(MAX_YEL_LINE))
        white = cv2.inRange(hsv,np.array(MIN_WHI_LINE),np.array(MAX_WHI_LINE))
        return cv2.bitwise_or(yellow, white), yellow, white
 
    def img_callback(self, img):
        src = self.cv_bridge.compressed_imgmsg_to_cv2(img, "bgr8")
        h, w = src.shape[:2]
 
        roi = src[int(h * 0.5):h, 0:w]
 
        dst = cv2.GaussianBlur(roi, (5, 5), 0)
        hsv = cv2.cvtColor(dst, cv2.COLOR_BGR2HSV)
        thresh, yellow, white = self.make_mask(hsv)
 
        lane_info = dr.lane_detect(thresh, cam_w=w, cam_h=roi.shape[0],line_num=2, lane_width=300)
 
        if lane_info is not None and "theta" in lane_info:
            theta = lane_info["theta"]
            tp = lane_info.get("target_point")
            if tp is not None:
                cv2.circle(roi, tuple(int(v) for v in tp), 5, (0, 0, 255), -1)
            text = f'theta={theta:.1f}  angular.z={-self.kp * theta:.3f}'
            color = (0, 255, 0)
            self.get_logger().info(text, throttle_duration_sec=0.5)
        else:
            text = 'LANE NOT DETECTED'
            color = (0, 0, 255)
            self.get_logger().warn(text, throttle_duration_sec=0.5)
 
        cv2.line(src, (0, int(h * 0.5)), (w, int(h * 0.5)), (255, 0, 0), 1)
        cv2.line(src, (w // 2, int(h * 0.5)), (w // 2, h), (255, 255, 0), 1)
        self.get_logger().info(text)
 
        cv2.imshow('cam', src)
        cv2.imshow('thresh', thresh)
        cv2.imshow('yellow', yellow)
        cv2.imshow('white', white)
 
        if cv2.waitKey(1) & 0xFF == ord('q'):
            cv2.destroyAllWindows()
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = LaneTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()