import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge

class ImageSizeChecker(Node):
    def __init__(self):
        super().__init__('image_size_checker')
        
        # 카메라 토픽 구독
        self.subscription = self.create_subscription(CompressedImage,'/csi_camera1/compressed',self.image_callback,10)
        self.cv_bridge = CvBridge()
        self.get_logger().info('카메라 해상도 확인 노드를 시작합니다. 영상 수신 대기 중...')

    def image_callback(self, msg):
        src = self.cv_bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        h, w, ch = src.shape
        self.get_logger().info(f'Width: {w}, Height: {h}, Channel: {ch}')
        rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = ImageSizeChecker()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard Interrupt (SIGINT)')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()