import rclpy                                                    # type: ignore
from rclpy.qos import qos_profile_sensor_data                   # type: ignore
from rclpy.lifecycle import LifecycleNode                       # type: ignore
from rclpy.lifecycle import State, TransitionCallbackReturn     # type: ignore
from std_msgs.msg import String                                 # type: ignore
from sensor_msgs.msg import CompressedImage                     # type: ignore
from cv_bridge import CvBridge                                  # type: ignore

import cv2

from autorace import detector as dr
from autorace import color_params as cpr


class Intersection(LifecycleNode):
    def __init__(self):
        super().__init__('intersection')
        self.declare_parameter('confirm_frames', 5)     # 방향 확정에 필요한 연속 프레임 수
        self.declare_parameter('hold_sec', 30.0)        # 방향 확정 후 갈림길 통과까지 방향을 유지할 시간
        self.declare_parameter('min_sign_area', dr.MIN_SIGN_AREA)
        self.declare_parameter('image_topic', '/csi_camera_1/compressed')

        self.bridge = CvBridge()
        self.is_active = False
        self.candidate = None
        self.candidate_count = 0
        self.direction = None
        self.hold_timer = None

        self.sub_image = None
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

        self.pub_result = self.create_lifecycle_publisher(CompressedImage, '/detect/image_output/compressed', 1)
        self.pub_mission_state = self.create_lifecycle_publisher(String, '/mission_state', 10)
        self.pub_direction = self.create_lifecycle_publisher(String, '/direction', 10)

        self.sub_image = self.create_subscription(CompressedImage, image_topic, self.image_callback, qos_profile_sensor_data)

        self.get_logger().info('Configuring Complete')
        return TransitionCallbackReturn.SUCCESS


    # Inactive -> Active
    def on_activate(self, state: State):
        self.get_logger().info('Activating...')
        self.candidate = None
        self.candidate_count = 0
        self.direction = None
        self.is_active = True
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
        if self.sub_image is not None:
            self.destroy_subscription(self.sub_image)
            self.sub_image = None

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
        return super().on_shutdown(state)


    def image_callback(self, img):
        if not self.is_active:
            return

        src = self.bridge.compressed_imgmsg_to_cv2(img, "bgr8")

        if self.direction is None:
            self.detect_sign(src)
        self.draw_status(src)

        self.pub_result.publish(self.bridge.cv2_to_compressed_imgmsg(src, 'jpg'))

        cv2.imshow('intersection_cam', src)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            cv2.destroyAllWindows()
            rclpy.shutdown()

    def detect_sign(self, src):
        dst = cv2.GaussianBlur(src, (5, 5), 0)
        hsv = cv2.cvtColor(dst, cv2.COLOR_BGR2HSV)
        blue = cv2.inRange(hsv, cpr.MIN_BLU_SIGN, cpr.MAX_BLU_SIGN)

        signs = dr.detect_arrow_signs(blue, self.min_sign_area)

        for sign in signs:
            x, y, w, h = sign['bbox']
            cv2.rectangle(src, (x, y), (x + w, y + h), (255, 255, 255), 2)
            cv2.putText(src, sign['direction'].upper(), (x, y - 5), cv2.FONT_HERSHEY_DUPLEX, 0.5, (255, 255, 255), 1)

        # 서로 다른 방향이 동시에 보이면 어느 쪽인지 알 수 없으므로 판단하지 않음
        directions = {sign['direction'] for sign in signs}
        self.update_direction(directions.pop() if len(directions) == 1 else None)

    # 카메라 화면 왼쪽 위에 현재 판단 상태를 표시
    def draw_status(self, src):
        if self.direction is not None:
            text, color = f'GO {self.direction.upper()}', (0, 255, 0)
        elif self.candidate is not None:
            text, color = f'{self.candidate.upper()} {self.candidate_count}/{self.confirm_frames}', (0, 255, 255)
        else:
            text, color = 'SEARCHING', (255, 255, 255)

        cv2.putText(src, text, (10, 30), cv2.FONT_HERSHEY_DUPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(src, text, (10, 30), cv2.FONT_HERSHEY_DUPLEX, 0.8, color, 2)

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
