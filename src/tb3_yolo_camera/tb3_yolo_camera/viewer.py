import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
import cv2
from cv_bridge import CvBridge

class Capture(Node):
    def __init__(self):
        super().__init__('viewer')
        
        self.bridge = CvBridge()

        # Inside listener_callback:
        self.declare_parameter("title", "viewer")
        self.declare_parameter("topic", "/camera/image_raw/compressed")
        
        self._title = self.get_parameter("title").value
        self._topic = self.get_parameter("topic").value

        # subscriber
        qos_profile = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
            )
        self._sub_img = self.create_subscription(
            CompressedImage,
            self._topic,  # Replace with your topic name
            self._callbackImg,
            qos_profile=qos_profile,
        )

    def _callbackImg(self, msg : CompressedImage):
        cv_image = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        cv2.imshow(f'{self._title}', cv_image)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = Capture()
    rclpy.spin(node)


if __name__ == '__main__':
    main()

