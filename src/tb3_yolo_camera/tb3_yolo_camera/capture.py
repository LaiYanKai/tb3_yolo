import sys
import select
import termios
import tty
import threading
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from pathlib import Path


class Capture(Node):
    def __init__(self):
        super().__init__('capture')
        self._running = True
        self._need_img = False
        self._img_prefix = "img"
        self._img_number = 1

        self.declare_parameter("img_prefix", "img")
        self.declare_parameter("img_number", 1)
        self.declare_parameter("directory", "train_yolo/datasets/yolo_workshop/images")
        self.declare_parameter("topic", "/camera/image_raw/compressed")
        
        self._img_prefix = self.get_parameter("img_prefix").value
        self._img_number = self.get_parameter("img_number").value
        self._directory = self.get_parameter("directory").value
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

        # Save original terminal settings to restore on exit
        self._old_settings = termios.tcgetattr(sys.stdin)

        self.get_logger().info(f'Img Prefix: \033[1;37m{self._img_prefix}\033[0m')
        self.get_logger().info(f'Img Number: \033[1;37m{self._img_number}\033[0m')
        self.get_logger().info(f'Saving to Directory: \033[1;37m{self._directory}\033[0m')
        self.get_logger().info(f'Listening to topic: \033[1;37m{self._topic}\033[0m')
        self.get_logger().info(f'Press \033[1;37m[SPACE]\033[0m to take picture.')
        self.get_logger().info(f'Press \033[1;37m[CTRL+C]\033[0m to exit.')

        # Start non-blocking read loop in a separate thread
        self._thread = threading.Thread(target=self._readLoop, daemon=True)
        self._thread.start()
        

    def _callbackImg(self, msg : CompressedImage):
        if not self._need_img:
            return
        self._need_img = False

        filename = f'{self._img_prefix}{self._img_number:03d}.jpg'
        fpath = Path(self._directory) / filename
        with open(fpath, 'wb') as f:
            f.write(bytes(msg.data))
        self.get_logger().info(f"\033[1;32m{filename}\033[0m saved.")
        self._img_number += 1

    def _readLoop(self):
        try:
            tty.setcbreak(sys.stdin.fileno())
            while self._running and rclpy.ok():
                # Poll stdin with a 0.1s timeout (non-blocking)
                rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
                if rlist:
                    key = sys.stdin.read(1)

                    if key == ' ':
                        self.get_logger().info(f'[SPACE] pressed. Saving next image.')
                        self._need_img = True
        finally:
            self._restoreTerminal()

    def _restoreTerminal(self):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._old_settings)

    def stopNode(self):
        self._running = False
        self._restoreTerminal()

def main(args=None):
    rclpy.init(args=args)
    node = Capture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stopNode()


if __name__ == '__main__':
    main()