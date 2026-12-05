# TODO: Merge to tb3_yolo_camera

import os
import numpy as np

import rclpy
from rclpy.node import Node
import cv_bridge
from ultralytics import YOLO

from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int64MultiArray


class YOLONode(Node):

    def __init__(self):
        super().__init__('tb3_yolo_yolo')
        
        # Handles
        self._cv_bridge = cv_bridge.CvBridge()
        self._sub_image = self.create_subscription(
            CompressedImage, 'camera/image_raw/compressed', self._callback_sub_image, 2)
        self._pub_yolo_img = self.create_publisher(
            CompressedImage, 'yolo/image/compressed', 2)
        self._pub_yolo_result = self.create_publisher(
            Int64MultiArray, 'yolo/result', 2)
        
        # YOLO Model
        # YK: path to model should be a ros parameter
        path_to_model = os.path.join(os.path.expanduser("~"), "tb3_yolo_rbt", "best.pt")  # change to "yolo26n.pt" for default model.
        self.get_logger().info(f"Loading {path_to_model}...")
        self.model_ = YOLO(path_to_model)
        self.get_logger().info(f"Loaded {path_to_model}! \033[1;37mBegin!\033[0m")
        
        # Other states / variables
        self.result = Int64MultiArray()
        self.result.data = [-1, -1]
        
    def _callback_sub_image(self, msg: CompressedImage):
        '''
        Subscriber callback for camera image.

        - Processes the current camera video frame and uses the YOLO model to predict classes on the frame.
        - The predictions are subsequently annotated onto an image, and the image is published into the `yolo/image/compressed` topic.
        - Identifies the image classes and decodes the QR message if it is a QR message.
        '''
        # Predict classes
        image = self._cv_bridge.compressed_imgmsg_to_cv2(msg, 'bgr8') # decompresses the received image
        results = self.model_.predict(image, verbose=False) # there's only one result because only one image is used for prediction
        
        # Publish annotated images
        annotated_img = results[0].plot() # gets the annotated image in numpy form
        msg_yolo_img = self._cv_bridge.cv2_to_compressed_imgmsg(annotated_img) # converts it into compressed image for publishing.
        self._pub_yolo_img.publish(msg_yolo_img) # publish annotated image.

        # Get the predicted classes and their confidence values
        classes = results[0].boxes.cls.cpu().numpy()
        confidence_values = results[0].boxes.conf.cpu().numpy()    

        # Return if no class identified
        if len(classes) == 0:
            # self.result.data = [-1, -1]
            self.result.data = [-1]
        else:

            # If at least one class is identified, get the class that has the highest confidence value
            index_of_best_confidence = np.argmax(confidence_values)
            best_class = int(classes[index_of_best_confidence])

            self.result.data = [best_class]
        
        self._pub_yolo_result.publish(self.result)

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(YOLONode())
    rclpy.shutdown()


if __name__ == '__main__':
    main()