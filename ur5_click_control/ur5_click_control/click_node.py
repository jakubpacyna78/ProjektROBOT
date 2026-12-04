import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

WINDOW = 'UR5 click control'


class ClickNode(Node):
    def __init__(self):
        super().__init__('click_node')
        self.pub = self.create_publisher(String, '/control_command', 10)
        self.create_subscription(Image, '/image_raw', self.on_image, 10)
        self.height = 0
        cv2.namedWindow(WINDOW)
        cv2.setMouseCallback(WINDOW, self.on_mouse)

    def on_mouse(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN or self.height == 0:
            return
        cmd = 'up' if y < self.height / 2 else 'down'
        self.pub.publish(String(data=cmd))
        self.get_logger().info(cmd)

    def on_image(self, msg):
        if msg.encoding in ('rgb8', 'bgr8'):
            img = np.frombuffer(msg.data, np.uint8).reshape(
                msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            else:
                img = img.copy()
        elif msg.encoding in ('yuv422_yuy2', 'yuyv'):
            raw = np.frombuffer(msg.data, np.uint8).reshape(
                msg.height, msg.width, 2)
            img = cv2.cvtColor(raw, cv2.COLOR_YUV2BGR_YUY2)
        elif msg.encoding == 'mono8':
            img = np.frombuffer(msg.data, np.uint8).reshape(
                msg.height, msg.width)
            img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        else:
            self.get_logger().warning('Nieobslugiwany format: ' + msg.encoding)
            return
        self.height = msg.height
        mid = msg.height // 2
        cv2.line(img, (0, mid), (msg.width, mid), (0, 255, 0), 1)
        cv2.imshow(WINDOW, img)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = ClickNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
