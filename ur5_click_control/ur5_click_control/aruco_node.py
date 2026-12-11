import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

WINDOW = 'UR5 aruco control'


def to_bgr(msg):
    if msg.encoding in ('rgb8', 'bgr8'):
        img = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return img.copy()
    if msg.encoding in ('yuv422_yuy2', 'yuyv'):
        raw = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.width, 2)
        return cv2.cvtColor(raw, cv2.COLOR_YUV2BGR_YUY2)
    if msg.encoding == 'mono8':
        img = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.width)
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    return None


def make_detector(dict_name):
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, dict_name))
    if hasattr(aruco, 'ArucoDetector'):
        det = aruco.ArucoDetector(dictionary, aruco.DetectorParameters())
        return det.detectMarkers
    params = aruco.DetectorParameters_create()
    return lambda g: aruco.detectMarkers(g, dictionary, parameters=params)


class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('marker_id', -1)
        self.declare_parameter('dead_zone', 0.05)
        self.declare_parameter('max_rate', 2.0)
        name = self.get_parameter('dictionary').value
        self.detect = make_detector(name)
        self.pub = self.create_publisher(String, '/control_command', 10)
        self.create_subscription(Image, '/image_raw', self.on_image, 10)
        self.last_sent = 0.0
        cv2.namedWindow(WINDOW)

    def on_image(self, msg):
        img = to_bgr(msg)
        if img is None:
            self.get_logger().warning('Nieobslugiwany format: ' + msg.encoding)
            return
        h = img.shape[0]
        mid = h / 2.0
        dead = h * self.get_parameter('dead_zone').value
        want_id = self.get_parameter('marker_id').value

        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detect(gray)

        cmd = None
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
            for c, i in zip(corners, ids.flatten()):
                if want_id >= 0 and int(i) != want_id:
                    continue
                cy = float(c[0][:, 1].mean())
                cv2.circle(img, (int(c[0][:, 0].mean()), int(cy)),
                           5, (0, 0, 255), -1)
                if cy < mid - dead:
                    cmd = 'up'
                elif cy > mid + dead:
                    cmd = 'down'
                break

        now = time.monotonic()
        if cmd and now - self.last_sent >= 1.0 / self.get_parameter(
                'max_rate').value:
            self.pub.publish(String(data=cmd))
            self.last_sent = now

        cv2.line(img, (0, int(mid)), (img.shape[1], int(mid)), (0, 255, 0), 1)
        cv2.putText(img, cmd or '-', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
        cv2.imshow(WINDOW, img)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = ArucoNode()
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
