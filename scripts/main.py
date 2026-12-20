#!/usr/bin/env python3
"""Node ROS2 utama: odometri + kamera -> Mission -> /cmd_vel."""
import math
import os

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

import config as C
import debug_view
import vision
from mission import Mission
from utils import wrap

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC_SCRIPTS = os.path.abspath(os.path.join(_HERE, '..', '..', '..', '..',
                                             'src', 'asv_vision_navigation', 'scripts'))
OUTPUT_DIR = (os.path.join(_SRC_SCRIPTS, 'output')
              if os.path.isdir(_SRC_SCRIPTS)
              else os.path.join(os.getcwd(), 'output'))

PHOTO_FILES = {'photo_blue': 'foto_biru.png', 'photo_green': 'foto_hijau.png'}


def quat_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class ASVMission(Node):
    def __init__(self):
        super().__init__("asv_mission")
        os.makedirs(OUTPUT_DIR, exist_ok=True)
        os.chdir(OUTPUT_DIR)
        self.get_logger().info(f"Semua file hasil disimpan di: {OUTPUT_DIR}")
        self.bridge = CvBridge()
        self.mission = Mission()
        self.pose = tuple(C.START_POSE)
        self.image = None
        self.view = debug_view.Viewer() if C.SHOW_CAMERA else None

        self.pub = self.create_publisher(Twist, C.TOPIC_CMD_VEL, 1)
        self.create_subscription(Image, C.TOPIC_CAMERA, self.on_image, 1)
        self.create_subscription(Odometry, C.TOPIC_POSE, self.on_pose_odom, 10)
        info_topic = C.TOPIC_CAMERA.rsplit('/', 1)[0] + '/camera_info'
        self.create_subscription(CameraInfo, info_topic, self.on_info, 1)

        self.create_timer(1.0 / 30.0, self.tick)
        self.get_logger().info(f"ASV mission node siap. Pose: Odometry @ {C.TOPIC_POSE}")

    def on_pose_odom(self, msg):
        """Odometri (relatif titik spawn) -> pose dunia."""
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        oyaw = quat_to_yaw(o.x, o.y, o.z, o.w)
        sx, sy, syaw = C.START_POSE
        cs, sn = math.cos(syaw), math.sin(syaw)
        self.pose = (sx + cs * p.x - sn * p.y,
                     sy + sn * p.x + cs * p.y,
                     wrap(syaw + oyaw))

    def on_info(self, msg):
        """Pakai intrinsik kamera asli bila topiknya ada."""
        if msg.k[0] > 0:
            C.CAMERA_FX, C.CAMERA_CX = float(msg.k[0]), float(msg.k[2])
            C.CAMERA_FY, C.CAMERA_CY = float(msg.k[4]), float(msg.k[5])
            C.CAMERA_WIDTH, C.CAMERA_HEIGHT = int(msg.width), int(msg.height)
            C.CAMERA_TILT_DEG = math.degrees(math.atan((C.CAMERA_CY - C.HORIZON_ROW) / C.CAMERA_FY))

    def on_image(self, msg):
        try:
            self.image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"camera: {e}")

    def tick(self):
        if self.image is None:
            self.get_logger().info("menunggu kamera...")
            return

        det = vision.detect(self.image)
        v, w, event = self.mission.update(self.pose, det['blobs'], det['shapes'])

        if self.view:
            self.view.show(self.image, det, self.pose, self.mission.state, self.mission.gates_passed, v, w, event)

        x, y, yaw = self.pose
        self.get_logger().info(
            f"pose=({x:.2f},{y:.2f},{yaw:.2f}) state={self.mission.state:15s} "
            f"v={v:.2f} w={w:.2f} event={event} gates={self.mission.gates_passed}/{C.NUM_GATES}")

        if event == 'done':
            self.pub.publish(Twist())
            rclpy.shutdown()
        elif event in PHOTO_FILES:
            self.pub.publish(Twist())
            cv2.imwrite(PHOTO_FILES[event], self.image)
            self.get_logger().info(f"FOTO {event} disimpan: {PHOTO_FILES[event]}")
        else:
            tw = Twist()
            tw.linear.x, tw.angular.z = float(v), float(w)
            self.pub.publish(tw)


def main():
    rclpy.init()
    node = ASVMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if node.view:
            node.view.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()