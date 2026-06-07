#!/usr/bin/env python3
"""从 D435i CameraInfo 自动生成 ORB-SLAM3 RGB-D 配置文件。"""

import argparse
import pathlib
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo


def parse_args():
    """解析命令行参数，允许用户指定 CameraInfo 话题和输出文件路径。"""
    parser = argparse.ArgumentParser(
        description="从 RealSense D435i color/camera_info 生成 ORB-SLAM3 RGB-D YAML 配置。"
    )
    parser.add_argument(
        "--camera-info-topic",
        default="/camera/camera/color/camera_info",
        help="彩色相机 CameraInfo 话题。",
    )
    parser.add_argument(
        "--output",
        default=str(pathlib.Path.home() / "d435i_rgbd_orbslam3.yaml"),
        help="输出的 ORB-SLAM3 配置文件路径。",
    )
    parser.add_argument(
        "--depth-factor",
        type=float,
        default=1000.0,
        help="深度图缩放系数；D435i Z16 深度通常用 1000.0。",
    )
    parser.add_argument(
        "--camera-rgb",
        type=int,
        choices=[0, 1],
        default=1,
        help="图像是否按 RGB 输入 ORB-SLAM3；RealSense color/image_raw 通常为 1。",
    )
    parser.add_argument("--fps", type=float, default=30.0, help="写入配置的相机帧率。")
    parser.add_argument("--timeout", type=float, default=10.0, help="等待 CameraInfo 的超时时间。")
    return parser.parse_args()


class CameraInfoGrabber(Node):
    """订阅一次 CameraInfo，拿到 D435i 实际内参后退出。"""

    def __init__(self, topic):
        super().__init__("d435i_camera_info_grabber")
        self.camera_info = None
        self.subscription = self.create_subscription(CameraInfo, topic, self._callback, 10)

    def _callback(self, msg):
        """保存第一条 CameraInfo；相机内参稳定，不需要连续采样。"""
        self.camera_info = msg


def get_distortion_value(values, index):
    """安全读取畸变参数；某些相机模型不会提供完整的 5 个参数。"""
    return values[index] if len(values) > index else 0.0


def build_orbslam3_yaml(msg, depth_factor, camera_rgb, fps):
    """把 ROS CameraInfo 转换成 ORB-SLAM3 OpenCV FileStorage 能读取的 YAML 文本。"""
    fx = msg.k[0]
    fy = msg.k[4]
    cx = msg.k[2]
    cy = msg.k[5]
    d = list(msg.d)

    return f"""%YAML:1.0

# 由 scripts/write_d435i_orbslam3_settings.py 自动生成。
# 输入来源：{msg.header.frame_id} 的 CameraInfo。

File.version: "1.0"
Camera.type: "PinHole"

Camera.fx: {fx:.10f}
Camera.fy: {fy:.10f}
Camera.cx: {cx:.10f}
Camera.cy: {cy:.10f}

Camera.k1: {get_distortion_value(d, 0):.10f}
Camera.k2: {get_distortion_value(d, 1):.10f}
Camera.p1: {get_distortion_value(d, 2):.10f}
Camera.p2: {get_distortion_value(d, 3):.10f}
Camera.k3: {get_distortion_value(d, 4):.10f}

Camera.width: {msg.width}
Camera.height: {msg.height}
Camera.fps: {fps:.2f}
Camera.RGB: {camera_rgb}

RGBD.DepthMapFactor: {depth_factor:.6f}
DepthMapFactor: {depth_factor:.6f}

ORBextractor.nFeatures: 1000
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7

ThDepth: 4.0

Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1.0
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -1.8
Viewer.ViewpointF: 500.0
"""


def main():
    """等待 D435i CameraInfo 并写出配置文件。"""
    args = parse_args()
    output_path = pathlib.Path(args.output).expanduser()
    output_path.parent.mkdir(parents=True, exist_ok=True)

    rclpy.init()
    node = CameraInfoGrabber(args.camera_info_topic)

    deadline = time.monotonic() + args.timeout
    while rclpy.ok() and node.camera_info is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)

    if node.camera_info is None:
        node.destroy_node()
        rclpy.shutdown()
        print(f"超时：没有收到 CameraInfo 话题 {args.camera_info_topic}", file=sys.stderr)
        return 1

    yaml_text = build_orbslam3_yaml(
        node.camera_info,
        depth_factor=args.depth_factor,
        camera_rgb=args.camera_rgb,
        fps=args.fps,
    )
    output_path.write_text(yaml_text, encoding="utf-8")

    print(f"已写入 ORB-SLAM3 配置: {output_path}")
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
