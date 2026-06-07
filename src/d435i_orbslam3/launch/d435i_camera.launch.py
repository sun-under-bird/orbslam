import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


# 启动 D435i 相机，并发布彩色图、深度图和对齐到彩色相机的深度图。
def generate_launch_description():
    pkg_share = get_package_share_directory("d435i_orbslam3")
    realsense_share = get_package_share_directory("realsense2_camera")
    default_config = os.path.join(pkg_share, "config", "d435i_realsense_rgbd.yaml")

    config_file = LaunchConfiguration("config_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value=default_config,
                description="RealSense D435i RGB-D 参数文件",
            ),

            # RealSense 相机节点：负责 USB 相机连接、图像发布、深度对齐和基础滤波。
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(realsense_share, "launch", "rs_launch.py")
                ),
                launch_arguments={"config_file": config_file}.items(),
            ),
        ]
    )
