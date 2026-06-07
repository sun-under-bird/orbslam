import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# 同时启动 D435i 和 ORB-SLAM3 RGB-D 节点。
def generate_launch_description():
    pkg_share = get_package_share_directory("d435i_orbslam3")
    realsense_share = get_package_share_directory("realsense2_camera")

    default_orbslam3_root = os.environ.get(
        "ORB_SLAM3_ROOT_DIR", os.path.expanduser("~/ORB_SLAM3")
    )
    default_vocab = os.path.join(default_orbslam3_root, "Vocabulary", "ORBvoc.txt")
    default_settings = os.path.join(pkg_share, "config", "d435i_rgbd_orbslam3.yaml")
    default_realsense_config = os.path.join(pkg_share, "config", "d435i_realsense_rgbd.yaml")
    default_trajectory = os.path.join(os.path.expanduser("~"), "d435i_orbslam3_rgbd_tum.txt")

    vocabulary_file = LaunchConfiguration("vocabulary_file")
    settings_file = LaunchConfiguration("settings_file")
    realsense_config_file = LaunchConfiguration("realsense_config_file")
    launch_camera = LaunchConfiguration("launch_camera")
    rgb_topic = LaunchConfiguration("rgb_topic")
    depth_topic = LaunchConfiguration("depth_topic")
    map_frame_id = LaunchConfiguration("map_frame_id")
    camera_frame_id = LaunchConfiguration("camera_frame_id")
    use_viewer = LaunchConfiguration("use_viewer")
    publish_tf = LaunchConfiguration("publish_tf")
    trajectory_file = LaunchConfiguration("trajectory_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "launch_camera",
                default_value="true",
                description="是否同时启动 realsense2_camera",
            ),
            DeclareLaunchArgument(
                "realsense_config_file",
                default_value=default_realsense_config,
                description="RealSense D435i RGB-D 参数文件",
            ),
            DeclareLaunchArgument(
                "vocabulary_file",
                default_value=default_vocab,
                description="ORB-SLAM3 Vocabulary/ORBvoc.txt 路径",
            ),
            DeclareLaunchArgument(
                "settings_file",
                default_value=default_settings,
                description="ORB-SLAM3 RGB-D 相机配置文件路径",
            ),
            DeclareLaunchArgument(
                "rgb_topic",
                default_value="/camera/camera/color/image_raw",
                description="D435i 彩色图话题",
            ),
            DeclareLaunchArgument(
                "depth_topic",
                default_value="/camera/camera/aligned_depth_to_color/image_raw",
                description="对齐到彩色相机的深度图话题",
            ),
            DeclareLaunchArgument(
                "map_frame_id",
                default_value="map",
                description="ORB-SLAM3 输出地图坐标系",
            ),
            DeclareLaunchArgument(
                "camera_frame_id",
                default_value="camera_color_optical_frame",
                description="发布 TF 时使用的相机坐标系",
            ),
            DeclareLaunchArgument(
                "use_viewer",
                default_value="false",
                description="是否打开 ORB-SLAM3 Pangolin Viewer；虚拟机中建议保持 false",
            ),
            DeclareLaunchArgument(
                "publish_tf",
                default_value="true",
                description="是否发布 map 到 camera_color_optical_frame 的 TF",
            ),
            DeclareLaunchArgument(
                "trajectory_file",
                default_value=default_trajectory,
                description="节点退出时保存的 TUM 轨迹文件路径；设为空字符串可关闭保存",
            ),

            # RealSense 相机节点：发布 RGB 图和 aligned_depth_to_color 深度图。
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(realsense_share, "launch", "rs_launch.py")
                ),
                launch_arguments={"config_file": realsense_config_file}.items(),
                condition=IfCondition(launch_camera),
            ),

            # ORB-SLAM3 RGB-D 节点：订阅 RGB-D 图像，发布 camera_pose、trajectory 和可选 TF。
            Node(
                package="d435i_orbslam3",
                executable="rgbd_node",
                name="d435i_orbslam3_rgbd",
                output="screen",
                parameters=[
                    {
                        "vocabulary_file": vocabulary_file,
                        "settings_file": settings_file,
                        "rgb_topic": rgb_topic,
                        "depth_topic": depth_topic,
                        "map_frame_id": map_frame_id,
                        "camera_frame_id": camera_frame_id,
                        "use_viewer": use_viewer,
                        "publish_tf": publish_tf,
                        "trajectory_file": trajectory_file,
                    }
                ],
            ),
        ]
    )
