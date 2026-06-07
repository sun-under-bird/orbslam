#pragma once

#include <memory>
#include <string>

#include <Eigen/Core>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace ORB_SLAM3
{
class System;
}  // namespace ORB_SLAM3

namespace d435i_orbslam3
{

// RGB-D SLAM 节点：同步 D435i 彩色图和对齐深度图，并把每帧送入 ORB-SLAM3。
class RgbdSlamNode : public rclcpp::Node
{
public:
  explicit RgbdSlamNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~RgbdSlamNode() override;

private:
  using ImageMsg = sensor_msgs::msg::Image;
  using ImageSyncPolicy = message_filters::sync_policies::ApproximateTime<ImageMsg, ImageMsg>;

  // 读取 ROS 参数并检查关键文件路径，避免节点启动后才暴露配置错误。
  void loadParameters();

  // 创建 ORB-SLAM3 系统对象；构造失败时直接抛出异常，方便 launch 日志定位。
  void createSlamSystem();

  // 初始化图像订阅、时间同步器、位姿发布器和 TF 广播器。
  void createRosInterfaces();

  // 处理一组同步后的 RGB-D 图像，输出相机在 map 坐标系下的位姿。
  void rgbdCallback(const ImageMsg::ConstSharedPtr & rgb_msg, const ImageMsg::ConstSharedPtr & depth_msg);

  // 将 ORB-SLAM3 返回的 Tcw 变换转换为 ROS 位姿消息；Tcw 表示世界到相机，需要先求逆。
  geometry_msgs::msg::PoseStamped makePoseMsg(
    const builtin_interfaces::msg::Time & stamp,
    const std::string & frame_id,
    const Eigen::Matrix4f & t_cw) const;

  // 发布 Pose、Path 和可选 TF，便于 RViz/Nav2/后续节点直接使用。
  void publishPose(const geometry_msgs::msg::PoseStamped & pose_msg);

  // 关闭 ORB-SLAM3，并按需保存 TUM 格式轨迹。
  void shutdownSlam();

  std::string vocabulary_file_;
  std::string settings_file_;
  std::string rgb_topic_;
  std::string depth_topic_;
  std::string rgb_encoding_;
  std::string map_frame_id_;
  std::string camera_frame_id_;
  std::string trajectory_file_;
  bool publish_tf_{true};
  bool use_viewer_{false};
  bool save_trajectory_on_shutdown_{true};
  int sync_queue_size_{10};
  double max_time_diff_sec_{0.03};

  std::unique_ptr<ORB_SLAM3::System> slam_;
  bool slam_shutdown_{false};

  message_filters::Subscriber<ImageMsg> rgb_sub_;
  message_filters::Subscriber<ImageMsg> depth_sub_;
  std::shared_ptr<message_filters::Synchronizer<ImageSyncPolicy>> sync_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  nav_msgs::msg::Path path_msg_;
};

}  // namespace d435i_orbslam3
