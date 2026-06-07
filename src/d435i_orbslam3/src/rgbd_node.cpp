#include "d435i_orbslam3/rgbd_slam_node.hpp"

#include <chrono>
#include <filesystem>
#include <functional>
#include <stdexcept>

#include <Eigen/Geometry>
#include <System.h>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <opencv2/core.hpp>
#include <sophus/se3.hpp>

namespace d435i_orbslam3
{

namespace
{

// 判断文件是否存在；ORB-SLAM3 词袋和配置文件路径错误时会导致启动失败。
bool fileExists(const std::string & path)
{
  return !path.empty() && std::filesystem::is_regular_file(path);
}

// 从参数读取文件路径时去掉空白，避免复制命令时混入换行或空格。
std::string trim(const std::string & value)
{
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1);
}

}  // namespace

RgbdSlamNode::RgbdSlamNode(const rclcpp::NodeOptions & options)
: Node("d435i_orbslam3_rgbd", options)
{
  loadParameters();
  createSlamSystem();
  createRosInterfaces();
}

RgbdSlamNode::~RgbdSlamNode()
{
  shutdownSlam();
}

void RgbdSlamNode::loadParameters()
{
  vocabulary_file_ = trim(declare_parameter<std::string>("vocabulary_file", ""));
  settings_file_ = trim(declare_parameter<std::string>("settings_file", ""));
  rgb_topic_ = declare_parameter<std::string>("rgb_topic", "/camera/camera/color/image_raw");
  depth_topic_ = declare_parameter<std::string>(
    "depth_topic", "/camera/camera/aligned_depth_to_color/image_raw");
  rgb_encoding_ = declare_parameter<std::string>("rgb_encoding", "rgb8");
  map_frame_id_ = declare_parameter<std::string>("map_frame_id", "map");
  camera_frame_id_ = declare_parameter<std::string>("camera_frame_id", "camera_color_optical_frame");
  trajectory_file_ = trim(declare_parameter<std::string>("trajectory_file", ""));
  publish_tf_ = declare_parameter<bool>("publish_tf", true);
  use_viewer_ = declare_parameter<bool>("use_viewer", false);
  save_trajectory_on_shutdown_ = declare_parameter<bool>("save_trajectory_on_shutdown", true);
  sync_queue_size_ = declare_parameter<int>("sync_queue_size", 10);
  max_time_diff_sec_ = declare_parameter<double>("max_time_diff_sec", 0.03);

  if (!fileExists(vocabulary_file_)) {
    throw std::runtime_error("ORB-SLAM3 词袋文件不存在: " + vocabulary_file_);
  }
  if (!fileExists(settings_file_)) {
    throw std::runtime_error("ORB-SLAM3 RGB-D 配置文件不存在: " + settings_file_);
  }
  if (sync_queue_size_ < 2) {
    RCLCPP_WARN(get_logger(), "sync_queue_size 太小，已自动调整为 2");
    sync_queue_size_ = 2;
  }
}

void RgbdSlamNode::createSlamSystem()
{
  RCLCPP_INFO(get_logger(), "正在加载 ORB-SLAM3 词袋: %s", vocabulary_file_.c_str());
  RCLCPP_INFO(get_logger(), "正在加载 ORB-SLAM3 配置: %s", settings_file_.c_str());

  slam_ = std::make_unique<ORB_SLAM3::System>(
    vocabulary_file_, settings_file_, ORB_SLAM3::System::RGBD, use_viewer_);
}

void RgbdSlamNode::createRosInterfaces()
{
  pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("camera_pose", 10);
  path_pub_ = create_publisher<nav_msgs::msg::Path>("trajectory", 10);
  path_msg_.header.frame_id = map_frame_id_;

  if (publish_tf_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }

  // D435i 图像是传感器流，使用 sensor_data QoS 可以降低实时图像阻塞概率。
  rgb_sub_.subscribe(this, rgb_topic_, rmw_qos_profile_sensor_data);
  depth_sub_.subscribe(this, depth_topic_, rmw_qos_profile_sensor_data);

  sync_ = std::make_shared<message_filters::Synchronizer<ImageSyncPolicy>>(
    ImageSyncPolicy(static_cast<uint32_t>(sync_queue_size_)), rgb_sub_, depth_sub_);
  sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(max_time_diff_sec_));
  sync_->registerCallback(std::bind(&RgbdSlamNode::rgbdCallback, this, std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(get_logger(), "订阅 RGB 图像: %s", rgb_topic_.c_str());
  RCLCPP_INFO(get_logger(), "订阅对齐深度图: %s", depth_topic_.c_str());
}

void RgbdSlamNode::rgbdCallback(
  const ImageMsg::ConstSharedPtr & rgb_msg,
  const ImageMsg::ConstSharedPtr & depth_msg)
{
  cv_bridge::CvImageConstPtr rgb_image;
  cv_bridge::CvImageConstPtr depth_image;

  try {
    // 彩色图默认转为 rgb8；配置文件中的 Camera.RGB 也按 RGB 输入设置为 1。
    rgb_image = cv_bridge::toCvShare(rgb_msg, rgb_encoding_);
    depth_image = cv_bridge::toCvShare(depth_msg);
  } catch (const cv_bridge::Exception & error) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "图像编码转换失败: %s", error.what());
    return;
  }

  if (rgb_image->image.empty() || depth_image->image.empty()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "收到空图像，跳过本帧");
    return;
  }

  const double timestamp = rclcpp::Time(rgb_msg->header.stamp).seconds();

  Sophus::SE3f t_cw;
  try {
    // ORB-SLAM3 的 RGB-D 输入需要彩色图和同一视角下的深度图，所以 launch 中开启了 align_depth。
    t_cw = slam_->TrackRGBD(rgb_image->image, depth_image->image, timestamp);
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "ORB-SLAM3 跟踪失败: %s", error.what());
    return;
  }

  const Eigen::Matrix4f t_cw_matrix = t_cw.matrix();
  if (!t_cw_matrix.allFinite()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "ORB-SLAM3 返回了无效位姿，跳过发布");
    return;
  }

  const auto pose_msg = makePoseMsg(rgb_msg->header.stamp, map_frame_id_, t_cw_matrix);
  publishPose(pose_msg);
}

geometry_msgs::msg::PoseStamped RgbdSlamNode::makePoseMsg(
  const builtin_interfaces::msg::Time & stamp,
  const std::string & frame_id,
  const Eigen::Matrix4f & t_cw) const
{
  const Eigen::Matrix4f t_wc = t_cw.inverse();
  const Eigen::Matrix3f rotation = t_wc.block<3, 3>(0, 0);
  const Eigen::Vector3f translation = t_wc.block<3, 1>(0, 3);
  const Eigen::Quaternionf quaternion(rotation);

  geometry_msgs::msg::PoseStamped pose_msg;
  pose_msg.header.stamp = stamp;
  pose_msg.header.frame_id = frame_id;
  pose_msg.pose.position.x = translation.x();
  pose_msg.pose.position.y = translation.y();
  pose_msg.pose.position.z = translation.z();
  pose_msg.pose.orientation.x = quaternion.x();
  pose_msg.pose.orientation.y = quaternion.y();
  pose_msg.pose.orientation.z = quaternion.z();
  pose_msg.pose.orientation.w = quaternion.w();
  return pose_msg;
}

void RgbdSlamNode::publishPose(const geometry_msgs::msg::PoseStamped & pose_msg)
{
  pose_pub_->publish(pose_msg);

  path_msg_.header.stamp = pose_msg.header.stamp;
  path_msg_.poses.push_back(pose_msg);
  path_pub_->publish(path_msg_);

  if (!publish_tf_ || !tf_broadcaster_) {
    return;
  }

  geometry_msgs::msg::TransformStamped transform_msg;
  transform_msg.header = pose_msg.header;
  transform_msg.child_frame_id = camera_frame_id_;
  transform_msg.transform.translation.x = pose_msg.pose.position.x;
  transform_msg.transform.translation.y = pose_msg.pose.position.y;
  transform_msg.transform.translation.z = pose_msg.pose.position.z;
  transform_msg.transform.rotation = pose_msg.pose.orientation;
  tf_broadcaster_->sendTransform(transform_msg);
}

void RgbdSlamNode::shutdownSlam()
{
  if (!slam_ || slam_shutdown_) {
    return;
  }

  RCLCPP_INFO(get_logger(), "正在关闭 ORB-SLAM3");
  slam_->Shutdown();
  slam_shutdown_ = true;

  if (save_trajectory_on_shutdown_ && !trajectory_file_.empty()) {
    RCLCPP_INFO(get_logger(), "保存 TUM 轨迹: %s", trajectory_file_.c_str());
    slam_->SaveTrajectoryTUM(trajectory_file_);
  }
}

}  // namespace d435i_orbslam3

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<d435i_orbslam3::RgbdSlamNode>();
    rclcpp::spin(node);
    node.reset();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("d435i_orbslam3_rgbd"), "节点启动失败: %s", error.what());
  }

  rclcpp::shutdown();
  return 0;
}
