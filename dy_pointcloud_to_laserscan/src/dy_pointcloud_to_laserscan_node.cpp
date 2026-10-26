/*
 * 基于 pointcloud_to_laserscan_node.cpp 修改, 增加强度过滤
 * 原始作者: Paul Bovbel, Copyright (c) 2010-2012, Willow Garage, Inc.
 */
#include "dy_pointcloud_to_laserscan/dy_pointcloud_to_laserscan_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "tf2_ros/create_timer_ros.h"

namespace dy_pointcloud_to_laserscan
{

DyPointCloudToLaserScanNode::DyPointCloudToLaserScanNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("dy_pointcloud_to_laserscan", options)
{
  target_frame_     = this->declare_parameter("target_frame", "");
  tolerance_        = this->declare_parameter("transform_tolerance", 0.01);
  input_queue_size_ = this->declare_parameter("queue_size",
      static_cast<int>(std::thread::hardware_concurrency()));
  min_height_       = this->declare_parameter("min_height",
      std::numeric_limits<double>::lowest());
  max_height_       = this->declare_parameter("max_height",
      std::numeric_limits<double>::max());
  angle_min_        = this->declare_parameter("angle_min", -M_PI);
  angle_max_        = this->declare_parameter("angle_max", M_PI);
  angle_increment_  = this->declare_parameter("angle_increment", M_PI / 180.0);
  scan_time_        = this->declare_parameter("scan_time", 1.0 / 30.0);
  range_min_        = this->declare_parameter("range_min", 0.0);
  range_max_        = this->declare_parameter("range_max",
      std::numeric_limits<double>::max());
  inf_epsilon_      = this->declare_parameter("inf_epsilon", 1.0);
  use_inf_          = this->declare_parameter("use_inf", true);

  // ===== 新增: 强度过滤参数 =====
  int_min_ = this->declare_parameter("intensity_min", 0.0);
  int_max_ = this->declare_parameter("intensity_max",
      std::numeric_limits<double>::max());
  // =============================

  // ===== 新增: 近距离离群小点过滤参数 =====
  // 原理：噪点是"近距离(< noise_range_max) 且 连续段很短"的小点/小簇；
  //       真实障碍物是连续弧段（几十上百个点）。因此剔除近距离且段长过短的簇。
  noise_enable_        = this->declare_parameter("noise_enable", false);   // 是否启用过滤
  noise_range_max_     = this->declare_parameter("noise_range_max", 0.4);  // 近距离阈值（米）
  noise_neighbor_gap_  = this->declare_parameter("noise_neighbor_gap", 0.3); // 相邻点距离差阈值（米），决定是否属于同一连续段
  noise_min_segment_   = this->declare_parameter("noise_min_segment", 5);   // 最小连续段长度（点数），段长<=此值的整段剔除
  // ======================================

  pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS());

  using std::placeholders::_1;
  if (!target_frame_.empty()) {
    tf2_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
      this->get_node_base_interface(), this->get_node_timers_interface());
    tf2_->setCreateTimerInterface(timer_interface);
    tf2_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf2_);
    message_filter_ =
      std::make_unique<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>>(
        sub_, *tf2_, target_frame_, input_queue_size_,
        this->get_node_logging_interface(),
        this->get_node_clock_interface());
    message_filter_->registerCallback(
      std::bind(&DyPointCloudToLaserScanNode::cloudCallback, this, _1));
  } else {
    sub_.registerCallback(
      std::bind(&DyPointCloudToLaserScanNode::cloudCallback, this, _1));
  }

  subscription_listener_thread_ = std::thread(
    std::bind(&DyPointCloudToLaserScanNode::subscriptionListenerThreadLoop,
              this));

  RCLCPP_INFO(get_logger(),
    "dy_pointcloud_to_laserscan: intensity filter [%.0f, %.0f]",
    int_min_, int_max_);
  RCLCPP_INFO(get_logger(),
    "dy_pointcloud_to_laserscan: noise(离群小簇) filter enable=%s, "
    "range_max=%.2fm, neighbor_gap=%.2fm, min_segment=%d",
    noise_enable_ ? "true" : "false",
    noise_range_max_, noise_neighbor_gap_, noise_min_segment_);
}

DyPointCloudToLaserScanNode::~DyPointCloudToLaserScanNode()
{
  alive_.store(false);
  subscription_listener_thread_.join();
}

void DyPointCloudToLaserScanNode::subscriptionListenerThreadLoop()
{
  rclcpp::Context::SharedPtr context =
    this->get_node_base_interface()->get_context();
  const std::chrono::milliseconds timeout(100);

  while (rclcpp::ok(context) && alive_.load()) {
    int count = pub_->get_subscription_count() +
                pub_->get_intra_process_subscription_count();
    if (count > 0) {
      if (!sub_.getSubscriber()) {
        RCLCPP_INFO(get_logger(),
          "Got subscriber, subscribing to pointcloud");
        rclcpp::SensorDataQoS qos;
        qos.keep_last(input_queue_size_);
        sub_.subscribe(this, "cloud_in", qos.get_rmw_qos_profile());
      }
    } else if (sub_.getSubscriber()) {
      RCLCPP_INFO(get_logger(),
        "No subscribers, unsubscribing from pointcloud");
      sub_.unsubscribe();
    }
    rclcpp::Event::SharedPtr event = this->get_graph_event();
    this->wait_for_graph_change(event, timeout);
  }
  sub_.unsubscribe();
}

void DyPointCloudToLaserScanNode::cloudCallback(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg)
{
  auto scan_msg = std::make_unique<sensor_msgs::msg::LaserScan>();
  scan_msg->header = cloud_msg->header;
  if (!target_frame_.empty())
    scan_msg->header.frame_id = target_frame_;

  scan_msg->angle_min       = angle_min_;
  scan_msg->angle_max       = angle_max_;
  scan_msg->angle_increment = angle_increment_;
  scan_msg->time_increment  = 0.0;
  scan_msg->scan_time       = scan_time_;
  scan_msg->range_min       = range_min_;
  scan_msg->range_max       = range_max_;

  uint32_t ranges_size = std::ceil(
    (scan_msg->angle_max - scan_msg->angle_min) / scan_msg->angle_increment);

  if (use_inf_)
    scan_msg->ranges.assign(ranges_size, std::numeric_limits<float>::infinity());
  else
    scan_msg->ranges.assign(ranges_size, scan_msg->range_max + inf_epsilon_);

  // TF transform
  if (scan_msg->header.frame_id != cloud_msg->header.frame_id) {
    try {
      auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
      tf2_->transform(*cloud_msg, *cloud, target_frame_,
                      tf2::durationFromSec(tolerance_));
      cloud_msg = cloud;
    } catch (tf2::TransformException & ex) {
      RCLCPP_ERROR_STREAM(get_logger(), "Transform failure: " << ex.what());
      return;
    }
  }

  // ===== 检查是否有 intensity 字段 =====
  bool has_intensity = false;
  for (const auto &f : cloud_msg->fields)
    if (f.name == "intensity") { has_intensity = true; break; }

  auto iter_i = has_intensity
    ? std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(
        *cloud_msg, "intensity")
    : nullptr;
  // =====================================

  // iterate points
  for (sensor_msgs::PointCloud2ConstIterator<float>
        iter_x(*cloud_msg, "x"),
        iter_y(*cloud_msg, "y"),
        iter_z(*cloud_msg, "z");
       iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    if (has_intensity) ++(*iter_i);

    if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z))
      continue;

    if (*iter_z > max_height_ || *iter_z < min_height_)
      continue;

    // ===== 新增: 强度过滤 =====
    if (has_intensity) {
      float intens = **iter_i;
      if (intens < int_min_ || intens > int_max_) continue;
    }
    // ==========================

    double range = std::hypot(*iter_x, *iter_y);
    if (range < range_min_) continue;
    if (range > range_max_) continue;

    double angle = std::atan2(*iter_y, *iter_x);
    if (angle < scan_msg->angle_min || angle > scan_msg->angle_max)
      continue;

    int index = (angle - scan_msg->angle_min) / scan_msg->angle_increment;
    if (range < scan_msg->ranges[index])
      scan_msg->ranges[index] = range;
  }

  // ===== 新增: 近距离离群小点/小簇过滤（后处理） =====
  // 原理：噪点是"近距离 + 连续段很短"的小点/小簇，真实障碍是连续弧段（长段）。
  // 做法：先找所有近距离有效点，把相邻(距离差<=noise_neighbor_gap)的点组成连续段，
  //       若某段点数<=noise_min_segment，判定为离群噪点簇，整段剔除。
  if (noise_enable_) {
    // 定义"无效值"：use_inf 时无效为 +inf；否则无效为 range_max + inf_epsilon_
    auto is_invalid = [&](float r) {
      if (use_inf_) {
        return std::isinf(r);
      } else {
        return r >= scan_msg->range_max + inf_epsilon_;
      }
    };

    // 标记每个 index 是否"近距离有效点"（需被考虑是否离群）
    std::vector<bool> candidate(scan_msg->ranges.size(), false);
    for (int i = 0; i < static_cast<int>(scan_msg->ranges.size()); ++i) {
      float r = scan_msg->ranges[i];
      if (!is_invalid(r) && r <= noise_range_max_)
        candidate[i] = true;
    }

    // 遍历，把相邻的 candidate 组成连续段（index 相邻 且 距离差<=noise_neighbor_gap）
    int n = static_cast<int>(scan_msg->ranges.size());
    int i = 0;
    while (i < n) {
      if (!candidate[i]) { ++i; continue; }

      // 找到从 i 开始的连续段 [start, end]
      int start = i;
      int end = i;
      while (end + 1 < n && candidate[end + 1] &&
             std::fabs(scan_msg->ranges[end + 1] - scan_msg->ranges[end])
               <= noise_neighbor_gap_) {
        ++end;
      }

      int seg_len = end - start + 1;
      // 段长 <= 阈值 -> 判定为离群噪点簇，整段剔除（设为无效）
      if (seg_len <= noise_min_segment_) {
        for (int k = start; k <= end; ++k) {
          scan_msg->ranges[k] = use_inf_
            ? std::numeric_limits<float>::infinity()
            : static_cast<float>(scan_msg->range_max + inf_epsilon_);
        }
      }

      i = end + 1;
    }
  }
  // =============================================

  pub_->publish(std::move(scan_msg));
}

}  // namespace dy_pointcloud_to_laserscan

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(dy_pointcloud_to_laserscan::DyPointCloudToLaserScanNode)
