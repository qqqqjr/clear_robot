/*
 * 基于 pointcloud_to_laserscan 修改, 增加强度过滤
 * 原始版权: Copyright (c) 2010-2012, Willow Garage, Inc.
 */
#ifndef DY_POINTCLOUD_TO_LASERSCAN__DY_POINTCLOUD_TO_LASERSCAN_NODE_HPP_
#define DY_POINTCLOUD_TO_LASERSCAN__DY_POINTCLOUD_TO_LASERSCAN_NODE_HPP_

#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>
#include <message_filters/subscriber.h>

namespace dy_pointcloud_to_laserscan
{

class DyPointCloudToLaserScanNode : public rclcpp::Node
{
public:
  explicit DyPointCloudToLaserScanNode(const rclcpp::NodeOptions & options);
  ~DyPointCloudToLaserScanNode();

private:
  void subscriptionListenerThreadLoop();
  void cloudCallback(sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg);

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  message_filters::Subscriber<sensor_msgs::msg::PointCloud2> sub_;

  std::unique_ptr<tf2_ros::Buffer> tf2_;
  std::unique_ptr<tf2_ros::TransformListener> tf2_listener_;
  std::unique_ptr<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>> message_filter_;

  std::string target_frame_;
  double tolerance_;
  int input_queue_size_;
  double min_height_, max_height_;
  double angle_min_, angle_max_, angle_increment_;
  double scan_time_, range_min_, range_max_, inf_epsilon_;
  bool use_inf_;

  // ===== 新增: 强度过滤 =====
  double int_min_, int_max_;
  // ==========================

  // ===== 新增: 近距离离群小点/小簇过滤 =====
  bool noise_enable_;             // 是否启用过滤
  double noise_range_max_;        // 近距离阈值（米），只处理此距离内的点
  double noise_neighbor_gap_;     // 相邻点距离差阈值（米），决定是否属于同一连续段
  int noise_min_segment_;         // 最小连续段长度（点数），段长<=此值的整段剔除
  // =================================

  std::thread subscription_listener_thread_;
  std::atomic<bool> alive_{true};
};

}  // namespace dy_pointcloud_to_laserscan

#endif  // DY_POINTCLOUD_TO_LASERSCAN__DY_POINTCLOUD_TO_LASERSCAN_NODE_HPP_
