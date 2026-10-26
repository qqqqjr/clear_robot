/**
 * dual_scan_node: 把 3D 点云投影成两层 2D LaserScan 并融合成一条 /scan1
 *
 * 订阅: <cloud_topic> (PointCloud2, 如 /tanwaylidar_pointcloud)
 * 发布: <scan_topic> (默认 /scan1) 融合后的单条 LaserScan
 *
 * 每层投影一次点云:
 *   普通层   : 点在 [min_height, max_height] 内 -> 该角度 bin 取最近距离
 *   反光板层 : 点在 [reflector_min_height, reflector_max_height] 且
 *              强度在 [intensity_min, intensity_max] -> 该角度 bin 取最近距离
 *            (无反光板的方向保持 inf)
 *
 * 融合: 同角度 bin 取更近者 -> 反光板层补上普通层因高度过滤漏掉的反光板回波,
 *       最终只发一条 /scan1 给 AMCL, 同时含墙体障碍 + 反光板柱子。
 */
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

using LaserScan = sensor_msgs::msg::LaserScan;
using PointCloud2 = sensor_msgs::msg::PointCloud2;

class DualScanNode : public rclcpp::Node {
public:
  DualScanNode() : Node("dual_scan_node") {
    // ---------- 第一层: 普通层(与 pointcloud_to_laserscan 参数一致) ----------
    declare_parameter("cloud_topic", std::string("/tanwaylidar_pointcloud"));
    declare_parameter("target_frame", std::string("TP"));
    declare_parameter("transform_tolerance", 0.1);
    declare_parameter("min_height", -0.1);
    declare_parameter("max_height", 0.2);
    declare_parameter("angle_min", -1.5);
    declare_parameter("angle_max", 1.5);
    declare_parameter("angle_increment", 0.0058);
    declare_parameter("scan_time", 0.167);
    declare_parameter("range_min", 0.1);
    declare_parameter("range_max", 200.0);
    declare_parameter("use_inf", true);
    declare_parameter("inf_epsilon", 1.0);

    // ---------- 第二层: 反光板层(近地高度 + 强度过滤) ----------
    declare_parameter("reflector_min_height", -0.08);
    declare_parameter("reflector_max_height", 0.08);
    declare_parameter("intensity_min", 150.0);
    declare_parameter("intensity_max", 255.0);

    // ---------- 输出话题(融合后的单条 scan) ----------
    declare_parameter("scan_topic", std::string("/scan1"));
    // 调试开关: 单独发布纯反光板层(近地+高强度), 用于测试反光板检测, 默认关
    declare_parameter("publish_scantest", false);
    declare_parameter("scantest_topic", std::string("/scantest"));

    cloud_topic_ = get_parameter("cloud_topic").as_string();
    target_frame_ = get_parameter("target_frame").as_string();
    tf_tol_ = get_parameter("transform_tolerance").as_double();
    min_h_ = get_parameter("min_height").as_double();
    max_h_ = get_parameter("max_height").as_double();
    a_min_ = get_parameter("angle_min").as_double();
    a_max_ = get_parameter("angle_max").as_double();
    a_inc_ = get_parameter("angle_increment").as_double();
    scan_time_ = get_parameter("scan_time").as_double();
    r_min_ = get_parameter("range_min").as_double();
    r_max_ = get_parameter("range_max").as_double();
    use_inf_ = get_parameter("use_inf").as_bool();
    inf_eps_ = get_parameter("inf_epsilon").as_double();
    ref_min_h_ = get_parameter("reflector_min_height").as_double();
    ref_max_h_ = get_parameter("reflector_max_height").as_double();
    i_min_ = get_parameter("intensity_min").as_double();
    i_max_ = get_parameter("intensity_max").as_double();
    scan_topic_ = get_parameter("scan_topic").as_string();
    publish_scantest_ = get_parameter("publish_scantest").as_bool();
    scantest_topic_ = get_parameter("scantest_topic").as_string();

    if (a_inc_ <= 0.0) {
      RCLCPP_FATAL(get_logger(), "angle_increment 必须 > 0");
      rclcpp::shutdown();
      return;
    }

    cloud_sub_ = create_subscription<PointCloud2>(
        cloud_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DualScanNode::on_cloud, this, std::placeholders::_1));
    scan_pub_ = create_publisher<LaserScan>(scan_topic_, rclcpp::SensorDataQoS());
    if (publish_scantest_) {
      scantest_pub_ = create_publisher<LaserScan>(scantest_topic_, rclcpp::SensorDataQoS());
      RCLCPP_INFO(get_logger(), "调试: 单独发布反光板层 -> [%s]", scantest_topic_.c_str());
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    RCLCPP_INFO(get_logger(),
        "dual_scan_node: 订阅[%s] -> 融合层[%s] "
        "(普通 h[%.2f,%.2f] 反光 h[%.2f,%.2f] I[%.0f,%.0f] target=%s)",
        cloud_topic_.c_str(), scan_topic_.c_str(),
        min_h_, max_h_, ref_min_h_, ref_max_h_, i_min_, i_max_,
        target_frame_.c_str());
  }

private:
  void on_cloud(const PointCloud2::ConstSharedPtr msg) {
    // ---- 变换到 target_frame ----
    PointCloud2 cloud;
    if (target_frame_.empty() || target_frame_ == msg->header.frame_id) {
      cloud = *msg;
    } else {
      try {
        tf_buffer_->transform(*msg, cloud, target_frame_,
                              tf2::durationFromSec(tf_tol_));
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
            "TF失败(%s): %s", target_frame_.c_str(), e.what());
        return;
      }
    }

    const int n = static_cast<int>(std::ceil((a_max_ - a_min_) / a_inc_)) + 1;
    if (n <= 0) return;

    LaserScan scan, ref;
    for (auto* ls : {&scan, &ref}) {
      // 保留点云原始时间戳，时间对齐由 scan_qos_bridge 完成
      ls->header.stamp = cloud.header.stamp;
      ls->header.frame_id = target_frame_.empty() ? cloud.header.frame_id : target_frame_;
      ls->angle_min = a_min_;
      ls->angle_max = a_max_;
      ls->angle_increment = a_inc_;
      ls->scan_time = scan_time_;
      ls->time_increment = scan_time_ / static_cast<double>(n);
      ls->range_min = r_min_;
      ls->range_max = r_max_;
      ls->ranges.assign(n, std::numeric_limits<float>::infinity());
      ls->intensities.assign(n, 0.0f);
    }

    // ---- 强度字段检查 ----
    bool has_intensity = false;
    for (const auto& f : cloud.fields)
      if (f.name == "intensity") { has_intensity = true; break; }
    if (!has_intensity) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "点云无 intensity 字段, 反光板层退化为近地层");
    }

    sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(cloud, "z");
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> it_i;
    if (has_intensity)
      it_i = std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(cloud, "intensity");

    int ref_hits = 0;
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      float x = *it_x, y = *it_y, z = *it_z;
      float r = std::sqrt(x * x + y * y);
      if (r >= r_min_ && r <= r_max_) {
        double ang = std::atan2(y, x);
        if (ang >= a_min_ && ang <= a_max_) {
          int bin = static_cast<int>(std::round((ang - a_min_) / a_inc_));
          if (bin >= 0 && bin < n) {
            // 普通层: 全高度带
            if (z >= min_h_ && z <= max_h_) {
              if (r < scan.ranges[bin]) scan.ranges[bin] = r;
            }
            // 反光板层: 近地 + 高强度
            if (z >= ref_min_h_ && z <= ref_max_h_) {
              bool ok = true;
              float inten = 1.0f;
              if (has_intensity) {
                inten = **it_i;
                ok = (inten >= i_min_ && inten <= i_max_);
              }
              if (ok && r < ref.ranges[bin]) {
                ref.ranges[bin] = r;
                ref.intensities[bin] = inten;   // 调试: 保留强度便于 rviz 着色
                ++ref_hits;
              }
            }
          }
        }
      }
      if (has_intensity) ++(*it_i);
    }

    // ---- 融合: 反光板层补充/覆盖进普通层, 形成单条 /scan1 ----
    // 同一角度 bin 取更近者(反光板层补上普通层因高度过滤漏掉的反光板回波)
    int merged = 0;
    for (int i = 0; i < n; ++i) {
      if (std::isfinite(ref.ranges[i]) &&
          (!std::isfinite(scan.ranges[i]) || ref.ranges[i] < scan.ranges[i])) {
        scan.ranges[i] = ref.ranges[i];
        ++merged;
      }
    }

    // use_inf 处理: false 时把无限距离填成 range_max+inf_epsilon(被当成无回波)
    if (!use_inf_) {
      float fill = r_max_ + inf_eps_;
      for (auto& rr : scan.ranges) if (!std::isfinite(rr)) rr = fill;
    }

    scan_pub_->publish(scan);
    if (publish_scantest_ && scantest_pub_) scantest_pub_->publish(ref);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "发布融合层 %s(%d bins, 反光板补充 %d)", scan_topic_.c_str(), n, merged);
  }

  std::string cloud_topic_, target_frame_, scan_topic_, scantest_topic_;
  double tf_tol_, min_h_, max_h_, a_min_, a_max_, a_inc_, scan_time_;
  double r_min_, r_max_, inf_eps_, ref_min_h_, ref_max_h_, i_min_, i_max_;
  bool use_inf_;
  bool publish_scantest_;
  rclcpp::Publisher<LaserScan>::SharedPtr scantest_pub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<LaserScan>::SharedPtr scan_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DualScanNode>());
  rclcpp::shutdown();
  return 0;
}
