/**
 * reflector_injector.cpp - C++ 反光板注入节点
 *
 * 订阅 /scan 和 /rslidar_points，原生 sensor_msgs 提取反光板，发布 /scan2 /scan3。
 * 零外部依赖（仅 rclcpp + sensor_msgs），< 1ms/帧。
 */
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

using LaserScan = sensor_msgs::msg::LaserScan;
using PointCloud2 = sensor_msgs::msg::PointCloud2;

class ReflectorInjector : public rclcpp::Node {
public:
  ReflectorInjector() : Node("reflector_injector") {
    declare_parameter("reflector_min_height", -0.08);
    declare_parameter("reflector_max_height",  0.08);
    declare_parameter("intensity_min",        80.0);
    declare_parameter("intensity_max",       255.0);
    declare_parameter("smear",                 2);

    ref_min_h_ = get_parameter("reflector_min_height").as_double();
    ref_max_h_ = get_parameter("reflector_max_height").as_double();
    int_min_   = get_parameter("intensity_min").as_double();
    int_max_   = get_parameter("intensity_max").as_double();
    smear_     = get_parameter("smear").as_int();

    scan_sub_  = create_subscription<LaserScan>(
        "/scan", 10,
        [this](LaserScan::ConstSharedPtr m) { latest_scan_ = m; });

    cloud_sub_ = create_subscription<PointCloud2>(
        "/rslidar_points", rclcpp::SensorDataQoS(),
        std::bind(&ReflectorInjector::cloud_cb, this, std::placeholders::_1));

    pub2_ = create_publisher<LaserScan>("/scan2", rclcpp::QoS(10).reliable());
    pub3_ = create_publisher<LaserScan>("/scan3", rclcpp::QoS(10).reliable());

    RCLCPP_INFO(get_logger(),
        "reflector_injector C++: smear=%d h[%.2f,%.2f] I[%.0f,%.0f]",
        smear_, ref_min_h_, ref_max_h_, int_min_, int_max_);
  }

private:
  struct Pt { float x, y, z, intens; };

  void cloud_cb(const PointCloud2::ConstSharedPtr msg) {
    if (!latest_scan_) return;
    const auto &scan = *latest_scan_;
    const int n = static_cast<int>(scan.ranges.size());
    if (n == 0) return;

    const float a_min = scan.angle_min;
    const float a_max = scan.angle_max;
    const float a_inc = scan.angle_increment;
    const float r_min = scan.range_min;
    const float r_max = scan.range_max;

    // ---------- 收集反光板候选 ----------
    std::vector<Pt> candidates;
    candidates.reserve(16384);

    bool has_intensity = false;
    for (const auto &f : msg->fields)
      if (f.name == "intensity") { has_intensity = true; break; }

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");
    auto it_i = has_intensity
        ? std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(*msg, "intensity")
        : nullptr;

    size_t total = 0;
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      ++total;
      if (has_intensity) ++(*it_i);
      float z = *it_z;
      if (z < ref_min_h_ || z > ref_max_h_) continue;
      float intens = it_i ? **it_i : 255.0f;
      if (intens < int_min_ || intens > int_max_) continue;
      candidates.push_back({*it_x, *it_y, *it_z, intens});
    }

    if (candidates.empty()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
          "反光板: 总%zu→高筛后0", total);
      publish_passthrough(scan);
      return;
    }

    // ---------- 投影 + 注入 + 膨胀 ----------
    std::vector<float> merged(scan.ranges.begin(), scan.ranges.end());
    int injected = 0;

    for (const auto &pt : candidates) {
      float r = std::sqrt(pt.x * pt.x + pt.y * pt.y);
      if (r < r_min || r > r_max) continue;
      float ang = std::atan2(pt.y, pt.x);
      if (ang < a_min || ang > a_max) continue;

      int idx = static_cast<int>(std::round((ang - a_min) / a_inc));
      if (idx < 0 || idx >= n) continue;

      for (int j = -smear_; j <= smear_; ++j) {
        int k = idx + j;
        if (k < 0 || k >= n) continue;
        float d = r / std::cos(j * a_inc);
        if (!std::isfinite(merged[k]) || d < merged[k]) {
          merged[k] = d;
          ++injected;
        }
      }
    }

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
        "反光板: 总%zu→候选%zu→注入%d",
        total, candidates.size(), injected);

    // /scan2
    auto out = std::make_unique<LaserScan>();
    out->header = scan.header;
    out->angle_min = a_min; out->angle_max = a_max;
    out->angle_increment = a_inc;
    out->time_increment = scan.time_increment;
    out->scan_time = scan.scan_time;
    out->range_min = r_min; out->range_max = r_max;
    out->ranges = merged;
    out->intensities.assign(n, 0.0f);
    pub2_->publish(std::move(out));

    // /scan3: 仅反光板
    auto out3 = std::make_unique<LaserScan>();
    out3->header = scan.header;
    out3->angle_min = a_min; out3->angle_max = a_max;
    out3->angle_increment = a_inc;
    out3->time_increment = scan.time_increment;
    out3->scan_time = scan.scan_time;
    out3->range_min = r_min; out3->range_max = r_max;
    out3->ranges.assign(n, 0.0f);
    for (int i = 0; i < n; ++i)
      if (merged[i] != scan.ranges[i] && std::isfinite(merged[i]))
        out3->ranges[i] = merged[i];
    out3->intensities.assign(n, 0.0f);
    pub3_->publish(std::move(out3));
  }

  void publish_passthrough(const LaserScan &scan) {
    pub2_->publish(std::make_unique<LaserScan>(scan));
    auto out3 = std::make_unique<LaserScan>(scan);
    out3->ranges.assign(scan.ranges.size(), 0.0f);
    pub3_->publish(std::move(out3));
  }

  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<LaserScan>::SharedPtr pub2_, pub3_;
  LaserScan::ConstSharedPtr latest_scan_;

  double ref_min_h_, ref_max_h_, int_min_, int_max_;
  int smear_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ReflectorInjector>());
  rclcpp::shutdown();
  return 0;
}
