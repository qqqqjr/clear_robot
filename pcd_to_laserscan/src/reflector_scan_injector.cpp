/**
 * reflector_scan_injector (v2: 点云高亮点融合进 scan)
 *
 * 订阅:
 *   - /scan                   : 基础 2D 扫描(来自 pointcloud_to_laserscan)
 *   - /tanwaylidar_pointcloud : 3D 雷达点云
 *
 * 处理:
 *   1. 对点云做强度过滤(近处高阈值 / 远处低阈值) -> 高亮反光点
 *      (与 detector 的 /reflector_raw_high_intensity 同一逻辑, 但不再聚类/判板)
 *   2. 把高亮点投影到 2D(雷达系 x,y -> 角度 bin, 距离 = hypot(x,y))
 *   3. 融合进 /scan: 高亮点所在 bin 的距离覆盖/补充进 scan(取更近者)
 *   4. 发布 /scan_reflector(即 scan1) 给 AMCL
 *
 * 不做柱子、不判断反光板、直接转发融合。
 */
#include <cmath>
#include <limits>
#include <vector>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

using LaserScan = sensor_msgs::msg::LaserScan;
using PointCloud2 = sensor_msgs::msg::PointCloud2;

class ReflectorScanInjector : public rclcpp::Node {
public:
    ReflectorScanInjector() : Node("reflector_scan_injector") {
        declare_parameter("scan_topic", std::string("/scan"));
        declare_parameter("cloud_topic", std::string("/tanwaylidar_pointcloud"));
        declare_parameter("out_topic", std::string("/scan_reflector"));
        declare_parameter("dist_near", 1.8);
        declare_parameter("dist_far", 12.0);
        declare_parameter("i_th_near", 150.0);
        declare_parameter("i_th_far", 120.0);
        declare_parameter("max_intensity", 255.0);

        scan_topic_  = get_parameter("scan_topic").as_string();
        cloud_topic_ = get_parameter("cloud_topic").as_string();
        out_topic_   = get_parameter("out_topic").as_string();
        dist_near_   = get_parameter("dist_near").as_double();
        dist_far_    = get_parameter("dist_far").as_double();
        i_th_near_   = get_parameter("i_th_near").as_double();
        i_th_far_    = get_parameter("i_th_far").as_double();
        i_max_       = get_parameter("max_intensity").as_double();

        // 用 SensorDataQoS(BEST_EFFORT) 匹配激光/点云上游,
        // 否则与上游 RELIABILITY 策略冲突, 收不到 /scan、自然不发 /scan_reflector
        rclcpp::QoS qos = rclcpp::SensorDataQoS().keep_last(1);
        scan_sub_ = create_subscription<LaserScan>(
            scan_topic_, qos,
            std::bind(&ReflectorScanInjector::on_scan, this, std::placeholders::_1));
        cloud_sub_ = create_subscription<PointCloud2>(
            cloud_topic_, qos,
            std::bind(&ReflectorScanInjector::on_cloud, this, std::placeholders::_1));
        pub_ = create_publisher<LaserScan>(out_topic_, qos);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        RCLCPP_INFO(get_logger(),
            "reflector_scan_injector(v2): 订阅[%s]+[%s] 融合高亮点 -> 发布[%s] "
            "(I_th near=%.0f far=%.0f @d[%.1f,%.1f] Imax=%.0f)",
            scan_topic_.c_str(), cloud_topic_.c_str(), out_topic_.c_str(),
            i_th_near_, i_th_far_, dist_near_, dist_far_, i_max_);
    }

private:
    // 按距离返回强度阈值(近处高、远处低, 线性插值)
    float i_th(float r) const {
        if (r <= dist_near_) return static_cast<float>(i_th_near_);
        if (r >= dist_far_)  return static_cast<float>(i_th_far_);
        float t = (r - dist_near_) / (dist_far_ - dist_near_);
        return static_cast<float>(i_th_near_ + t * (i_th_far_ - i_th_near_));
    }

    void on_scan(const LaserScan::ConstSharedPtr msg) {
        latest_scan_ = msg;  // 缓存底图
    }

    void on_cloud(const PointCloud2::ConstSharedPtr msg) {
        if (!latest_scan_) return;  // 还没拿到 scan 底图
        const auto& scan = *latest_scan_;

        // 把点云变换到 scan 的 frame(若两者 frame 相同则为 identity)
        PointCloud2 cloud_tf;
        try {
            tf_buffer_->transform(*msg, cloud_tf, scan.header.frame_id,
                                  tf2::durationFromSec(0.1));
        } catch (const tf2::TransformException& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                "TF失败(点云->%s): %s", scan.header.frame_id.c_str(), e.what());
            return;
        }

        const int n = static_cast<int>(scan.ranges.size());
        const double a_min = scan.angle_min;
        const double a_inc = scan.angle_increment;
        const double r_min = scan.range_min;
        const double r_max = scan.range_max;
        if (a_inc <= 0 || n == 0) return;

        // 每个 bin 取高亮点的最近距离
        std::vector<float> hi_ranges(n, std::numeric_limits<float>::infinity());

        sensor_msgs::PointCloud2ConstIterator<float> it_x(cloud_tf, "x");
        sensor_msgs::PointCloud2ConstIterator<float> it_y(cloud_tf, "y");
        sensor_msgs::PointCloud2ConstIterator<float> it_i(cloud_tf, "intensity");
        for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_i) {
            float x = *it_x, y = *it_y, inten = *it_i;
            float r = std::sqrt(x * x + y * y);
            if (r < r_min || r > r_max) continue;
            if (inten < i_th(r) || inten > i_max_) continue;  // 强度过滤
            double ang = std::atan2(y, x);
            int bin = static_cast<int>(std::round((ang - a_min) / a_inc));
            if (bin < 0 || bin >= n) continue;
            if (r < hi_ranges[bin]) hi_ranges[bin] = r;
        }

        // 融合: 高亮点距离覆盖/补充进 scan(取更近者), 其余 bin 保持原 scan
        auto out = scan;
        out.header.stamp = msg->header.stamp;  // 用点云时间戳
        int n_inj = 0;
        for (int i = 0; i < n; ++i) {
            if (std::isfinite(hi_ranges[i])) {
                if (!std::isfinite(scan.ranges[i]) || hi_ranges[i] < scan.ranges[i])
                    out.ranges[i] = hi_ranges[i];
                ++n_inj;
            }
        }
        if (n_inj > 0)
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                "融合 %d 个高亮 bin 进 scan", n_inj);

        pub_->publish(out);
    }

    std::string scan_topic_, cloud_topic_, out_topic_;
    double dist_near_, dist_far_, i_th_near_, i_th_far_, i_max_;
    LaserScan::ConstSharedPtr latest_scan_;
    rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<LaserScan>::SharedPtr pub_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ReflectorScanInjector>());
    rclcpp::shutdown();
    return 0;
}
