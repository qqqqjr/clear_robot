/**
 * 反光板检测节点 (C++17)
 *
 * intensity 过滤 → 3D 欧氏聚类(BFS+网格加速) → TF地面过滤 → RVIZ 可视化
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/color_rgba.hpp"

using PointCloud2 = sensor_msgs::msg::PointCloud2;
using PointField = sensor_msgs::msg::PointField;
using Marker = visualization_msgs::msg::Marker;
using MarkerArray = visualization_msgs::msg::MarkerArray;

// ─── 工具：根据字段名从 PointCloud2 中回退 offset ───
static int field_offset(const PointCloud2& cloud, const std::string& name) {
    for (const auto& f : cloud.fields) {
        if (f.name == name) return static_cast<int>(f.offset);
    }
    return -1;
}

// ─── 3D 网格键（用于 O(1) 邻域查找）───
inline uint64_t grid_key(int cx, int cy, int cz) {
    return (static_cast<uint64_t>(cx & 0x7FFFFF) << 44) |
           (static_cast<uint64_t>(cy & 0x7FFFFF) << 22) |
           static_cast<uint64_t>(cz & 0x3FFFFF);
}

static constexpr float CLUSTER_TOL = 0.15f;       // 聚类容差 (m)
static constexpr int   MIN_PTS     = 3;            // 最小点数
static constexpr int   MAX_REFLECTORS = 20;        // 最多输出簇

// ─── 颜色表 ───
static const float COLORS[][3] = {
    {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f},
    {1.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 1.0f},
    {1.0f, 0.5f, 0.0f}, {0.5f, 0.0f, 1.0f}, {0.0f, 0.5f, 1.0f},
    {0.5f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.5f}, {0.0f, 1.0f, 0.5f},
};
static constexpr int N_COLORS = sizeof(COLORS) / sizeof(COLORS[0]);


class ReflectorDetectorNode : public rclcpp::Node {
public:
    ReflectorDetectorNode() : Node("reflector_detector") {
        // 参数
        declare_parameter("intensity_threshold", 120.0);
        declare_parameter("cluster_tolerance", 0.15);
        declare_parameter("min_cluster_points", 0);
        declare_parameter("max_cluster_points", 200);
        declare_parameter("max_reflectors", 40);
        declare_parameter("pointcloud_topic", "/tanwaylidar_pointcloud");
        declare_parameter("min_range", 0.5);
        declare_parameter("max_range", 8.0);
        declare_parameter("ground_z_min", -0.90);
        declare_parameter("ground_z_max", -0.6);
        declare_parameter("angle_mask_deg", 30.0);

        intensity_th_ = static_cast<float>(get_parameter("intensity_threshold").as_double());
        cluster_tol_ = static_cast<float>(get_parameter("cluster_tolerance").as_double());
        min_pts_   = get_parameter("min_cluster_points").as_int();
        max_pts_   = get_parameter("max_cluster_points").as_int();
        max_ref_   = get_parameter("max_reflectors").as_int();
        min_range2_ = static_cast<float>(get_parameter("min_range").as_double());
        min_range2_ *= min_range2_;
        max_range2_ = static_cast<float>(get_parameter("max_range").as_double());
        max_range2_ *= max_range2_;
        ground_z_min_ = get_parameter("ground_z_min").as_double();
        ground_z_max_ = get_parameter("ground_z_max").as_double();
        float ang_deg = static_cast<float>(get_parameter("angle_mask_deg").as_double());
        tan2_mask_ = std::tan(ang_deg * M_PI / 180.0f);
        tan2_mask_ *= tan2_mask_;

        // TF2 用于地面过滤
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 订阅
        sub_ = create_subscription<PointCloud2>(
            get_parameter("pointcloud_topic").as_string(), 1,
            std::bind(&ReflectorDetectorNode::on_cloud, this, std::placeholders::_1));

        // 发布
        cloud_pub_  = create_publisher<PointCloud2>("/reflector_clusters", 10);
        marker_pub_ = create_publisher<MarkerArray>("/reflector_markers", 10);

        RCLCPP_INFO(get_logger(), "C++ 反光板检测: I_th=%.0f tol=%.2fm min_pts=%d",
                    intensity_th_, cluster_tol_, min_pts_);
    }

private:
    void on_cloud(const PointCloud2::ConstSharedPtr msg) {
        // 1. 找字段 offset
        int off_x = field_offset(*msg, "x");
        int off_y = field_offset(*msg, "y");
        int off_z = field_offset(*msg, "z");
        int off_i = field_offset(*msg, "intensity");
        if (off_x < 0 || off_y < 0 || off_z < 0 || off_i < 0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "缺少 x/y/z/intensity 字段");
            return;
        }

        // 2. 一次扫描：过滤 + 收集高亮点
        const int ps = static_cast<int>(msg->point_step);
        const int n  = static_cast<int>(msg->data.size()) / ps;
        const auto* data = msg->data.data();

        struct Pt { float x, y, z; };
        pts_.clear(); pts_.reserve(n / 10);  // 预分配
        xi_.clear(); xi_.reserve(n / 10);

        int n_intensity = 0, n_range_drop = 0, n_angle_drop = 0;
        for (int i = 0; i < n; ++i) {
            const float* iv = reinterpret_cast<const float*>(data + i * ps + off_i);
            float intensity = *iv;
            if (intensity > intensity_th_) {
                ++n_intensity;
                const float* xv = reinterpret_cast<const float*>(data + i * ps + off_x);
                const float* yv = reinterpret_cast<const float*>(data + i * ps + off_y);
                const float* zv = reinterpret_cast<const float*>(data + i * ps + off_z);
                float r2 = (*xv)*(*xv) + (*yv)*(*yv) + (*zv)*(*zv);
                if (r2 < min_range2_ || r2 > max_range2_) { ++n_range_drop; continue; }
                if (*xv <= 0 || (*yv)*(*yv) > (*xv)*(*xv) * tan2_mask_) { ++n_angle_drop; continue; }
                pts_.push_back({*xv, *yv, *zv});
            }
        }

        int n_high = static_cast<int>(pts_.size());
        int n_before_cluster = n_high;
        if (n_high == 0) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                "过滤: 总=%d I通过=%d 距丢弃=%d 角丢弃=%d → 0点", n, n_intensity, n_range_drop, n_angle_drop);
            return;
        }

        // 3. 3D 欧氏聚类：BFS + 网格加速
        const float tol2 = cluster_tol_ * cluster_tol_;
        const float inv_tol = 1.0f / cluster_tol_;

        // 构建网格索引（只清内容保留容量，避免每帧 malloc）
        for (auto& kv : grid_) kv.second.clear();
        for (int i = 0; i < n_high; ++i) {
            int cx = static_cast<int>(std::floor(pts_[i].x * inv_tol));
            int cy = static_cast<int>(std::floor(pts_[i].y * inv_tol));
            int cz = static_cast<int>(std::floor(pts_[i].z * inv_tol));
            grid_[grid_key(cx, cy, cz)].push_back(i);
        }

        // BFS 聚类
        clusters_.clear();
        visited_.assign(n_high, false);

        queue_.clear();  // 重用分配

        for (int i = 0; i < n_high; ++i) {
            if (visited_[i]) continue;

            std::vector<int> cluster;
            // 用 queue 实现真正的 BFS（不是 stack/DFS）
            queue_.clear();
            queue_.push_back(i);
            visited_[i] = true;

            while (!queue_.empty()) {
                int cur = queue_.front();
                queue_.pop_front();  // FIFO
                cluster.push_back(cur);

                float xc = pts_[cur].x, yc = pts_[cur].y, zc = pts_[cur].z;
                int cx = static_cast<int>(std::floor(xc * inv_tol));
                int cy = static_cast<int>(std::floor(yc * inv_tol));
                int cz = static_cast<int>(std::floor(zc * inv_tol));

                // 搜 27 个邻域格
                for (int dx = -1; dx <= 1; ++dx) {
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dz = -1; dz <= 1; ++dz) {
                            auto it = grid_.find(grid_key(cx + dx, cy + dy, cz + dz));
                            if (it == grid_.end()) continue;
                            for (int ni : it->second) {
                                if (visited_[ni]) continue;
                                float dx2 = pts_[ni].x - xc;
                                float dy2 = pts_[ni].y - yc;
                                float dz2 = pts_[ni].z - zc;
                                if (dx2 * dx2 + dy2 * dy2 + dz2 * dz2 < tol2) {
                                    visited_[ni] = true;
                                    queue_.push_back(ni);
                                }
                            }
                        }
                    }
                }
            }

            int sz = static_cast<int>(cluster.size());
            if (sz >= min_pts_ && sz <= max_pts_) {
                clusters_.push_back(std::move(cluster));
            }
        }

        if (clusters_.empty()) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                "管道: 总=%d I=%d(距丢%d 角丢%d) → 高亮=%d → 0簇",
                n, n_intensity, n_range_drop, n_angle_drop, n_high);
            return;
        }

        int n_clustered = static_cast<int>(clusters_.size());

        // 地面过滤：用簇真实 3D 中心做 TF，只保留 Z 在地面的簇
        {
            std::vector<std::vector<int>> ground_clusters;
            for (auto& cl : clusters_) {
                float cx = 0, cy = 0, cz = 0;
                for (int idx : cl) {
                    cx += pts_[idx].x; cy += pts_[idx].y; cz += pts_[idx].z;
                }
                float inv = 1.0f / cl.size();
                cx *= inv; cy *= inv; cz *= inv;

                geometry_msgs::msg::PointStamped pt_in, pt_out;
                pt_in.header = msg->header;
                pt_in.point.x = cx; pt_in.point.y = cy; pt_in.point.z = cz;
                try {
                    tf_buffer_->transform(pt_in, pt_out, "base_link",
                                          tf2::durationFromSec(0.1));
                    if (pt_out.point.z >= ground_z_min_ && pt_out.point.z <= ground_z_max_) {
                        ground_clusters.push_back(std::move(cl));
                    }
                } catch (const tf2::TransformException&) {
                }
            }
            clusters_ = std::move(ground_clusters);
        }

        if (clusters_.empty()) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                "管道: 总=%d I%d(距%d角%d) → 高亮%d 簇%d → 地面0",
                n, n_intensity, n_range_drop, n_angle_drop, n_high, n_clustered);
            return;
        }

        // 按点数排序，取 top N（地面过滤后）
        std::sort(clusters_.begin(), clusters_.end(),
                  [](const auto& a, const auto& b) { return a.size() > b.size(); });
        if (static_cast<int>(clusters_.size()) > max_ref_)
            clusters_.resize(max_ref_);

        // 只在簇数变化时打印
        int nc = static_cast<int>(clusters_.size());
        if (nc != last_n_) {
            last_n_ = nc;
            const auto& c0 = clusters_[0];
            float sx = 0, sy = 0;
            for (int idx : c0) { sx += pts_[idx].x; sy += pts_[idx].y; }
            sx /= c0.size(); sy /= c0.size();
            RCLCPP_INFO(get_logger(), "✓ %d簇 最近(%.2f,%.2f) pts=%zu [总%d I%d(距%d角%d) 高亮%d 簇%d]",
                        nc, sx, sy, c0.size(), n, n_intensity, n_range_drop, n_angle_drop, n_high, n_clustered);
        }

        // 4. 发布
        publish_cluster_cloud(msg->header);
        publish_markers(msg->header);
    }

    // ─── 发布分类点云 ───
    void publish_cluster_cloud(const std_msgs::msg::Header& header) {
        PointCloud2 out;
        out.header = header;
        out.fields.resize(4);
        out.fields[0].name = "x";    out.fields[0].offset = 0;
        out.fields[0].datatype = PointField::FLOAT32; out.fields[0].count = 1;
        out.fields[1].name = "y";    out.fields[1].offset = 4;
        out.fields[1].datatype = PointField::FLOAT32; out.fields[1].count = 1;
        out.fields[2].name = "z";    out.fields[2].offset = 8;
        out.fields[2].datatype = PointField::FLOAT32; out.fields[2].count = 1;
        out.fields[3].name = "rgb";  out.fields[3].offset = 12;
        out.fields[3].datatype = PointField::UINT32; out.fields[3].count = 1;
        out.point_step = 16;
        out.is_dense = true;

        size_t total = 0;
        for (const auto& cl : clusters_) total += cl.size();
        out.width = total; out.height = 1;
        out.row_step = out.point_step * total;
        out.data.resize(out.row_step);

        auto* buf = reinterpret_cast<float*>(out.data.data());
        size_t pi = 0;
        for (size_t ci = 0; ci < clusters_.size(); ++ci) {
            float r = COLORS[ci % N_COLORS][0];
            float g = COLORS[ci % N_COLORS][1];
            float b = COLORS[ci % N_COLORS][2];
            uint32_t rgb = (static_cast<uint32_t>(r * 255) << 16) |
                           (static_cast<uint32_t>(g * 255) << 8)  |
                           static_cast<uint32_t>(b * 255);
            for (int idx : clusters_[ci]) {
                buf[pi * 4 + 0] = pts_[idx].x;
                buf[pi * 4 + 1] = pts_[idx].y;
                buf[pi * 4 + 2] = pts_[idx].z;
                reinterpret_cast<uint32_t*>(buf)[pi * 4 + 3] = rgb;
                ++pi;
            }
        }
        cloud_pub_->publish(out);
    }

    // ─── 发布球体标记 ───
    void publish_markers(const std_msgs::msg::Header& header) {
        MarkerArray ma;

        // 先清旧标记
        for (int i = 0; i < max_ref_; ++i) {
            Marker del;
            del.header = header;
            del.ns = "reflector";
            del.id = i;
            del.action = Marker::DELETE;
            ma.markers.push_back(del);
        }

        for (size_t ci = 0; ci < clusters_.size(); ++ci) {
            float sx = 0, sy = 0, sz = 0;
            for (int idx : clusters_[ci]) {
                sx += pts_[idx].x; sy += pts_[idx].y; sz += pts_[idx].z;
            }
            float inv = 1.0f / static_cast<float>(clusters_[ci].size());
            sx *= inv; sy *= inv; sz *= inv;

            Marker m;
            m.header = header;
            m.ns = "reflector";
            m.id = static_cast<int>(ci);
            m.type = Marker::SPHERE;
            m.action = Marker::ADD;
            m.pose.position.x = sx;
            m.pose.position.y = sy;
            m.pose.position.z = sz;
            m.pose.orientation.w = 1.0;
            m.scale.x = 0.10; m.scale.y = 0.10; m.scale.z = 0.05;
            m.color.r = COLORS[ci % N_COLORS][0];
            m.color.g = COLORS[ci % N_COLORS][1];
            m.color.b = COLORS[ci % N_COLORS][2];
            m.color.a = 0.8f;
            ma.markers.push_back(m);
        }
        marker_pub_->publish(ma);
    }

    // ─── 成员 ───
    rclcpp::Subscription<PointCloud2>::SharedPtr sub_;
    rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_;

    float intensity_th_ = 150.0f;
    float cluster_tol_ = 0.15f;
    float min_range2_ = 0.09f;   // 0.3²
    float max_range2_ = 64.0f;   // 8.0²
    double ground_z_min_ = -0.60;
    double ground_z_max_ = -0.55;
    float tan2_mask_ = 0.333f;  // tan²(30°)
    int min_pts_ = 3;
    int max_pts_ = 200;
    int max_ref_ = 20;
    int last_n_ = -1;

    // TF2
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // 复用缓冲区（避免每帧分配）
    struct Pt { float x, y, z; };
    std::vector<Pt>    pts_;
    std::vector<int>   xi_;
    std::vector<bool>  visited_;
    std::vector<std::vector<int>> clusters_;
    std::unordered_map<uint64_t, std::vector<int>> grid_;
    std::deque<int>    queue_;
};


int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ReflectorDetectorNode>());
    rclcpp::shutdown();
    return 0;
}
