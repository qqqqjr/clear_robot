/**
 * PCL-based reflector detector.
 *
 * pipeline: intensity filter → angle mask → Euclidean cluster →
 *           ground filter → blob(团状) filter → temporal tracking & smoothing
 *
 * 时间平滑(tracking): 给每个反光板建立持久 track, 跨帧用最近邻匹配,
 *   匹配上则对坐标做指数平滑(消"点闪烁"导致的中心跳变);
 *   短暂检测丢失(板闪没)时按上一帧位置外推保持发布, 不让控制器误以为板消失
 *   (否则板数在 2↔1 跳变会让拟合/单板回落反复切换, 控制发抖)。
 */
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl_conversions/pcl_conversions.h>

using PointCloud2 = sensor_msgs::msg::PointCloud2;

static const float COLORS[][3] = {
    {1,0,0},{0,1,0},{0,0,1},{1,1,0},{1,0,1},{0,1,1},
    {1,0.5,0},{0.5,0,1},{0,0.5,1},{0.5,1,0},{1,0,0.5},{0,1,0.5},
};

class ReflectorPCLNode : public rclcpp::Node {
public:
    ReflectorPCLNode() : Node("reflector_pcl") {
        declare_parameter("intensity_threshold_near", 140.0);
        declare_parameter("intensity_threshold_far", 120.0);
        declare_parameter("dist_near", 1.8);
        declare_parameter("dist_far", 12.0);
        declare_parameter("intensity_max", 220.0);
        declare_parameter("angle_mask_deg", 30.0);
        declare_parameter("cluster_tolerance", 0.08);
        declare_parameter("min_cluster_size", 4);
        declare_parameter("max_cluster_size", 150);
        declare_parameter("max_clusters", 200);
        declare_parameter("max_elong", 3.0);     // 团状过滤: x-y主轴比上限, 超过视为线状杂点(点少时估计不稳, 放宽)
        declare_parameter("min_blob_points", 2);  // 团状过滤: 最少点数(避免散点假簇, 仅挡单点)
        declare_parameter("split_enable", true);  // 双峰拆分总开关: false 则完全跳过(用于对比效果)
        declare_parameter("split_gap", 0.04);     // 双峰拆分: 两团间最小空隙(m), 合并的并排板还原成两个中心
        declare_parameter("split_min_pts", 2);    // 双峰拆分: 拆分后每团最少点数(防拆出过小碎簇)
        declare_parameter("ground_z_min", -0.65);
        declare_parameter("ground_z_max", -0.35);
        declare_parameter("pointcloud_topic", "/tanwaylidar_pointcloud");
        // ---- 时间平滑(消闪烁) ----
        declare_parameter("track_alpha", 0.4);    // 反光板坐标指数平滑系数(越小越平滑)
        declare_parameter("track_dist", 0.8);     // 跨帧最近邻匹配距离阈值(m)
        declare_parameter("max_missing", 8);      // 检测丢失后最多保持发布的帧数
        declare_parameter("line_band", 0.6);      // 几何约束: 仅保留拟合参考线±band内的板(丢弃离线杂点)
        declare_parameter("road_half_width", 0.4); // 道路横向半宽(m): 仅保留 base_link 系 |y|<=此值的反光板(屏蔽道路外)

        i_th_near_ = static_cast<float>(get_parameter("intensity_threshold_near").as_double());
        i_th_far_  = static_cast<float>(get_parameter("intensity_threshold_far").as_double());
        dist_near_ = static_cast<float>(get_parameter("dist_near").as_double());
        dist_far_  = static_cast<float>(get_parameter("dist_far").as_double());
        i_max_     = static_cast<float>(get_parameter("intensity_max").as_double());
        float ang_deg = static_cast<float>(get_parameter("angle_mask_deg").as_double());
        tan2_ang_ = std::tan(ang_deg * M_PI / 180.f);
        tan2_ang_ *= tan2_ang_;
        c_tol_    = static_cast<float>(get_parameter("cluster_tolerance").as_double());
        min_sz_   = get_parameter("min_cluster_size").as_int();
        max_sz_   = get_parameter("max_cluster_size").as_int();
        max_n_    = get_parameter("max_clusters").as_int();
        max_elong_= get_parameter("max_elong").as_double();
        min_blob_ = get_parameter("min_blob_points").as_int();
        split_enable_ = get_parameter("split_enable").as_bool();
        split_gap_ = get_parameter("split_gap").as_double();
        split_min_pts_ = get_parameter("split_min_pts").as_int();
        gz_min_   = get_parameter("ground_z_min").as_double();
        gz_max_   = get_parameter("ground_z_max").as_double();
        track_alpha_ = get_parameter("track_alpha").as_double();
        track_dist_  = get_parameter("track_dist").as_double();
        max_missing_ = get_parameter("max_missing").as_int();
        line_band_   = get_parameter("line_band").as_double();
        road_hw_     = get_parameter("road_half_width").as_double();

        sub_ = create_subscription<PointCloud2>(
            get_parameter("pointcloud_topic").as_string(), 1,
            std::bind(&ReflectorPCLNode::cb, this, std::placeholders::_1));
        cloud_pub_  = create_publisher<PointCloud2>("/reflector_clusters", 10);
        raw_pub_    = create_publisher<PointCloud2>("/reflector_raw_high_intensity", 10);
        marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/reflector_markers", 10);
        centers_pub_ = create_publisher<PointCloud2>("/reflector_centers_bl", 10);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        RCLCPP_INFO(get_logger(), "PCL detector: I_th near=%.0f far=%.0f d[%.1f,%.1f] tol=%.2f track_a=%.2f dist=%.2f miss=%d",
                    i_th_near_, i_th_far_, dist_near_, dist_far_, c_tol_,
                    track_alpha_, track_dist_, max_missing_);
        RCLCPP_INFO(get_logger(), "PCL detector: road_half_width=%.2f (base_link |y|<=此值保留, <=0不限制)", road_hw_);
        RCLCPP_INFO(get_logger(), "PCL detector: 双峰拆分=%s gap>=%.2f 每团>=%d点 (合并并排板还原)",
                    split_enable_ ? "开" : "关", split_gap_, split_min_pts_);
    }

private:
    // 单帧检测到的反光板中心(雷达系)
    struct Det { double x=0, y=0, z=0; };
    // 跨帧持久 track (雷达系, 平滑后坐标)
    struct Track {
        double x=0, y=0, z=0;   // 平滑后的雷达系中心
        int missing=0;          // 连续未匹配帧数
        int id=0;
    };

    // 按距离返回强度阈值（近处高、远处低，线性插值）
    float intensity_threshold(float r) const {
        if (r <= dist_near_) return i_th_near_;
        if (r >= dist_far_)  return i_th_far_;
        const float t = (r - dist_near_) / (dist_far_ - dist_near_);
        return i_th_near_ + t * (i_th_far_ - i_th_near_);
    }

    void cb(const PointCloud2::ConstSharedPtr msg) {
        // 1. ROS → PCL（复用云，首帧自动分配后续clear）
        pcl::fromROSMsg(*msg, cloud_);
        int n_total = static_cast<int>(cloud_.size());

        // 2. 按距离的强度阈值过滤（近处亮点多易误识别→高阈值，远处板变暗→低阈值）
        filtered_.clear();
        filtered_.header = cloud_.header;
        filtered_.is_dense = false;
        filtered_.reserve(cloud_.size());
        for (const auto& p : cloud_.points) {
            const float r = std::sqrt(p.x*p.x + p.y*p.y + p.z*p.z);
            const float th = intensity_threshold(r);
            if (p.intensity >= th && p.intensity <= i_max_)
                filtered_.points.push_back(p);
        }
        filtered_.width  = static_cast<uint32_t>(filtered_.size());
        filtered_.height = 1;

        // 发布原始高亮点云（供调试查看哪些点过了强度过滤）
        {
            sensor_msgs::msg::PointCloud2 raw_ros;
            pcl::toROSMsg(filtered_, raw_ros);
            raw_ros.header = msg->header;
            raw_pub_->publish(raw_ros);
        }

        int n_high = static_cast<int>(filtered_.size());
        if (n_high == 0) {
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                "无高亮 总=%d I近%.0f 远%.0f max%.0f",
                n_total, i_th_near_, i_th_far_, i_max_);
            // 仍走末尾: 让 tracks 老化(缺失帧), 避免幽灵板永久存在
        }

        // 2.5 角度过滤：只保留前方 ±30°（y² ≤ x² · tan²θ）
        if (n_high > 0) {
            pcl::PointCloud<pcl::PointXYZI> ang;
            ang.points.reserve(filtered_.size());
            for (const auto& p : filtered_.points) {
                if (p.x > 0 && p.y * p.y <= p.x * p.x * tan2_ang_)
                    ang.points.push_back(p);
            }
            filtered_.swap(ang);
            n_high = static_cast<int>(filtered_.size());
        }

        // 3. clustering
        if (n_high > 0) {
            auto cloud_ptr = filtered_.makeShared();
            tree_->setInputCloud(cloud_ptr);
            pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
            ec.setClusterTolerance(c_tol_);
            ec.setMinClusterSize(min_sz_);
            ec.setMaxClusterSize(max_sz_);
            ec.setSearchMethod(tree_);
            ec.setInputCloud(cloud_ptr);
            cluster_indices_.clear();
            ec.extract(cluster_indices_);

            int n_clusters = static_cast<int>(cluster_indices_.size());
            if (n_clusters > 0) {
                std::sort(cluster_indices_.begin(), cluster_indices_.end(),
                    [](const auto& a, const auto& b) { return a.indices.size() > b.indices.size(); });
                if (n_clusters > max_n_) { cluster_indices_.resize(max_n_); n_clusters = max_n_; }

                // 地面过滤：只保留 base_link Z ∈ [gz_min, gz_max] 的簇
                {
                    std::vector<pcl::PointIndices> ground;
                    for (auto& cl : cluster_indices_) {
                        float cx=0,cy=0,cz=0;
                        for (int idx : cl.indices) {
                            cx+=filtered_.points[idx].x; cy+=filtered_.points[idx].y; cz+=filtered_.points[idx].z;
                        }
                        float inv=1.f/cl.indices.size(); cx*=inv; cy*=inv; cz*=inv;
                        geometry_msgs::msg::PointStamped in, out;
                        in.header = msg->header;
                        in.point.x=cx; in.point.y=cy; in.point.z=cz;
                        try {
                            tf_buffer_->transform(in, out, "base_link", tf2::durationFromSec(0.1));
                            if (out.point.z >= gz_min_ && out.point.z <= gz_max_)
                                ground.push_back(std::move(cl));
                        } catch (const tf2::TransformException&) {}
                    }
                    cluster_indices_ = std::move(ground);
                    n_clusters = static_cast<int>(cluster_indices_.size());
                }

                // 2.8 簇内双峰拆分: 合并的并排板(中间有真实空隙)还原成两个中心。
                //     沿 PCA 第一主轴投影, 找最大间隙切分; 仅当间隙>=split_gap 且两侧点数>=split_min_pts
                //     时才拆成两个簇。单块板点云连续、内部无大空隙 -> 不会被拆(靠间隙门槛保证)。
                //     放在团状过滤之前: 拆分后每块都是紧凑团, 能正常过团状过滤, 不会被整体当线状丢弃。
                if (split_enable_) {
                    std::vector<pcl::PointIndices> split;
                    int n_split = 0;
                    for (auto& cl : cluster_indices_) {
                        const auto& idxs = cl.indices;
                        const int n = static_cast<int>(idxs.size());
                        if (n < 2 * split_min_pts_) { split.push_back(cl); continue; }
                        double mx = 0, my = 0;
                        for (int idx : idxs) { mx += filtered_.points[idx].x; my += filtered_.points[idx].y; }
                        mx /= n; my /= n;
                        double Sxx = 0, Sxy = 0, Syy = 0;
                        for (int idx : idxs) {
                            double dx = filtered_.points[idx].x - mx, dy = filtered_.points[idx].y - my;
                            Sxx += dx*dx; Sxy += dx*dy; Syy += dy*dy;
                        }
                        double theta = 0.5 * std::atan2(2.0 * Sxy, Sxx - Syy);
                        double ux = std::cos(theta), uy = std::sin(theta);
                        std::vector<std::pair<double, int>> pr; pr.reserve(n);
                        for (int idx : idxs) {
                            double dx = filtered_.points[idx].x - mx, dy = filtered_.points[idx].y - my;
                            pr.push_back({dx*ux + dy*uy, idx});
                        }
                        std::sort(pr.begin(), pr.end());
                        int best_i = -1; double best_gap = -1;
                        for (int i = 0; i + 1 < n; ++i) {
                            int left = i + 1, right = n - (i + 1);
                            if (left < split_min_pts_ || right < split_min_pts_) continue;
                            double g = pr[i + 1].first - pr[i].first;
                            if (g > best_gap) { best_gap = g; best_i = i; }
                        }
                        if (best_i >= 0 && best_gap >= split_gap_) {
                            double m1 = 0, m2 = 0;
                            for (int i = 0; i <= best_i; ++i) m1 += pr[i].first;
                            for (int i = best_i + 1; i < n; ++i) m2 += pr[i].first;
                            m1 /= (best_i + 1); m2 /= (n - best_i - 1);
                            if (std::fabs(m2 - m1) >= split_gap_) {
                                pcl::PointIndices a, b;
                                for (int i = 0; i <= best_i; ++i) a.indices.push_back(pr[i].second);
                                for (int i = best_i + 1; i < n; ++i) b.indices.push_back(pr[i].second);
                                split.push_back(std::move(a));
                                split.push_back(std::move(b));
                                ++n_split;
                                continue;
                            }
                        }
                        split.push_back(cl);
                    }
                    cluster_indices_ = std::move(split);
                    n_clusters = static_cast<int>(cluster_indices_.size());
                    if (n_split > 0) {
                        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                            "双峰拆分: 还原 %d 个被合并的并排板 (gap>=%.2fm)", n_split, split_gap_);
                    }
                }

                // 2.7 团状过滤：丢弃线状/散点伪簇，只保留"一团点"的反光板
                //     计算每个簇在 x-y 平面的协方差主轴比 elong = sqrt(λ1)/sqrt(λ2)，
                //     拉长成线(elong 大)的视为杂点；同时要求最少点数。
                {
                    std::vector<pcl::PointIndices> blob;
                    int n_reject = 0;
                    for (auto& cl : cluster_indices_) {
                        const auto& idxs = cl.indices;
                        if (static_cast<int>(idxs.size()) < min_blob_) { ++n_reject; continue; }
                        double mx = 0.0, my = 0.0;
                        for (int idx : idxs) { mx += filtered_.points[idx].x; my += filtered_.points[idx].y; }
                        double inv = 1.0 / idxs.size(); mx *= inv; my *= inv;
                        double Sxx = 0.0, Sxy = 0.0, Syy = 0.0;
                        for (int idx : idxs) {
                            double dx = filtered_.points[idx].x - mx, dy = filtered_.points[idx].y - my;
                            Sxx += dx*dx; Sxy += dx*dy; Syy += dy*dy;
                        }
                        double tr = Sxx + Syy;
                        double det = Sxx*Syy - Sxy*Sxy;
                        double disc = std::sqrt(std::max(0.0, tr*tr/4.0 - det));
                        double l1 = tr/2.0 + disc;          // 大特征值
                        double l2 = tr/2.0 - disc;          // 小特征值 (>=0)
                        double elong = (l2 > 1e-6) ? std::sqrt(l1) / std::sqrt(l2) : 1e9;
                        if (elong > max_elong_) { ++n_reject; continue; }   // 线状杂点
                        blob.push_back(std::move(cl));
                    }
                    cluster_indices_ = std::move(blob);
                    n_clusters = static_cast<int>(cluster_indices_.size());
                    if (n_reject > 0) {
                        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                            "团状过滤: 丢弃 %d 个非团伪簇 (max_elong=%.1f min_pts=%d)",
                            n_reject, max_elong_, min_blob_);
                    }
                }
            }
        }

        // 提取本帧通过全部过滤的簇中心(雷达系)
        std::vector<Det> dets;
        for (auto& cl : cluster_indices_) {
            double cx=0, cy=0, cz=0;
            for (int idx : cl.indices) {
                cx += filtered_.points[idx].x;
                cy += filtered_.points[idx].y;
                cz += filtered_.points[idx].z;
            }
            double inv = 1.0 / cl.indices.size();
            dets.push_back({cx*inv, cy*inv, cz*inv});
        }

        // 调试：簇数变化打印
        int n_clusters = static_cast<int>(cluster_indices_.size());
        if (n_clusters != last_n_) {
            last_n_ = n_clusters;
            if (n_clusters > 0) {
                const auto& c0 = dets[0];
                RCLCPP_INFO(get_logger(), "✓ %d簇 最近(%.2f,%.2f) [总%d 高亮%d]",
                    n_clusters, c0.x, c0.y, n_total, n_high);
            } else {
                RCLCPP_INFO(get_logger(), "无地面反光板 [总%d 高亮%d]", n_total, n_high);
            }
        }

        // 调试：每秒打印每个反光板到雷达的距离/坐标/点数(基于本帧原始检测)
        if (!dets.empty()) {
            std::string s;
            for (size_t ci = 0; ci < dets.size(); ++ci) {
                float r = std::sqrt(dets[ci].x*dets[ci].x + dets[ci].y*dets[ci].y + dets[ci].z*dets[ci].z);
                char buf[128];
                snprintf(buf, sizeof(buf),
                         "  #%zu d=%.2fm (%.2f,%.2f,%.2f)\n",
                         ci, r, dets[ci].x, dets[ci].y, dets[ci].z);
                s += buf;
            }
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                "反光板距离(雷达系):\n%s", s.c_str());
        }

        // ---- 时间平滑: 匹配+平滑+老化 ----
        update_tracks(dets);
        publish_all(msg->header);
    }

    // 反光板级时间平滑: 最近邻匹配 -> 指数平滑 -> 丢失外推 -> 超期删除
    void update_tracks(const std::vector<Det>& dets_in) {
        // ---- 几何一致性约束: 已有稳定 track 则拟合参考线, 丢弃离线的杂点 ----
        //      反光板排成一条直线, 真板必在线上(横向偏差≈0); 侧墙/高处/远端杂点
        //      横向偏离大 -> 直接剔除, 不建 track、不发控制器。从源头"不理会杂点"。
        std::vector<Det> dets = dets_in;
        {
            // 仅用本帧真实检出的 track(missing==0) 拟合参考线, 避免黄球干扰定线
            std::vector<const Track*> good;
            for (auto& t : tracks_) if (t.missing == 0) good.push_back(&t);
            if (good.size() >= 2) {
                double mx = 0.0, my = 0.0;
                for (auto* t : good) { mx += t->x; my += t->y; }
                mx /= good.size(); my /= good.size();
                double Sxx = 0.0, Sxy = 0.0, Syy = 0.0;
                for (auto* t : good) {
                    double dx = t->x - mx, dy = t->y - my;
                    Sxx += dx*dx; Sxy += dx*dy; Syy += dy*dy;
                }
                double theta = 0.5 * std::atan2(2.0 * Sxy, Sxx - Syy);
                double ux = std::cos(theta), uy = std::sin(theta);
                std::vector<Det> kept; kept.reserve(dets.size());
                int n_drop = 0;
                for (auto& d : dets) {
                    double perp = (d.x - mx) * uy - (d.y - my) * ux;  // 到参考线的横向距离
                    if (std::abs(perp) <= line_band_) kept.push_back(d);
                    else ++n_drop;
                }
                dets.swap(kept);
                if (n_drop > 0)
                    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                        "线约束: 丢弃 %d 个离线杂点 (band=%.2f)", n_drop, line_band_);
            }
        }
        std::vector<bool> det_used(dets.size(), false);
        std::vector<bool> tr_matched(tracks_.size(), false);
        // 1) 为每个现有 track 找最近 det 匹配
        for (size_t ti = 0; ti < tracks_.size(); ++ti) {
            double best = track_dist_; int bj = -1;
            for (size_t j = 0; j < dets.size(); ++j) {
                if (det_used[j]) continue;
                double dx = dets[j].x - tracks_[ti].x;
                double dy = dets[j].y - tracks_[ti].y;
                double dz = dets[j].z - tracks_[ti].z;
                double dd = std::sqrt(dx*dx + dy*dy + dz*dz);
                if (dd < best) { best = dd; bj = (int)j; }
            }
            if (bj >= 0) {
                double a = track_alpha_;
                tracks_[ti].x = a*dets[bj].x + (1.0-a)*tracks_[ti].x;
                tracks_[ti].y = a*dets[bj].y + (1.0-a)*tracks_[ti].y;
                tracks_[ti].z = a*dets[bj].z + (1.0-a)*tracks_[ti].z;
                tracks_[ti].missing = 0;
                det_used[bj] = true; tr_matched[ti] = true;
            }
        }
        // 2) 未匹配到的旧 track 老化(missing++)  —— 必须在新建 track 之前,
        //    否则 push_back 会让 tracks_ 变大, 下面用 tr_matched[ti] 索引会越界(段错误)
        for (size_t ti = 0; ti < tr_matched.size(); ++ti)
            if (!tr_matched[ti]) tracks_[ti].missing++;
        // 3) 未匹配的 det 新建 track
        for (size_t j = 0; j < dets.size(); ++j) {
            if (det_used[j]) continue;
            tracks_.push_back({dets[j].x, dets[j].y, dets[j].z, 0, next_id_++});
        }
        // 4) 删除丢失过久的(真消失)
        tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
            [this](const Track& t){ return t.missing > max_missing_; }), tracks_.end());
    }

    void publish_all(const std_msgs::msg::Header& hdr) {
        // 原始高亮簇点云(绿点, 反映真实检测, 用于对比)
        publish_cloud(hdr);

        // ---- 道路横向窗过滤: 仅保留 base_link 系 |y| <= road_hw_ 的反光板 ----
        //      屏蔽道路外(左右两侧)的反光板/杂点, 避免误识别为路点或地标
        //      (road_hw_<=0 表示不限制, 兼容旧行为)
        struct VizItem { const Track* t; float bx, by, bz; };
        std::vector<VizItem> vis;
        for (auto& t : tracks_) {
            if (t.missing > max_missing_) continue;   // 理论上已被删除, 双保险
            geometry_msgs::msg::PointStamped in, out;
            in.header = hdr;
            in.point.x=t.x; in.point.y=t.y; in.point.z=t.z;
            try {
                tf_buffer_->transform(in, out, "base_link", tf2::durationFromSec(0.1));
            } catch (const tf2::TransformException&) { continue; }
            if (road_hw_ > 0.0 && std::fabs(out.point.y) > road_hw_) continue;  // 道路外屏蔽
            vis.push_back({&t, (float)out.point.x, (float)out.point.y, (float)out.point.z});
        }

        // 平滑后的反光板中心 -> base_link, 给控制器用(稳定, 不闪)
        pcl::PointCloud<pcl::PointXYZI> centers_bl;
        for (auto& v : vis) {
            pcl::PointXYZI pt;
            pt.x=v.bx; pt.y=v.by; pt.z=v.bz;
            pt.intensity = static_cast<float>(v.t->id);   // 用 track id 标记
            centers_bl.push_back(pt);
        }
        sensor_msgs::msg::PointCloud2 ros_centers;
        pcl::toROSMsg(centers_bl, ros_centers);
        ros_centers.header.frame_id = "base_link";
        ros_centers.header.stamp = hdr.stamp;
        centers_pub_->publish(ros_centers);

        // markers: 用 DELETEALL 清整 ns, 再 ADD 当前稳定 track(仅道路内, base_link 系)
        visualization_msgs::msg::MarkerArray ma;
        visualization_msgs::msg::Marker delall;
        delall.header = hdr; delall.ns = "refl"; delall.id = 0;
        delall.action = visualization_msgs::msg::Marker::DELETEALL;
        ma.markers.push_back(delall);
        for (auto& v : vis) {
            visualization_msgs::msg::Marker m;
            m.header=hdr; m.header.frame_id="base_link"; m.ns="refl"; m.id=v.t->id;
            m.type=visualization_msgs::msg::Marker::SPHERE;
            m.action=visualization_msgs::msg::Marker::ADD;
            m.pose.position.x=v.bx; m.pose.position.y=v.by; m.pose.position.z=v.bz;
            m.pose.orientation.w=1;
            m.scale.x=0.1; m.scale.y=0.1; m.scale.z=0.05;
            // 老化中的板(暂未检出)用黄色提示, 正常板绿色
            if (v.t->missing > 0) { m.color.r=1; m.color.g=1; m.color.b=0; }
            else                  { m.color.r=0; m.color.g=1; m.color.b=0; }
            m.color.a=0.8f;
            ma.markers.push_back(m);
        }
        marker_pub_->publish(ma);
    }

    void publish_cloud(const std_msgs::msg::Header& hdr) {
        // 预计算总数 → reserve 一次
        size_t total = 0;
        for (const auto& cl : cluster_indices_) total += cl.indices.size();
        out_cloud_.points.clear();
        out_cloud_.points.reserve(total);
        out_cloud_.header = filtered_.header;
        out_cloud_.width = total; out_cloud_.height = 1;

        for (const auto& cl : cluster_indices_) {
            for (int idx : cl.indices) {
                pcl::PointXYZRGB pt;
                pt.x = filtered_.points[idx].x;
                pt.y = filtered_.points[idx].y;
                pt.z = filtered_.points[idx].z;
                pt.r = 0; pt.g = 255; pt.b = 0;  // all green
                out_cloud_.points.push_back(pt);
            }
        }

        sensor_msgs::msg::PointCloud2 ros_cloud;
        pcl::toROSMsg(out_cloud_, ros_cloud);
        ros_cloud.header = hdr;
        cloud_pub_->publish(ros_cloud);
    }

    rclcpp::Subscription<PointCloud2>::SharedPtr sub_;
    rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
    rclcpp::Publisher<PointCloud2>::SharedPtr raw_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::Publisher<PointCloud2>::SharedPtr centers_pub_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    float i_th_near_=150, i_th_far_=120, dist_near_=3.0f, dist_far_=12.0f;
    float i_max_=220, tan2_ang_=0.333f, c_tol_=0.08;
    double gz_min_=-0.65, gz_max_=-0.50;
    int min_sz_=3, max_sz_=200, max_n_=20, last_n_=-1;
    double max_elong_=6.0;
    int min_blob_=2;
    bool split_enable_=true;
    double split_gap_=0.04;
    int split_min_pts_=2;
    double track_alpha_=0.4, track_dist_=0.8;
    int max_missing_=8;
    double line_band_=0.6;
    double road_hw_=0.5;

    // 复用缓冲区
    pcl::PointCloud<pcl::PointXYZI> cloud_;
    pcl::PointCloud<pcl::PointXYZI> filtered_;
    pcl::PointCloud<pcl::PointXYZRGB> out_cloud_;
    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree_{new pcl::search::KdTree<pcl::PointXYZI>};
    std::vector<pcl::PointIndices> cluster_indices_;
    std::vector<Track> tracks_;     // 跨帧持久反光板 track (时间平滑)
    int next_id_ = 0;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ReflectorPCLNode>());
    rclcpp::shutdown();
    return 0;
}
