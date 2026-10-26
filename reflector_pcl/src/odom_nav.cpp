/**
 * reflector_odom_nav: 纯里程计导航 (方向优先选点 + 双地标转弯版)
 *
 * 流程(状态机 SETTLE -> GO -> [TURN] -> SETTLE ... -> DONE):
 *   SETTLE : 原地等 settle_time(5s) 收集反光板(换到 odom 系)。
 *   锁目标 :
 *     - 双地标: 在单帧内检测到"两个相距 [dmin,dmax] 的板"(稳定出现多帧),
 *              取靠左(base_link y 大)那块为目标, 标记到达后转 80°。
 *              (地标改由帧级识别, 不再依赖聚类半径, 避免与单板抖动混淆)
     *     - 普通路点: 在"稳定 + 未访问"的板中, 先按方向容差(dir_tol_deg,
     *              默认 ±60°)筛出"大致同方向"的候选, 再在其中选距离最近的,
     *              避免拐向杂点 / 跨越跳点。
 *   GO     : 纯 odom PID 朝固定目标开过去, 直到 dist<=tol_xy。
 *   TURN   : 仅地标触发。到点后读当前 yaw, 原地转 turn_dir*80°, 对齐后继续。
 *   DONE   : 无后续新板, 发零速, 打印全程统计。
 *
 * 关键修正(相对上版):
 *   - 选点不再用最近的杂点, 改按"方向优先 + 稳定优先"。
 *   - 支持双反光板地标 -> 到点转 80°。
 *
 * 日志: odom 当前位姿 / 锁定目标 / 最终到达位置及误差 / 转弯过程。
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct OdomSample { rclcpp::Time t; double x = 0, y = 0, yaw = 0; };

class OdomNavNode : public rclcpp::Node {
public:
    OdomNavNode() : Node("reflector_odom_nav") {
        declare_parameter("settle_time", 8.0);       // 原地等待检测稳定(s)  改长: 时间聚合去噪窗口
        declare_parameter("lm_aggregate", true);      // 点级时间聚合(去跳变)开关: false 退回原帧级投票(对比)
        declare_parameter("lm_min_ratio", 0.5);       // 稳定点命中率门槛(出现帧/总帧), 低于=偶发闪现剔除
        declare_parameter("lm_max_sd", 0.10);         // 稳定点簇内位置标准差上限(m), 高于=位置乱跳剔除
        declare_parameter("lm_cluster_r", 0.08);      // 点级聚类半径(m)：须 < 真实最小板间距(约0.13), 否则近板被并成一个点
        declare_parameter("min_points", 10);         // 锁目标所需最少采集点(总量)
        declare_parameter("min_hits", 4);           // 单簇稳定所需最少命中帧
        declare_parameter("cluster_r", 0.30);        // 普通路点聚类半径(m, 双板改由帧级识别)
        declare_parameter("skip_r", 0.5);            // 排除"已访问过"的站半径(m)
        declare_parameter("tol_xy", 0.08);           // 到位位置容差(m)
        declare_parameter("tol_yaw", 0.12);          // 转弯对齐容差(rad)
        declare_parameter("landmark_dmin", 0.05);    // 双地标间距下限(m, 须>cluster_r)
        declare_parameter("landmark_dmax", 0.3);    // 双/三地标间距上限(m, 需大于实际板间距~0.25)
        declare_parameter("landmark_lat_ratio", 1.5); // 双板须"左右"摆放: |Δy| >= ratio*|Δx|, 排除前后摆法
        declare_parameter("turn_angle_deg", 90.0);    // 地标处转弯角度(度)
        declare_parameter("turn_2_dir", 1);          // 双板地标转向: +1左 -1右
        declare_parameter("turn_3_dir", -1);         // 三板地标转向: +1左 -1右
        declare_parameter("dir_tol_deg", 60.0);      // 普通路点"同方向"容差(度, ±)
        declare_parameter("wp_dist_min", 2.0);        // 普通路点距离下限(m)
        declare_parameter("wp_dist_max", 3.5);        // 普通路点距离上限(m)
        declare_parameter("v_max", 0.2);
        declare_parameter("w_max", 0.30);
        declare_parameter("K_v", 0.25);
        declare_parameter("K_yaw", 1.2);
        declare_parameter("cmd_alpha", 0.5);
        declare_parameter("board_topic", std::string("/reflector_centers_bl"));
        declare_parameter("cmd_topic", std::string("/cmd_vel"));
        declare_parameter("odom_topic", std::string("/odom"));
        declare_parameter("control_hz", 30.0);
        declare_parameter("scan_topic", std::string("/scan"));
        declare_parameter("obstacle_dist", 0.15);   // 防撞: 最近障碍<此值(m)锁死停车
        declare_parameter("obs_clear_margin", 0.05);// 滞回: 需 > obstacle_dist+此值 才判定清障
        declare_parameter("resume_after", 0.5);     // 持续清障此秒数后才恢复前进(防抖动)
        declare_parameter("pause_at_goal", 0.5);   // 到站后原地停秒数(区分到点/转向误差)
        declare_parameter("lm_stable_ratio", 0.6); // 地标板数投票: 胜出占比>=此值才锁定(防误转向)

        settle_t_  = get_parameter("settle_time").as_double();
        lm_aggregate_  = get_parameter("lm_aggregate").as_bool();
        lm_min_ratio_ = get_parameter("lm_min_ratio").as_double();
        lm_max_sd_    = get_parameter("lm_max_sd").as_double();
        lm_cluster_r_ = get_parameter("lm_cluster_r").as_double();
        min_pts_   = get_parameter("min_points").as_int();
        min_hits_  = get_parameter("min_hits").as_int();
        cluster_r_ = get_parameter("cluster_r").as_double();
        skip_r_    = get_parameter("skip_r").as_double();
        tol_xy_    = get_parameter("tol_xy").as_double();
        tol_yaw_   = get_parameter("tol_yaw").as_double();
        lm_dmin_   = get_parameter("landmark_dmin").as_double();
        lm_dmax_   = get_parameter("landmark_dmax").as_double();
        lm_lat_ratio_ = get_parameter("landmark_lat_ratio").as_double();
        turn_ang_  = get_parameter("turn_angle_deg").as_double() * M_PI / 180.0;
        turn_2_dir_ = get_parameter("turn_2_dir").as_int();
        turn_3_dir_ = get_parameter("turn_3_dir").as_int();
        dir_tol_   = get_parameter("dir_tol_deg").as_double() * M_PI / 180.0;
        wp_dmin_   = get_parameter("wp_dist_min").as_double();
        wp_dmax_   = get_parameter("wp_dist_max").as_double();
        v_max_     = get_parameter("v_max").as_double();
        w_max_     = get_parameter("w_max").as_double();
        Kv_        = get_parameter("K_v").as_double();
        Kyaw_      = get_parameter("K_yaw").as_double();
        cmd_alpha_ = get_parameter("cmd_alpha").as_double();
        auto board_topic = get_parameter("board_topic").as_string();
        auto cmd_topic   = get_parameter("cmd_topic").as_string();
        auto odom_topic  = get_parameter("odom_topic").as_string();
        control_hz_  = get_parameter("control_hz").as_double();
        scan_topic_  = get_parameter("scan_topic").as_string();
        obstacle_dist_ = get_parameter("obstacle_dist").as_double();
        obs_clear_margin_ = get_parameter("obs_clear_margin").as_double();
        resume_after_ = get_parameter("resume_after").as_double();
        pause_at_goal_ = get_parameter("pause_at_goal").as_double();
        lm_stable_ratio_ = get_parameter("lm_stable_ratio").as_double();

        // 用 SensorDataQoS(BEST_EFFORT) 匹配 /scan 发布者, 否则 RELIABLE 订阅收不到消息
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            scan_topic_, rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr m){ scan_cb(m); });

        board_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            board_topic, 10,
            std::bind(&OdomNavNode::cb, this, std::placeholders::_1));
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, 50,
            [this](const nav_msgs::msg::Odometry::SharedPtr m) {
                OdomSample s;
                s.t = m->header.stamp;
                s.x = m->pose.pose.position.x;
                s.y = m->pose.pose.position.y;
                s.yaw = yaw_of(m->pose.pose.orientation);
                odom_buf_.push_back(s);
                while (odom_buf_.size() > 2 &&
                       (this->now() - odom_buf_.front().t).seconds() > 5.0)
                    odom_buf_.pop_front();
            });
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);
        marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
            "/odom_nav_goal", 10);

        control_timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / control_hz_),
            std::bind(&OdomNavNode::run_control, this));

        RCLCPP_INFO(get_logger(),
            "reflector_odom_nav: settle=%.1fs min_pts=%d min_hits=%d cluster=%.2f "
            "skip=%.2f lm=[%.2f,%.2f] lat>=%.1f*纵 turn=%.0fdeg 2板=%+d 3板=%+d dir_tol=%.0fdeg "
            "wp=[%.1f,%.1f] tol_xy=%.2f ctrl=%.0fHz",
            settle_t_, min_pts_, min_hits_, cluster_r_, skip_r_,
            lm_dmin_, lm_dmax_, lm_lat_ratio_, turn_ang_ * 180.0 / M_PI, turn_2_dir_, turn_3_dir_,
            dir_tol_ * 180.0 / M_PI, wp_dmin_, wp_dmax_, tol_xy_, control_hz_);
        RCLCPP_INFO(get_logger(),
            "reflector_odom_nav: 点级聚合=%s min_ratio=%.2f max_sd=%.2fm cluster_r=%.2fm",
            lm_aggregate_ ? "开" : "关", lm_min_ratio_, lm_max_sd_, lm_cluster_r_);
        RCLCPP_INFO(get_logger(),
            "reflector_odom_nav: scan=%s 防撞距离=%.2fm 滞回=%.2fm 清障恢复=%.1fs 到站停顿=%.1fs",
            scan_topic_.c_str(), obstacle_dist_, obs_clear_margin_, resume_after_, pause_at_goal_);
    }

private:
    enum Phase { SETTLE, GO, TURN, PAUSE, DONE } phase_ = SETTLE;

    static double yaw_of(const geometry_msgs::msg::Quaternion& q) {
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }
    static double wrap(double a) {
        while (a >  M_PI) a -= 2.0 * M_PI;
        while (a < -M_PI) a += 2.0 * M_PI;
        return a;
    }

    // /scan 防撞: 计算最近有效障碍距离
    void scan_cb(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        float mn = 1e9f;
        for (float r : msg->ranges) {
            if (std::isfinite(r) && r > 0.02f && r < mn) mn = r;
        }
        obs_dist_ = mn;
        obs_stamp_ = msg->header.stamp;
    }
    const OdomSample& nearest_odom(const rclcpp::Time& t) const {
        size_t best = 0; double best_dt = 1e18;
        for (size_t i = 0; i < odom_buf_.size(); ++i) {
            double d = std::abs((odom_buf_[i].t - t).seconds());
            if (d < best_dt) { best_dt = d; best = i; }
        }
        return odom_buf_[best];
    }

    // SETTLE 阶段收集到的普通板点(base_link 与 odom 坐标都存, 用于判定左右)
    struct Pt { double blx, bly, ox, oy; };
    std::vector<Pt> wait_pts_;

    // 地标(帧级统计): 同一帧内一组"彼此靠近且左右摆放"的板(2或3块)记一次命中
    int    lm_hits_    = 0;            // 命中帧数(= 2板帧 + 3板帧)
    int    lm_n_       = 0;            // 锁定后的"投票板数"(2或3), 仅锁定后有效
    int    lm_cnt2_    = 0;            // 窗口内识别为 2 板的帧数(投票)
    int    lm_cnt3_    = 0;            // 窗口内识别为 3 板的帧数(投票)
    double lm_stable_ratio_ = 0.6;     // 胜出板数帧占比需>=此值才锁定(防误转向)
    int    lm_turn_dir_= 1;            // 本地标转向: +1左 -1右
    double lm_sx_      = 0, lm_sy_ = 0;// 整组质心累加(作目标)
    double lm_ncount_  = 0;            // 各帧板数之和(= n*hits)
    static const int LM_MAX_ = 4;

    // 点级时间聚合(去跳变)相关
    struct LmPt { double ox = 0, oy = 0; };
    struct LmCl { double ox = 0, oy = 0; int hits = 0; double sx = 0, sy = 0, sxx = 0, syy = 0; };
    struct StablePt { double ox = 0, oy = 0; };
    struct LmF { double blx = 0, bly = 0, ox = 0, oy = 0; };
    std::vector<LmPt> lm_pts_;   // SETTLE窗口内所有帧的所有板中心(odom系), 用于点级聚合
    int    lm_frames_   = 0;     // SETTLE窗口内收到的帧数
    bool   lm_aggregate_ = true; // 点级聚合总开关
    double lm_min_ratio_ = 0.5;  // 稳定点命中率门槛
    double lm_max_sd_    = 0.10; // 稳定点簇内位置标准差上限(m)
    double lm_cluster_r_ = 0.15; // 点级聚类半径(m)
    double lm_slot_x_[LM_MAX_] = {0}, lm_slot_y_[LM_MAX_] = {0}; // 逐板质心(按 bl y 排序)
    int    lm_slot_h_[LM_MAX_]  = {0};

    void reset_landmark_() {
        lm_hits_ = 0; lm_n_ = 0; lm_sx_ = lm_sy_ = 0; lm_ncount_ = 0;
        lm_cnt2_ = 0; lm_cnt3_ = 0;
        lm_pts_.clear(); lm_frames_ = 0;   // 清空点级聚合池
        for (int k = 0; k < LM_MAX_; ++k) { lm_slot_x_[k]=0; lm_slot_y_[k]=0; lm_slot_h_[k]=0; }
    }

    void cb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        if (phase_ != SETTLE) return;
        if (odom_buf_.empty()) return;
        const OdomSample& O = nearest_odom(msg->header.stamp);

        // 先把本帧所有板点算成 odom 坐标
        struct F { double blx, bly, ox, oy; };
        std::vector<F> fr;
        sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
        for (; it_x != it_x.end(); ++it_x, ++it_y) {
            double bx = *it_x, by = *it_y;
            double ox = O.x + std::cos(O.yaw) * bx - std::sin(O.yaw) * by;
            double oy = O.y + std::sin(O.yaw) * bx + std::cos(O.yaw) * by;
            fr.push_back({bx, by, ox, oy});
        }
        if (fr.empty()) return;
        // 点级聚合: 把本帧所有板中心(odom系)累积进池, 供窗口结束时去跳变合成
        lm_frames_++;
        for (auto& f : fr) lm_pts_.push_back({f.ox, f.oy});

        // 帧内地标检测: 把"彼此靠近且左右摆放"的板连成连通分量, 取最大分量(≥2块)为地标
        //   板间距∈[lm_dmin,lm_dmax] 且 横向(y)差占优 才连边 -> 自然排除"前后"摆法
        std::vector<std::vector<int>> adj(fr.size());
        double closest = 1e9; bool inwin = false, inwin_lat = false;
        for (size_t i = 0; i < fr.size(); ++i)
            for (size_t j = i + 1; j < fr.size(); ++j) {
                double d = std::hypot(fr[i].ox - fr[j].ox, fr[i].oy - fr[j].oy);
                double dlx = fr[i].blx - fr[j].blx;
                double dly = fr[i].bly - fr[j].bly;
                bool lateral = std::fabs(dly) >= lm_lat_ratio_ * std::fabs(dlx);
                if (d < closest) closest = d;
                if (d >= lm_dmin_ && d <= lm_dmax_) {
                    inwin = true;
                    if (lateral) { inwin_lat = true;
                        adj[i].push_back((int)j); adj[j].push_back((int)i); }
                }
            }
        // 取最大连通分量
        std::vector<bool> seen(fr.size(), false);
        int ng = 0; std::vector<int> best;
        for (size_t s = 0; s < fr.size(); ++s) {
            if (seen[s]) continue;
            std::vector<int> comp; std::vector<int> st{(int)s}; seen[s] = true;
            while (!st.empty()) {
                int u = st.back(); st.pop_back(); comp.push_back(u);
                for (int v : adj[u]) if (!seen[v]) { seen[v] = true; st.push_back(v); }
            }
            if ((int)comp.size() > ng) { ng = (int)comp.size(); best = comp; }
        }
        // 有效地标 = 恰好 2 或 3 块(逐对距离∈窗且左右摆放). 4+ 视作异常(普通板混入), 忽略
        bool ng_valid = (ng == 2 || ng == 3);
        // 诊断: 每帧打印中心数与地标组板数
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            " [地标诊断] 本帧中心数=%d 地标组板数=%d 最近对间距=%.3fm 窗=[%.2f,%.2f] 左右比>=%.1f |%s",
            (int)fr.size(), ng,
            (fr.size() < 2 ? 0.0 : closest),
            lm_dmin_, lm_dmax_, lm_lat_ratio_,
            (ng_valid) ? " ->命中地标"
                      : (fr.size() < 2) ? " (中心不足2: 上游可能把双板合并)"
                                        : (ng >= 4) ? " (组板数>3, 忽略: 或有普通板混入)"
                                        : (inwin && !inwin_lat) ? " (有对距在窗内但非左右摆放, 已排除)"
                                                               : " (最近对不在判定窗内)");

        if (ng_valid) {
            // 按 base_link y 从大到小(左→右)排序, 逐板累加质心(用于排除已访问)
            std::sort(best.begin(), best.end(),
                      [&](int a, int b){ return fr[a].bly > fr[b].bly; });
            double gx = 0, gy = 0;
            for (int k = 0; k < ng; ++k) {
                int idx = best[k];
                gx += fr[idx].ox; gy += fr[idx].oy;
                lm_slot_x_[k] += fr[idx].ox; lm_slot_y_[k] += fr[idx].oy; lm_slot_h_[k]++;
            }
            lm_sx_ += gx; lm_sy_ += gy; lm_ncount_ += ng; lm_hits_++;
            if (ng == 2)      lm_cnt2_++;   // 帧级投票: 累计各板数命中帧, 不再用最后一帧
            else if (ng == 3) lm_cnt3_++;
            // 地标板不入普通候选, 其余板作普通候选
            for (size_t i = 0; i < fr.size(); ++i) {
                bool ing = false;
                for (int k : best) if ((int)i == k) { ing = true; break; }
                if (!ing) wait_pts_.push_back({fr[i].blx, fr[i].bly, fr[i].ox, fr[i].oy});
            }
        } else {
            for (auto& f : fr)
                wait_pts_.push_back({f.blx, f.bly, f.ox, f.oy});
        }
    }

    // ---- 点级时间聚合: 把 SETTLE 窗口内所有帧的板中心(odom系)按空间聚类,
    //      剔除 命中率低(偶发闪现/频繁跳变) 或 簇内位置抖动大(乱跳) 的点, 得稳定板中心 ----
    std::vector<StablePt> aggregate_landmarks_() {
        std::vector<LmCl> lcs;
        for (auto& p : lm_pts_) {
            bool merged = false;
            for (auto& c : lcs) {
                if (std::hypot(p.ox - c.ox, p.oy - c.oy) < lm_cluster_r_) {
                    c.hits++; c.sx += p.ox; c.sy += p.oy;
                    c.sxx += p.ox*p.ox; c.syy += p.oy*p.oy;
                    merged = true; break;
                }
            }
            if (!merged) lcs.push_back({p.ox, p.oy, 1, p.ox, p.oy, p.ox*p.ox, p.oy*p.oy});
        }
        std::vector<StablePt> out;
        RCLCPP_INFO(get_logger(),
            " [聚合诊断] 总帧=%d 候选簇=%d (门槛 ratio>=%.2f sd<=%.2fm) ->",
            lm_frames_, (int)lcs.size(), lm_min_ratio_, lm_max_sd_);
        int ki = 0;
        for (auto& c : lcs) {
            double mx = c.sx / c.hits, my = c.sy / c.hits;
            double vx = c.sxx / c.hits - mx*mx, vy = c.syy / c.hits - my*my;
            double sd = std::sqrt(std::max(0.0, vx + vy));
            double ratio = (double)c.hits / (double)std::max(1, lm_frames_);
            bool kept = (ratio >= lm_min_ratio_ && sd <= lm_max_sd_);
            bool multi = (ratio >= 1.3);   // 每帧多中心点落此簇 -> 疑似多板被cluster_r并成一个
            if (kept) { out.push_back({mx, my}); ki++; }
            RCLCPP_INFO(get_logger(),
                "   #%d (%.3f,%.3f) hits=%d ratio=%.2f sd=%.3f %s%s%s",
                ki, mx, my, c.hits, ratio, sd,
                kept ? "[保留]" : "[剔除]",
                kept ? "" : (ratio < lm_min_ratio_ ? "(命中率低=偶发/跳变)" : "(sd大=位置乱跳)"),
                (kept && multi) ? " (疑似多板合一:每帧>1中心点, 可再调小cluster_r或开detector split)" : "");
        }
        return out;
    }

    // 给定一组板(已含 base_link 坐标), 返回地标组板数(0/2/3/4...)与组内索引
    int landmark_group_(const std::vector<LmF>& fr, std::vector<int>& best) {
        const int n = (int)fr.size();
        std::vector<std::vector<int>> adj(n);
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j) {
                double d = std::hypot(fr[i].ox - fr[j].ox, fr[i].oy - fr[j].oy);
                double dlx = fr[i].blx - fr[j].blx, dly = fr[i].bly - fr[j].bly;
                bool lateral = std::fabs(dly) >= lm_lat_ratio_ * std::fabs(dlx);
                if (d >= lm_dmin_ && d <= lm_dmax_ && lateral) {
                    adj[i].push_back(j); adj[j].push_back(i);
                }
            }
        std::vector<bool> seen(n, false);
        int ng = 0; best.clear();
        for (int s = 0; s < n; ++s) {
            if (seen[s]) continue;
            std::vector<int> comp; std::vector<int> st{s}; seen[s] = true;
            while (!st.empty()) {
                int u = st.back(); st.pop_back(); comp.push_back(u);
                for (int v : adj[u]) if (!seen[v]) { seen[v] = true; st.push_back(v); }
            }
            if ((int)comp.size() > ng) { ng = (int)comp.size(); best = comp; }
        }
        return ng;
    }

    // 聚类结果
    struct Cl { double ox = 0, oy = 0, blx = 0, bly = 0; int hits = 0; };

    // 从收集点锁目标。返回 true 时写入 tg_ 与 is_landmark_/landmark_other_。
    bool lock_target(const OdomSample& P) {
        // ===== 点级时间聚合(去跳变)优先: 用整窗稳定点合成结果判定, 不再依赖单帧 =====
        if (lm_aggregate_ && lm_frames_ > 0) {
            auto stable = aggregate_landmarks_();   // 稳定板中心(odom系)
            if (stable.empty()) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                    " [地标-聚合] 窗口内无稳定反光板点(多为跳变/杂点), 暂不锁定");
                return false;
            }
            // 稳定点转 base_link, 复用组判定(连通分量+左右比)
            std::vector<LmF> sf; sf.reserve(stable.size());
            for (auto& s : stable) {
                double dx = s.ox - P.x, dy = s.oy - P.y;
                double blx =  std::cos(P.yaw)*dx + std::sin(P.yaw)*dy;
                double bly = -std::sin(P.yaw)*dx + std::cos(P.yaw)*dy;
                sf.push_back({blx, bly, s.ox, s.oy});
            }
            std::vector<int> best;
            int ng = landmark_group_(sf, best);
            if (ng == 2 || ng == 3) {
                double gx = 0, gy = 0;
                for (int k : best) { gx += sf[k].ox; gy += sf[k].oy; }
                gx /= ng; gy /= ng;
                lm_n_ = ng;
                tg_x_ = gx; tg_y_ = gy;
                tg_yaw_ = std::atan2(gy - P.y, gx - P.x);
                lm_turn_dir_ = (ng == 3) ? turn_3_dir_ : turn_2_dir_;
                is_landmark_ = true;
                RCLCPP_INFO(get_logger(),
                    " [锁目标-%d板地标-聚合] 稳定点=%d (进组%d) 质心 odom=(%.3f,%.3f) -> 到点%s %+.0f° | 车 odom=(%.3f,%.3f)",
                    ng, (int)stable.size(), (int)best.size(), gx, gy,
                    (lm_turn_dir_ > 0 ? "左转" : "右转"), turn_ang_ * 180.0 / M_PI, P.x, P.y);
                for (size_t i = 0; i < stable.size(); ++i) {
                    bool ing = false;
                    for (int k : best) if ((int)i == k) { ing = true; break; }
                    RCLCPP_INFO(get_logger(),
                        "    稳定点#%d odom=(%.3f,%.3f) %s", (int)i, stable[i].ox, stable[i].oy,
                        ing ? "[进组]" : "[未进组]");
                }
                return true;
            }
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                " [地标-聚合] 稳定点=%d 但组板数=%d(非2/3), 退回原逻辑", (int)stable.size(), ng);
            // 不阻断: 继续往下走原投票/普通路点逻辑(降级, 避免卡死)
        }

        // ===== 原帧级投票逻辑(后备/对比, lm_aggregate=false 时启用) =====
        // ---- 地标优先: 帧级已稳定命中(不依赖普通采集点) ----
        //      仅当视野里全是地标板时 wait_pts_ 为空, 普通路点的"采集点≥min_pts"门槛会卡死,
        //      故地标判定必须放在该门槛之前。
        if (lm_hits_ >= min_hits_) {
            // ---- 帧级投票定方向: 取窗口内多数帧的板数, 不再依赖最后一帧 ----
            int voted = (lm_cnt3_ > lm_cnt2_) ? 3 : 2;
            int win   = (voted == 3) ? lm_cnt3_ : lm_cnt2_;
            double ratio = (lm_hits_ > 0) ? (double)win / (double)lm_hits_ : 0.0;
            if (ratio < lm_stable_ratio_) {
                // 2/3板来回跳(遮挡/假板混入) -> 不锁定, 继续观察, 宁可等也不转错
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                    " [地标] 板数不稳定 2板帧=%d 3板帧=%d 命中=%d 占比=%.0f%%<%.0f%%, 暂不锁定",
                    lm_cnt2_, lm_cnt3_, lm_hits_,
                    ratio * 100.0, lm_stable_ratio_ * 100.0);
                return false;   // 本周期不锁, 留待更稳定的窗口(普通路点逻辑也会跳过地标板)
            }
            int n = voted;
            lm_n_ = n;                                  // 板数: 2=左转 3=右转
            tg_x_ = lm_sx_ / lm_ncount_;                // 整组质心为目标
            tg_y_ = lm_sy_ / lm_ncount_;
            tg_yaw_ = std::atan2(tg_y_ - P.y, tg_x_ - P.x);
            lm_turn_dir_ = (n == 3) ? turn_3_dir_ : turn_2_dir_;
            is_landmark_ = true;
            RCLCPP_INFO(get_logger(),
                " [锁目标-%d板地标] 投票 2板=%d/3板=%d 占比=%.0f%% 质心 odom=(%.3f,%.3f) "
                "命中=%d -> 到点%s %+.0f° | 车 odom=(%.3f,%.3f)",
                n, lm_cnt2_, lm_cnt3_, ratio * 100.0, tg_x_, tg_y_, lm_hits_,
                (lm_turn_dir_ > 0 ? "左转" : "右转"),
                turn_ang_ * 180.0 / M_PI, P.x, P.y);
            return true;
        } else if (lm_hits_ > 0) {
            RCLCPP_INFO(get_logger(),
                " [选点] 地标未达阈值 lm_hits=%d < %d, 按普通路点处理",
                lm_hits_, min_hits_);
        }

        // 普通路点才需要采集点门槛
        if (wait_pts_.size() < (size_t)min_pts_) {
            RCLCPP_WARN(get_logger(),
                " [锁目标] 采集点不足 %d (实际 %d), 继续等", min_pts_, (int)wait_pts_.size());
            return false;
        }

        // 聚类(odom 距离 < cluster_r 归为一簇, 同时累计 base_link 均值)
        std::vector<Cl> cs;
        for (auto& p : wait_pts_) {
            bool merged = false;
            for (auto& c : cs) {
                if (std::hypot(p.ox - c.ox, p.oy - c.oy) < cluster_r_) {
                    c.hits++;
                    c.ox += (p.ox - c.ox) / c.hits;
                    c.oy += (p.oy - c.oy) / c.hits;
                    c.blx += (p.blx - c.blx) / c.hits;
                    c.bly += (p.bly - c.bly) / c.hits;
                    merged = true; break;
                }
            }
            if (!merged) cs.push_back({p.ox, p.oy, p.blx, p.bly, 1});
        }

        // ---- 普通路点(单板): 逐步筛选, 每步打印计数 ----
        RCLCPP_INFO(get_logger(),
            " [选点] 类型=单板(普通路点)  聚类得 %d 簇 | lm_hits=%d(双板地标需≥%d)",
            (int)cs.size(), lm_hits_, min_hits_);

        // 1) 稳定(min_hits)
        std::vector<const Cl*> stable;
        for (auto& c : cs)
            if (c.hits >= min_hits_) stable.push_back(&c);
        RCLCPP_INFO(get_logger(), "   [筛1.稳定] %d/%d 簇通过(hits≥%d)",
            (int)stable.size(), (int)cs.size(), min_hits_);

        // 2) 未访问
        std::vector<const Cl*> unvis;
        for (auto& c : stable) {
            bool visited = false;
            for (auto& v : visited_)
                if (std::hypot(c->ox - v.first, c->oy - v.second) < skip_r_)
                    { visited = true; break; }
            if (!visited) unvis.push_back(c);
        }
        RCLCPP_INFO(get_logger(), "   [筛2.未访问] %d/%d 簇通过(skip=%.2f)",
            (int)unvis.size(), (int)stable.size(), skip_r_);

        // 3) 距离门 [wp_dmin, wp_dmax]
        std::vector<const Cl*> cand;
        for (auto& c : unvis) {
            double d0 = std::hypot(c->ox - P.x, c->oy - P.y);
            if (d0 >= wp_dmin_ && d0 <= wp_dmax_) cand.push_back(c);
        }
        RCLCPP_INFO(get_logger(),
            "   [筛3.距离门] %d/%d 簇通过 wp=[%.1f,%.1f]",
            (int)cand.size(), (int)unvis.size(), wp_dmin_, wp_dmax_);

        // 4) 方向容差内(±dir_tol)的"同方向"候选
        std::vector<const Cl*> same_dir;
        for (auto& c : cand) {
            double bearing = std::atan2(c->oy - P.y, c->ox - P.x);
            if (std::abs(wrap(bearing - P.yaw)) <= dir_tol_) same_dir.push_back(c);
        }
        RCLCPP_INFO(get_logger(),
            "   [筛4.方向] %d/%d 簇通过 dir_tol=%.0f°",
            (int)same_dir.size(), (int)cand.size(), dir_tol_ * 180.0 / M_PI);
        // 优先用同方向集合; 前方没有同方向时才退化为全部候选(取最近)
        bool degraded = same_dir.empty();
        auto& pool = degraded ? cand : same_dir;

        // 3) 在 pool 中取距离最近者
        double bestd = 1e9; bool found = false; double best_ad = 1e9;
        for (auto& c : pool) {
            double bearing = std::atan2(c->oy - P.y, c->ox - P.x);
            double ad = std::abs(wrap(bearing - P.yaw));
            double d = std::hypot(c->ox - P.x, c->oy - P.y);
            if (d < bestd) { bestd = d; tg_x_ = c->ox; tg_y_ = c->oy;
                             best_ad = ad; found = true; }
        }
        if (found) {
            tg_yaw_ = std::atan2(tg_y_ - P.y, tg_x_ - P.x);
            RCLCPP_INFO(get_logger(),
                " [锁目标-单板] 路点 odom=(%.3f,%.3f) 距离=%.2f 方向偏差=%.1f°%s | 车 odom=(%.3f,%.3f)",
                tg_x_, tg_y_, bestd, best_ad * 180.0 / M_PI,
                degraded ? " [前方无同方向,退化最近]" : "", P.x, P.y);
            return true;
        }
        // 诊断: 选点失败, 打印聚类情况帮助定位(距离门 / 方向 / 稳定度)
        RCLCPP_WARN(get_logger(),
            " [锁目标失败] 簇数=%d lm_hits=%d 车odom=(%.2f,%.2f) wp=[%.1f,%.1f] dir_tol=%.0f°",
            (int)cs.size(), lm_hits_, P.x, P.y, wp_dmin_, wp_dmax_,
            dir_tol_ * 180.0 / M_PI);
        for (size_t i = 0; i < cs.size(); ++i) {
            double d = std::hypot(cs[i].ox - P.x, cs[i].oy - P.y);
            double ad = std::abs(wrap(std::atan2(cs[i].oy - P.y, cs[i].ox - P.x) - P.yaw));
            RCLCPP_WARN(get_logger(),
                "   簇%d: hits=%d 距车=%.2f 方向偏差=%.0f° odom=(%.3f,%.3f)%s",
                (int)i, cs[i].hits, d, ad * 180.0 / M_PI, cs[i].ox, cs[i].oy,
                (cs[i].hits < min_hits_) ? " [不稳定]" :
                (d < wp_dmin_ || d > wp_dmax_) ? " [距离门外]" :
                (ad > dir_tol_) ? " [方向不符]" : " [可候选]");
        }
        return false;   // 无新板
    }

    void pub_marker(double gx, double gy) {
        visualization_msgs::msg::Marker m;
        m.header.frame_id = "odom";
        m.header.stamp = this->now();
        m.ns = "odom_goal"; m.id = 0;
        m.type = visualization_msgs::msg::Marker::SPHERE;
        m.action = visualization_msgs::msg::Marker::ADD;
        m.pose.position.x = gx; m.pose.position.y = gy; m.pose.position.z = 0.0;
        m.pose.orientation.w = 1;
        m.scale.x = 0.25; m.scale.y = 0.25; m.scale.z = 0.25;
        m.color.r = is_landmark_ ? 0.2 : 1.0;
        m.color.g = 0.2; m.color.b = is_landmark_ ? 1.0 : 0.2;
        m.color.a = 0.9;
        marker_pub_->publish(m);
    }

    void run_control() {
        rclcpp::Time now = this->now();
        double dt = (last_ctrl_.nanoseconds() > 0) ? (now - last_ctrl_).seconds() : 0.0;
        if (dt < 0 || dt > 1.0) dt = 1.0 / control_hz_;   // 防首次/异常
        last_ctrl_ = now;
        geometry_msgs::msg::Twist cmd;

        if (odom_buf_.empty()) { cmd_pub_->publish(cmd); return; }
        const OdomSample& P = odom_buf_.back();

        // ---- 防撞(锁存+滞回): 有障碍完全停车等待, 必须持续清障 resume_after_ 秒后才恢复 ----
        //      避免"检测到就停、下一帧瞬间清障又走"的蠕动, 真正停住等障碍物离开
        if (phase_ == GO || phase_ == TURN || phase_ == PAUSE) {
            bool fresh = std::isfinite(obs_dist_) && (now - obs_stamp_).seconds() < 1.0;
            if (fresh && obs_dist_ < obstacle_dist_) {
                blocked_   = true;     // 触发: 锁死停车
                clear_dur_ = 0.0;
            }
            if (blocked_) {
                // 清障判定需满足: 数据新鲜 且 距离 > 阈值+滞回余量
                bool clear_now = fresh && (obs_dist_ > obstacle_dist_ + obs_clear_margin_);
                if (clear_now) {
                    clear_dur_ += dt;
                    if (clear_dur_ >= resume_after_) blocked_ = false;  // 持续清障够久, 解除
                } else {
                    clear_dur_ = 0.0;   // 又出现障碍/仍过近, 重置计时
                }
                if (blocked_) {
                    cmd.linear.x = 0.0; cmd.angular.z = 0.0;
                    cmd_pub_->publish(cmd);
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                        " [防撞停车] 最近障碍=%.2f m (<%.2f) 停车等待, 清障后约%.1fs恢复",
                        obs_dist_, obstacle_dist_, std::max(0.0, resume_after_ - clear_dur_));
                    return;
                }
            }
        }

        if (phase_ == SETTLE) {
            cmd_pub_->publish(cmd);   // 原地等待
            if (!started_) { phase_start_ = now; started_ = true; }

            double elapsed = (now - phase_start_).seconds();
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                " [等待] %.1f/%.1fs  odom=(%.3f,%.3f,%.2f)  已采集 %d 点",
                elapsed, settle_t_, P.x, P.y, P.yaw, (int)wait_pts_.size());

            if (elapsed >= settle_t_) {
                if (lock_target(P)) {
                    phase_ = GO; started_ = false;
                } else if (wait_pts_.size() < (size_t)min_pts_) {
                    phase_start_ = now;   // 点不够, 继续等
                    RCLCPP_WARN(get_logger(),
                        " 采集点不足(< %d), 继续等待反光板稳定", min_pts_);
                } else {
                    phase_ = DONE;        // 有板但都访问过 -> 结束
                }
            }
            return;
        }

        if (phase_ == PAUSE) {
            cmd.linear.x = 0.0; cmd.angular.z = 0.0;
            double dt = (now - pause_start_).seconds();
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
                " [停顿] %.2f/%.2fs %s", dt, pause_at_goal_,
                is_landmark_ ? "停稳后转向" : "停稳后识别下一站");
            cmd_pub_->publish(cmd);
            if (dt >= pause_at_goal_) {
                if (is_landmark_) {
                    // 用停稳后的 yaw 设目标, 转向起点更准(区分到点误差 vs 转向误差)
                    turn_target_yaw_ = wrap(P.yaw + lm_turn_dir_ * turn_ang_);
                    phase_ = TURN; started_ = false;
                } else {
                    wait_pts_.clear();
                    reset_landmark_();
                    phase_ = SETTLE; started_ = false;
                }
            }
            return;
        }

        if (phase_ == TURN) {
            double e = wrap(turn_target_yaw_ - P.yaw);
            double w_raw = std::clamp(Kyaw_ * e, -w_max_, w_max_);
            w_ = cmd_alpha_ * w_raw + (1.0 - cmd_alpha_) * w_;
            cmd.angular.z = w_; cmd.linear.x = 0.0;
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
                " [转弯] 目标yaw=%.2f 当前yaw=%.2f 剩余=%.1f° w=%.3f",
                turn_target_yaw_, P.yaw, e * 180.0 / M_PI, w_);
            if (std::abs(e) <= tol_yaw_) {
                RCLCPP_INFO(get_logger(), " [转弯完成] yaw=%.2f -> 继续识别下一站", P.yaw);
                wait_pts_.clear();
                reset_landmark_();
                phase_ = SETTLE; started_ = false;
            }
            cmd_pub_->publish(cmd);
            return;
        }

        if (phase_ == DONE) {
            if (!done_printed_) {
                done_printed_ = true;
                RCLCPP_INFO(get_logger(), " [完成] 共到达 %d 个反光板:",
                            (int)visited_.size());
                for (size_t i = 0; i < visited_.size(); ++i) {
                    double e = visit_err_[i];
                    RCLCPP_INFO(get_logger(),
                        "   第 %d 站: 目标/到达=(%.3f,%.3f)  误差=%.3f m%s",
                        (int)i + 1, visited_[i].first, visited_[i].second, e,
                        visit_turn_[i] ? " (地标-转弯)" : "");
                }
                RCLCPP_INFO(get_logger(), " 当前车 odom=(%.3f,%.3f) 静止", P.x, P.y);
            }
            cmd_pub_->publish(cmd);
            return;
        }

        // ---- GO: 纯 odom PID 朝固定目标 (始终驱动, 直到到位) ----
        pub_marker(tg_x_, tg_y_);

        double ex = tg_x_ - P.x, ey = tg_y_ - P.y;
        double dist = std::hypot(ex, ey);
        double heading = std::atan2(ey, ex);
        double yaw_err = wrap(tg_yaw_ - P.yaw);
        double h_err = wrap(heading - P.yaw);

        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 300,
            " [导航] odom=(%.3f,%.3f,%.2f) %s 目标=(%.3f,%.3f) "
            "dist=%.3f heading=%.2f yaw_err=%.2f",
            P.x, P.y, P.yaw, is_landmark_ ? "[地标]" : "[路点]",
            tg_x_, tg_y_, dist, heading, yaw_err);

        double v_raw, w_raw;
        w_raw = Kyaw_ * h_err;
        double v_tar = std::clamp(Kv_ * dist, 0.0, v_max_);
        v_raw = v_tar * std::max(0.0, std::cos(h_err));
        w_raw = std::clamp(w_raw, -w_max_, w_max_);

        w_ = cmd_alpha_ * w_raw + (1.0 - cmd_alpha_) * w_;
        v_ = cmd_alpha_ * v_raw + (1.0 - cmd_alpha_) * v_;

        if (dist <= tol_xy_) {
            double err = std::hypot(P.x - tg_x_, P.y - tg_y_);
            visited_.push_back({tg_x_, tg_y_});
            visit_err_.push_back(err);
            visit_turn_.push_back(is_landmark_);
            RCLCPP_INFO(get_logger(),
                " [到站] 目标=(%.3f,%.3f) 实际到达=(%.3f,%.3f) 误差=%.3f m%s",
                tg_x_, tg_y_, P.x, P.y, err,
                is_landmark_ ? " (地标)" : "");

            if (is_landmark_) {
                // 地标: 把整组每块板都标记为已访问(排除)
                for (int k = 0; k < lm_n_ && k < LM_MAX_; ++k)
                    if (lm_slot_h_[k] > 0) {
                        visited_.push_back({lm_slot_x_[k]/lm_slot_h_[k],
                                            lm_slot_y_[k]/lm_slot_h_[k]});
                        visit_err_.push_back(0.0);
                        visit_turn_.push_back(false);
                    }
            }
            // 先原地停 pause_at_goal_ 秒(区分"到点误差"与"转向误差"), 再决定转向/下一站
            phase_ = PAUSE; pause_start_ = now; started_ = false;
            cmd.linear.x = 0.0; cmd.angular.z = 0.0;
        } else {
            cmd.linear.x = v_; cmd.angular.z = w_;
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 300,
                "        -> v=%.3f w=%.3f", v_, w_);
        }
        cmd_pub_->publish(cmd);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr board_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    double settle_t_ = 5.0, cluster_r_ = 0.30, skip_r_ = 0.5, tol_xy_ = 0.12, tol_yaw_ = 0.12;
    double lm_dmin_ = 0.10, lm_dmax_ = 0.30, lm_lat_ratio_ = 1.5, turn_ang_ = 1.396, v_max_ = 0.12, w_max_ = 0.30;
    double dir_tol_ = 1.047;   // 普通路点"同方向"容差(rad, 默认 ±60°)
    double wp_dmin_ = 2.0, wp_dmax_ = 2.5;   // 普通路点距离门(m)
    int    min_pts_ = 10, min_hits_ = 4, turn_2_dir_ = 1, turn_3_dir_ = -1;
    double Kv_ = 0.25, Kyaw_ = 1.2, cmd_alpha_ = 0.5;
    double control_hz_ = 30.0;

    double tg_x_ = 0, tg_y_ = 0, tg_yaw_ = 0;     // 锁定目标(odom)
    bool is_landmark_ = false;
    double turn_target_yaw_ = 0;                    // TURN 阶段目标 yaw
    bool started_ = false;
    rclcpp::Time phase_start_;
    bool done_printed_ = false;

    std::vector<std::pair<double,double>> visited_;
    std::vector<double> visit_err_;
    std::vector<bool>   visit_turn_;

    std::deque<OdomSample> odom_buf_;
    double w_ = 0.0, v_ = 0.0;

    // 防撞(订阅 /scan)
    std::string scan_topic_ = "/scan";
    double obstacle_dist_ = 0.15;            // 最近障碍<此值(m)触发停车
    double obs_clear_margin_ = 0.05;         // 滞回余量: 需 > obstacle_dist_+此值 才算清障
    double resume_after_ = 0.5;              // 持续清障此秒数后才恢复前进(防抖动误恢复)
    double obs_dist_ = 1e9;                  // 当前最近障碍距离(无/无效数据=1e9)
    rclcpp::Time obs_stamp_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    bool   blocked_   = false;               // 防撞锁存: true=已停车等待, 须持续清障才解除
    double clear_dur_ = 0.0;                 // 当前"持续清障"已累计秒数
    rclcpp::Time last_ctrl_;                 // 控制周期 dt 计时
    // 到站停顿
    double pause_at_goal_ = 0.5;             // 到站后原地停秒数(区分到点/转向误差)
    rclcpp::Time pause_start_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdomNavNode>());
    rclcpp::shutdown();
    return 0;
}
