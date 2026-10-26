/**
 * reflector_pcl 导航控制器: 直线段反光板引导（v5, 解耦+延迟补偿+PD）
 *
 * 输入: /reflector_centers_bl  (sensor_msgs/PointCloud2, base_link 系, 带激光时刻 stamp)
 *       /odom                  (nav_msgs/Odometry, 用于检测延迟补偿)
 * 输出: /cmd_vel                (geometry_msgs/Twist)
 *
 * 相对 v4 的关键改动:
 *   1) 控制/检测解耦: cb 只解析存板, run_control 用固定 30Hz 定时器跑,
 *      控制频率不再被检测发布频率卡住(检测卡一帧, 控制仍按 30Hz 续算)。
 *   2) 砍掉 fit_alpha 重复低通: detector 的 track 已平滑, 控制器再低通纯加滞后。
 *   3) odom 延迟补偿(治本): 用 now-stamp 算真实检测延迟 Δt, 把"激光时刻看到的
 *      板位置"按车自身的 odom 运动前推到"当前时刻", 反馈不再滞后。
 *   4) P -> PD: 对 phi 加微分项 -Kd*dphi/dt, 形成阻尼压末端摆头、加速收敛。
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>
#include <deque>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct Board { float x, y, d; };
struct OdomSample { rclcpp::Time t; double x = 0, y = 0, yaw = 0; };

class ReflectorNavNode : public rclcpp::Node {
public:
    ReflectorNavNode() : Node("reflector_nav") {
        declare_parameter("stop_distance", 1.5);      // 停在板前的沿线距离(>盲区1.3)
        declare_parameter("stop_tol", 0.12);          // 到位判断余量
        declare_parameter("fit_min_boards", 2);       // 拟合所需最少板数
        declare_parameter("align_phi", 0.10);         // 到位所需朝向阈值(rad)
        declare_parameter("v_min", 0.03);
        declare_parameter("v_max", 0.12);
        declare_parameter("w_min", 0.03);
        declare_parameter("w_max", 0.18);
        declare_parameter("Kv", 0.12);       // 前进比例增益 (1/s)
        declare_parameter("K_head", 1.0);    // 朝向板列(对齐)增益
        declare_parameter("K_lat", 0.7);     // 横向偏移(贴线)增益
        declare_parameter("Kd", 0.10);       // 朝向微分(阻尼)增益 -> 压摆头
        declare_parameter("dphi_max", 1.5);  // 微分项限幅, 防板闪烁时 dphi 爆
        declare_parameter("hold_time", 10.0);// 到位后保持(停车)秒数
        declare_parameter("cmd_alpha", 0.5); // 控制量(w,v)低通系数(仅剩一层)
        declare_parameter("deadband_phi", 0.02);
        declare_parameter("deadband_perp", 0.05);
        declare_parameter("board_topic", std::string("/reflector_centers_bl"));
        declare_parameter("cmd_topic", std::string("/cmd_vel"));
        declare_parameter("odom_topic", std::string("/odom"));
        declare_parameter("control_hz", 30.0);    // 控制定时器频率(与检测解耦)
        declare_parameter("max_pred_age", 0.5);   // 观测超过此时长(s)视为丢失/无板

        stop_dist_  = get_parameter("stop_distance").as_double();
        stop_tol_   = get_parameter("stop_tol").as_double();
        fit_min_    = get_parameter("fit_min_boards").as_int();
        align_phi_  = get_parameter("align_phi").as_double();
        v_min_ = get_parameter("v_min").as_double();
        v_max_ = get_parameter("v_max").as_double();
        w_min_ = get_parameter("w_min").as_double();
        w_max_ = get_parameter("w_max").as_double();
        Kv_    = get_parameter("Kv").as_double();
        K_head_= get_parameter("K_head").as_double();
        K_lat_ = get_parameter("K_lat").as_double();
        Kd_    = get_parameter("Kd").as_double();
        dphi_max_ = get_parameter("dphi_max").as_double();
        hold_time_  = get_parameter("hold_time").as_double();
        cmd_alpha_  = get_parameter("cmd_alpha").as_double();
        db_phi_ = get_parameter("deadband_phi").as_double();
        db_perp_= get_parameter("deadband_perp").as_double();
        auto board_topic = get_parameter("board_topic").as_string();
        auto cmd_topic   = get_parameter("cmd_topic").as_string();
        auto odom_topic  = get_parameter("odom_topic").as_string();
        control_hz_ = get_parameter("control_hz").as_double();
        max_age_    = get_parameter("max_pred_age").as_double();

        board_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            board_topic, 10,
            std::bind(&ReflectorNavNode::cb, this, std::placeholders::_1));
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, 50,
            [this](const nav_msgs::msg::Odometry::SharedPtr m) {
                OdomSample s;
                s.t = m->header.stamp;
                s.x = m->pose.pose.position.x;
                s.y = m->pose.pose.position.y;
                s.yaw = this->yaw_of(m->pose.pose.orientation);
                odom_buf_.push_back(s);
                while (odom_buf_.size() > 2 &&
                       (this->now() - odom_buf_.front().t).seconds() > 5.0)
                    odom_buf_.pop_front();
                odom_ready_ = odom_buf_.size() >= 2;
            });
        cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);

        control_timer_ = create_wall_timer(
            std::chrono::duration<double>(1.0 / control_hz_),
            std::bind(&ReflectorNavNode::run_control, this));
        last_run_ = now();

        RCLCPP_INFO(get_logger(),
            "reflector_nav v5: stop=%.2f tol=%.2f Kv=%.2f Kh=%.2f Kl=%.2f Kd=%.2f "
            "v[%.2f,%.2f] w[%.2f,%.2f] ctrl=%.0fHz odom=%s",
            stop_dist_, stop_tol_, Kv_, K_head_, K_lat_, Kd_,
            v_min_, v_max_, w_min_, w_max_, control_hz_, odom_ready_ ? "y" : "n");
    }

private:
    // ---------- 回调: 仅解析并存最新观测 ----------
    void cb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
        std::vector<Board> boards;
        sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
        for (; it_x != it_x.end(); ++it_x, ++it_y) {
            float x = *it_x, y = *it_y;
            boards.push_back({x, y, static_cast<float>(
                std::hypot(static_cast<double>(x), static_cast<double>(y)))});
        }
        latest_boards_ = std::move(boards);
        latest_stamp_  = msg->header.stamp;
        have_latest_   = true;
    }

    // ---------- odom 延迟补偿 ----------
    // 板在激光时刻 t0 位于 base_link(t0) 下 (x0,y0); 用当前 odom 把车从 t0 前推至
    // 当前 t1(位移=-v*dt, 转角=-w*dt), 得到板在 base_link(t1) 下的坐标 (x1,y1)。
    // 用 odom 绝对位姿差补偿: p1 = O1^{-1} * O0 * p0
    //   O0 = 激光时刻(latest_stamp_)附近 odom 位姿, O1 = 最新 odom 位姿(≈当前)
    //   不依赖 twist, 即使 odom 不发速度也准。
    void compensate(double x0, double y0, double& x1, double& y1) const {
        if (odom_buf_.size() < 2) { x1 = x0; y1 = y0; return; }   // 样本不足则不补偿
        const OdomSample& O0 = nearest_odom(latest_stamp_);
        const OdomSample& O1 = odom_buf_.back();
        double c0 = std::cos(O0.yaw), s0 = std::sin(O0.yaw);
        double wx = c0 * x0 - s0 * y0 + O0.x;     // O0 * p0
        double wy = s0 * x0 + c0 * y0 + O0.y;
        double c1 = std::cos(O1.yaw), s1 = std::sin(O1.yaw);
        x1 =  c1 * (wx - O1.x) + s1 * (wy - O1.y);   // O1^{-1}
        y1 = -s1 * (wx - O1.x) + c1 * (wy - O1.y);
    }

    const OdomSample& nearest_odom(const rclcpp::Time& t) const {
        size_t best = 0; double best_dt = 1e18;
        for (size_t i = 0; i < odom_buf_.size(); ++i) {
            double d = std::abs((odom_buf_[i].t - t).seconds());
            if (d < best_dt) { best_dt = d; best = i; }
        }
        return odom_buf_[best];
    }

    static double yaw_of(const geometry_msgs::msg::Quaternion& q) {
        return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    }
    static double wrap(double a) {
        while (a >  M_PI) a -= 2.0 * M_PI;
        while (a < -M_PI) a += 2.0 * M_PI;
        return a;
    }

    // ---------- 无有效观测时处理 ----------
    void handle_no_board() {
        geometry_msgs::msg::Twist cmd;   // 零速
        if (state_ == DONE) {
            cmd_pub_->publish(cmd);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, " 已完成全部地标，静止");
            return;
        }
        if (state_ == HOLD && last_landmark_) {     // 保持中丢板 -> 收尾
            state_ = DONE;
            cmd_pub_->publish(cmd);
            RCLCPP_INFO(get_logger(), " 完成最后地标，静止");
            return;
        }
        cmd_pub_->publish(cmd);
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, " 无前方板，停车保持");
    }

    // ---------- 主控制循环(固定频率) ----------
    void run_control() {
        rclcpp::Time now = this->now();

        if (!have_latest_ ||
            (now - latest_stamp_) > rclcpp::Duration::from_seconds(max_age_)) {
            handle_no_board();
            last_run_ = now;
            return;
        }

        // 延迟补偿改用 odom 绝对位姿差(见 compensate), 不再需要显式 Δt

        // 延迟补偿: 每块板前推到当前时刻, 再筛前方(x>0)
        std::vector<Board> boards;
        for (auto& b : latest_boards_) {
            double x1, y1;
            compensate(b.x, b.y, x1, y1);
            if (x1 > 0.0)
                boards.push_back({(float)x1, (float)y1,
                    (float)std::hypot(x1, y1)});
        }
        std::sort(boards.begin(), boards.end(),
                  [](const Board& a, const Board& b) { return a.d < b.d; });

        if (boards.empty()) { handle_no_board(); last_run_ = now; return; }

        geometry_msgs::msg::Twist cmd;   // 默认零

        if (state_ == DONE) {
            cmd_pub_->publish(cmd);
            RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000, " 已完成全部地标，静止");
            last_run_ = now;
            return;
        }

        // ---------- 拟合板列直线 (>=2 板) ----------
        bool have_fit = static_cast<int>(boards.size()) >= fit_min_;
        double phi = 0.0, perp = 0.0;
        double s_robot = 0.0, s_target = 0.0;
        int    target_idx = -1;
        double d_stop = stop_dist_;

        if (have_fit) {
            double mx = 0.0, my = 0.0;
            for (auto& b : boards) { mx += b.x; my += b.y; }
            mx /= boards.size(); my /= boards.size();
            double Sxx = 0.0, Sxy = 0.0, Syy = 0.0;
            for (auto& b : boards) {
                double dx = b.x - mx, dy = b.y - my;
                Sxx += dx*dx; Sxy += dx*dy; Syy += dy*dy;
            }
            double theta = 0.5 * std::atan2(2.0 * Sxy, Sxx - Syy);
            double ux = std::cos(theta), uy = std::sin(theta);
            if (ux < 0.0) { ux = -ux; uy = -uy; }
            phi  = std::atan2(uy, ux);
            perp = mx * uy - my * ux;
            s_robot = -(mx * ux + my * uy);
            mx_last_ = mx; my_last_ = my; ux_last_ = ux; uy_last_ = uy;

            double best = 1e9;
            for (size_t i = 0; i < boards.size(); ++i) {
                double s_b = (boards[i].x - mx) * ux + (boards[i].y - my) * uy;
                if (skipping_ && s_b < skip_s_ + 0.5) continue;
                if (s_b > s_robot + 1e-3 && s_b < best) { best = s_b; target_idx = (int)i; }
            }
            if (target_idx >= 0) { s_target = best; d_stop = s_target - s_robot; }
            else { d_stop = stop_dist_; }
        } else {
            target_idx = 0;
            phi  = std::atan2(boards[0].y, boards[0].x);
            perp = 0.0;
            d_stop = boards[0].d;
        }

        // 直接用观测(已无 fit_alpha 重复低通), PD 用当前值
        double phi_c = phi, perp_c = perp;

        // ---------- 微分项(阻尼) ----------
        double dt_run = (now - last_run_).seconds();
        dt_run = std::clamp(dt_run, 0.01, 0.2);
        if (!have_fit || !prev_fit_d_) phi_prev_ = phi_c;   // 重置, 避免 dphi 跳变
        double dphi = std::clamp(wrap(phi_c - phi_prev_) / dt_run, -dphi_max_, dphi_max_);
        phi_prev_ = phi_c;
        prev_fit_d_ = have_fit;

        // ---------- 控制量 (PD) ----------
        double w_raw = K_head_ * phi_c - K_lat_ * perp_c - Kd_ * dphi;
        if (std::abs(phi_c) < db_phi_ && std::abs(perp_c) < db_perp_) w_raw = 0.0;
        w_raw = std::clamp(w_raw, -w_max_, w_max_);
        w_ = cmd_alpha_ * w_raw + (1.0 - cmd_alpha_) * w_;
        if (state_ == APPROACH && std::abs(w_) < w_min_ &&
            (std::abs(phi_c) > db_phi_ || std::abs(perp_c) > db_perp_))
            w_ = (w_ >= 0.0 ? w_min_ : -w_min_);

        double v_raw = Kv_ * (d_stop - stop_dist_);
        v_raw = std::clamp(v_raw, 0.0, v_max_);
        if (state_ == APPROACH && v_raw < v_min_ && d_stop > stop_dist_ + stop_tol_)
            v_raw = v_min_;
        v_ = cmd_alpha_ * v_raw + (1.0 - cmd_alpha_) * v_;

        bool aligned = (std::abs(phi_c) < align_phi_) &&
                       (std::abs(perp_c) < (db_perp_ + 0.15));
        bool at_stop = (d_stop <= stop_dist_ + stop_tol_) && aligned;

        // ---------- 状态机 ----------
        if (state_ == APPROACH) {
            if (!at_stop) {
                cmd.linear.x = v_; cmd.angular.z = w_;
                cmd_pub_->publish(cmd);
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                    " [跟踪] d=%.2f phi=%.2f perp=%.2f dphi=%.2f -> v=%.2f w=%.2f%s",
                    d_stop, phi_c, perp_c, dphi, v_, w_,
                    (have_fit ? "" : "(单板)"));
            } else {
                state_ = HOLD; hold_start_ = now;
                skipping_ = true;
                skip_s_   = (have_fit && target_idx >= 0) ? s_target : boards[0].d;
                last_landmark_ = true;
                if (have_fit) {
                    for (size_t i = 0; i < boards.size(); ++i) {
                        double s_b = (boards[i].x - mx_last_) * ux_last_ + (boards[i].y - my_last_) * uy_last_;
                        if (s_b > s_target + 1e-3) { last_landmark_ = false; break; }
                    }
                }
                cmd_pub_->publish(cmd);
                RCLCPP_INFO(get_logger(),
                    " [到位] 停车 d=%.2f phi=%.2f perp=%.2f%s",
                    d_stop, phi_c, perp_c, last_landmark_ ? " (最后地标)" : "");
            }
        }
        else if (state_ == HOLD) {
            cmd.linear.x = 0.0;
            cmd.angular.z = w_;   // 保持期间仍用角速度原地对齐
            cmd_pub_->publish(cmd);
            double el = (now - hold_start_).seconds();
            if (el < hold_time_) {
                RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
                    " 到位停车 HOLD %.1f/%.1f s", el, hold_time_);
            } else {
                if (last_landmark_) {
                    state_ = DONE;
                    RCLCPP_INFO(get_logger(), " 完成最后地标，静止");
                } else {
                    state_ = APPROACH;
                    RCLCPP_INFO(get_logger(), " 前往下一地标");
                }
            }
        }
        last_run_ = now;
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr board_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    double stop_dist_ = 1.5, stop_tol_ = 0.12;
    int    fit_min_ = 2;
    double align_phi_ = 0.10;
    double v_min_ = 0.03, v_max_ = 0.12, w_min_ = 0.03, w_max_ = 0.18;
    double Kv_ = 0.12, K_head_ = 1.0, K_lat_ = 0.7, Kd_ = 0.10;
    double hold_time_ = 10.0;
    double cmd_alpha_ = 0.5;
    double dphi_max_ = 1.5;
    double db_phi_ = 0.02, db_perp_ = 0.05;
    double control_hz_ = 30.0, max_age_ = 0.5;

    enum State { APPROACH, HOLD, DONE };
    State state_ = APPROACH;
    bool  last_landmark_ = false;
    bool  skipping_ = false;
    double skip_s_ = -1e9;
    double phi_prev_ = 0.0;            // 上一控制帧 phi(用于微分)
    bool  prev_fit_d_ = false;         // 上一帧是否多板(微分重置)
    double w_ = 0.0, v_ = 0.0;
    rclcpp::Time hold_start_;
    double mx_last_ = 0.0, my_last_ = 0.0, ux_last_ = 1.0, uy_last_ = 0.0;

    // 观测缓存(由 cb 更新, run_control 消费)
    std::vector<Board> latest_boards_;
    rclcpp::Time latest_stamp_;
    bool have_latest_ = false;

    // odom 样本缓冲(延迟补偿用, 绝对位姿差法)
    std::deque<OdomSample> odom_buf_;
    bool odom_ready_ = false;

    rclcpp::Time last_run_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ReflectorNavNode>());
    rclcpp::shutdown();
    return 0;
}
