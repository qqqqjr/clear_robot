// 基于 pointcloud_to_laserscan_node.cpp 修改，增加强度过滤
// 部署: 拷贝到 humble 分支的同名文件，重新编译

// ---- 新增: intensity 参数声明（在构造函数里加到 declare_parameter 区域） ----
// int_min_ = this->declare_parameter("intensity_min", 0.0);
// int_max_ = this->declare_parameter("intensity_max", std::numeric_limits<double>::max());

// ---- 新增: 成员变量（加到类定义） ----
// double int_min_;
// double int_max_;

// ========== 修改 cloudCallback 中的迭代循环 ==========
// 原代码:
//   for (sensor_msgs::PointCloud2ConstIterator<float> iter_x(...), iter_y(...), iter_z(...);
//        iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) { ... }
//
// 改为:
//   bool has_intensity = false;
//   for (const auto &f : cloud_msg->fields)
//     if (f.name == "intensity") { has_intensity = true; break; }
//   auto iter_i = has_intensity
//       ? std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(*cloud_msg, "intensity")
//       : nullptr;
//
//   for (sensor_msgs::PointCloud2ConstIterator<float>
//         iter_x(*cloud_msg, "x"), iter_y(*cloud_msg, "y"), iter_z(*cloud_msg, "z");
//        iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
//   {
//     if (has_intensity) ++(*iter_i);
//     ... 原有 nan/height/range/angle 检查 ...
//
//     // ===== 新增: 强度过滤 =====
//     if (has_intensity) {
//       float intens = **iter_i;
//       if (intens < int_min_ || intens > int_max_) continue;
//     }
//     // =========================
//
//     ... 原有 range < scan_msg->ranges[index] 写入 ...
//   }
