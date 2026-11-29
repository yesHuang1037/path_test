#pragma once
#include "single_path_publisher/planner.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace single_path_publisher {
struct Messages {
    nav_msgs::msg::Path search, simplified, optimized;
    nav_msgs::msg::OccupancyGrid map;
    visualization_msgs::msg::MarkerArray markers;
    diagnostic_msgs::msg::DiagnosticArray status;
};
Messages makeMessages(const Config& config, const cv::Mat& map, const PlanningResult& result);
// 每轮只刷新头；几何和规划诊断在 makeMessages 中固定。
void stampMessages(Messages& messages, const builtin_interfaces::msg::Time& stamp);
}  // namespace single_path_publisher
