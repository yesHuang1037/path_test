#include "single_path_publisher/messages.hpp"
#include <algorithm>

namespace single_path_publisher {
namespace {
using Marker = visualization_msgs::msg::Marker;
geometry_msgs::msg::Point point(float x, float y) {
    geometry_msgs::msg::Point p; p.x = x; p.y = y; return p;
}
nav_msgs::msg::Path pathMessage(const Path& path, const std::string& frame) {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = frame;
    if (!finitePath(path)) return msg;
    for (const auto& p : path) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = frame;
        pose.pose.position = point(p.x(), p.y());
        pose.pose.orientation.w = 1.;
        msg.poses.push_back(pose);
    }
    return msg;
}
Marker marker(const Config& c, const char* ns, int id, int type) {
    Marker m;
    m.header.frame_id = c.frame_id;
    m.ns = ns; m.id = id; m.type = type; m.action = Marker::ADD;
    m.pose.orientation.w = 1.;
    m.color.a = 1.f;
    return m;
}
template<class T>
void value(diagnostic_msgs::msg::DiagnosticStatus& status, const char* name, const T& data) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = name;
    kv.value = std::to_string(data);
    status.values.push_back(kv);
}
void textValue(diagnostic_msgs::msg::DiagnosticStatus& status, const char* name, const std::string& data) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = name; kv.value = data; status.values.push_back(kv);
}
}  // namespace

Messages makeMessages(const Config& c, const cv::Mat& map, const PlanningResult& r) {
    Messages m;
    m.status.header.frame_id = c.frame_id;
    auto stages = r.stages;
    // 不向 ROS 发送非有限几何；保留原求解器诊断并单独标记转换失败。
    const auto invalidate = [&stages](size_t index, const char* reason) {
        stages[index].state = State::Failure;
        stages[index].reason = reason;
    };
    if (!finitePath(r.search_path)) invalidate(1, "nonfinite_search_output");
    if (!finitePath(r.simplified_path)) invalidate(2, "nonfinite_simplified_output");
    if (!finitePath(r.backend.path)) invalidate(3, "nonfinite_optimized_output");
    if (!finiteCorridor(r.backend.corridor)) invalidate(3, "invalid_corridor_output");
    m.search = pathMessage(r.search_path, c.frame_id);
    m.simplified = pathMessage(r.simplified_path, c.frame_id);
    m.optimized = pathMessage(r.backend.path, c.frame_id);
    m.map.header.frame_id = c.frame_id;
    m.map.info.width = map.cols; m.map.info.height = map.rows;
    m.map.info.resolution = c.resolution;
    m.map.info.origin.orientation.w = 1.;
    m.map.data.reserve(map.total());
    for (int y = 0; y < map.rows; ++y) for (int x = 0; x < map.cols; ++x)
        m.map.data.push_back(map.at<unsigned char>(y, x) == 0 ? 100 : 0);

    // 稳定 ID 加清理指令，确保空走廊不会留下上一份结果。
    auto clear = marker(c, "clear", 0, Marker::LINE_LIST);
    clear.action = Marker::DELETEALL;
    m.markers.markers.push_back(clear);
    for (int i = 0; i < 2; ++i) {
        const auto& p = i == 0 ? c.start : c.goal;
        auto input = marker(c, "inputs", i, Marker::SPHERE);
        input.pose.position = point(p.x(), p.y());
        input.scale.x = input.scale.y = input.scale.z = 0.18;
        input.color.r = i == 0 ? 0.1f : 1.f;
        input.color.g = i == 0 ? 1.f : 0.3f;
        input.color.b = 0.2f;
        m.markers.markers.push_back(input);
    }
    if (finiteCorridor(r.backend.corridor)) {
        auto boxes = marker(c, "corridor", 0, Marker::LINE_LIST);
        boxes.scale.x = 0.025;
        boxes.color.r = 0.2f; boxes.color.g = 0.55f; boxes.color.b = 1.f;
        for (const auto& b : r.backend.corridor) {
            const std::array<geometry_msgs::msg::Point, 4> corners = {
                point(b[0], b[1]), point(b[2], b[1]), point(b[2], b[3]), point(b[0], b[3])};
            for (size_t i = 0; i < 4; ++i) {
                boxes.points.push_back(corners[i]); boxes.points.push_back(corners[(i+1)%4]);
            }
        }
        if (!boxes.points.empty()) m.markers.markers.push_back(boxes);
    }
    const bool success = std::all_of(stages.begin(), stages.end(), [](const auto& s) {
        return s.state == State::Success;
    });
    std::string reason = "success";
    const std::array<const char*, 4> names = {"input", "search", "simplify", "optimize"};
    for (size_t i = 0; i < stages.size(); ++i) if (stages[i].state == State::Failure) {
        reason = std::string(names[i]) + ": " + stages[i].reason; break;
    }
    if (!success && reason == "success") reason = "planning_incomplete";
    auto label = marker(c, "status", 0, Marker::TEXT_VIEW_FACING);
    label.pose.position.x = map.cols * c.resolution * 0.5;
    label.pose.position.y = map.rows * c.resolution + 0.4;
    label.scale.z = 0.3;
    label.color.r = success ? 0.15f : 1.f; label.color.g = success ? 1.f : 0.3f;
    label.text = success ? "SUCCESS" : "FAILURE: " + reason + " (debug only)";
    m.markers.markers.push_back(label);

    using Diagnostic = diagnostic_msgs::msg::DiagnosticStatus;
    Diagnostic summary;
    summary.name = "planning"; summary.hardware_id = "single_path_publisher";
    summary.level = success ? Diagnostic::OK : Diagnostic::ERROR;
    summary.message = success ? "success" : "failure: " + reason + "; results are for debugging only";
    value(summary, "planning_runs", 1);
    m.status.status.push_back(summary);
    for (size_t i = 0; i < stages.size(); ++i) {
        Diagnostic status;
        status.name = names[i]; status.hardware_id = summary.hardware_id;
        status.level = stages[i].state == State::Success ? Diagnostic::OK :
            (stages[i].state == State::Failure ? Diagnostic::ERROR : Diagnostic::WARN);
        status.message = stages[i].reason;
        textValue(status, "state", stateName(stages[i].state));
        value(status, "elapsed_ms", stages[i].elapsed_ms);
        if (i == 3) {
            value(status, "solver_success", r.backend.success);
            textValue(status, "exit_reason", r.backend.exitReason);
            textValue(status, "backend_failure", r.backend.backendFailure);
            value(status, "iterations", r.backend.iter);
            value(status, "solver_time_s", r.backend.time);
            value(status, "collision_segments", r.backend.collisionSegments);
            value(status, "iteration_limit_reached", r.backend.iterationLimitReached);
            value(status, "time_limit_reached", r.backend.timeLimitReached);
            value(status, "osqp_axis", r.backend.osqpAxis);
            value(status, "osqp_status", r.backend.osqpStatus);
            value(status, "osqp_error", r.backend.osqpError);
        }
        m.status.status.push_back(status);
    }
    return m;
}

void stampMessages(Messages& m, const builtin_interfaces::msg::Time& stamp) {
    for (auto* path : {&m.search, &m.simplified, &m.optimized}) {
        path->header.stamp = stamp;
        for (auto& pose : path->poses) pose.header.stamp = stamp;
    }
    m.map.header.stamp = stamp;
    m.status.header.stamp = stamp;
    for (auto& marker : m.markers.markers) marker.header.stamp = stamp;
}
}  // namespace single_path_publisher
