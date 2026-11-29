#include "single_path_publisher/planner.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace single_path_publisher {
namespace {
using Clock = std::chrono::steady_clock;
void finish(Stage& stage, Clock::time_point begin, bool ok, const std::string& reason) {
    stage.state = ok ? State::Success : State::Failure;
    stage.reason = reason;
    stage.elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}
}  // namespace
const char* stateName(State state) {
    switch (state) {
        case State::Success: return "success";
        case State::Failure: return "failure";
        default: return "not_executed";
    }
}
bool finitePath(const Path& path) {
    return std::all_of(path.begin(), path.end(), [](const auto& p) { return p.allFinite(); });
}
bool finiteCorridor(const std::vector<MinimumSnap::PointPair>& corridor) {
    return std::all_of(corridor.begin(), corridor.end(), [](const auto& box) {
        return std::all_of(box.begin(), box.end(), [](float v) { return std::isfinite(v); }) &&
               box[0] <= box[2] && box[1] <= box[3];
    });
}

Planner::Planner(const Config& config) : config_(config) {
    validateConfig(config_);
    auto image = cv::imread(config_.image.string(), cv::IMREAD_GRAYSCALE);
    if (image.empty() || image.type() != CV_8UC1)
        throw std::runtime_error("cannot read grayscale map: " + config_.image.string());
    if (image.total() > static_cast<size_t>(std::numeric_limits<int>::max()) ||
        !std::isfinite(image.cols * config_.resolution) ||
        !std::isfinite(image.rows * config_.resolution))
        throw std::runtime_error("map dimensions exceed algorithm range: " + config_.image.string());
    // 仅在地图入口翻转一次；算法、OccupancyGrid 和所有几何结果共享此行序。
    cv::flip(image, map_, 0);
    applyParameters();
}

void Planner::applyParameters() {
    astar_.setMap(map_.cols, map_.rows, map_.ptr<unsigned char>());
    astar_.setMapping(config_.resolution);
    astar_.setOriginPos(0.f, 0.f);
    astar_.setMaskNumLayers(config_.mask_layers);
    const float gain = config_.cost_gain, offset = config_.cost_offset;
    astar_.setCostField(config_.cost_radius, [gain, offset](float distance) {
        return gain / (offset + distance);
    });
    astar_.initCostMap();
    solver_.setMap(map_, config_.resolution, 0.f, 0.f);
    solver_.setOrder(config_.order);
    solver_.setMaxDx(config_.max_derivative);
    solver_.setTL(config_.time_limit);
    input_.setBackend(MinimumSnap::Backend::OSQPCorridor);
    input_.setNormTime(true);
    input_.setInitVel(Eigen::Vector2f::Zero());
    input_.setCollisionCheckIter(config_.max_iterations);
    input_.setMaxSpeed(config_.reference_speed);
    input_.setMaxAcc(config_.reference_acceleration);
    input_.setMaxCorridorRange(config_.corridor_range);
    input_.setCorridorShrink(config_.corridor_shrink);
}

bool Planner::inside(const Eigen::Vector2f& p) const {
    // 同时检查米制范围和原算法实际使用的浮点除法结果，不夹紧输入。
    const auto grid = p / config_.resolution;
    return p.allFinite() && p.x() >= 0 && p.y() >= 0 &&
        p.x() < static_cast<double>(map_.cols) * config_.resolution &&
        p.y() < static_cast<double>(map_.rows) * config_.resolution &&
        grid.x() < map_.cols && grid.y() < map_.rows;
}
bool Planner::free(const Eigen::Vector2f& p) const {
    return inside(p) && map_.at<unsigned char>(static_cast<int>(p.y() / config_.resolution),
                                             static_cast<int>(p.x() / config_.resolution)) != 0;
}
bool Planner::reaches(const Path& path, const Eigen::Vector2f& start,
                      const Eigen::Vector2f& goal) const {
    // A* 返回栅格锚点；比较目标栅格的几何锚点，避免空/部分路径误报成功。
    const auto anchor = [this](const Eigen::Vector2f& p) -> Eigen::Vector2f {
        return (p / config_.resolution).cast<int>().cast<float>() * config_.resolution;
    };
    const float epsilon = std::max(1.e-6f, config_.resolution * 1.e-3f);
    return !path.empty() && finitePath(path) &&
        (path.front() - anchor(start)).norm() <= epsilon &&
        (path.back() - anchor(goal)).norm() <= epsilon;
}

PlanningResult Planner::plan(const Eigen::Vector2f& start, const Eigen::Vector2f& goal) {
    // 依次执行输入、搜索、化简、优化；任一阶段失败即返回已有结果，后续保持未执行。
    PlanningResult r;
    auto begin = Clock::now();
    if (!start.allFinite() || !goal.allFinite())
        throw std::runtime_error("planning coordinates must be finite");
    if (!inside(start) || !inside(goal)) {
        finish(r.stages[0], begin, false, "input_out_of_map"); return r;
    }
    if (!free(start) || !free(goal)) {
        finish(r.stages[0], begin, false, "input_in_obstacle"); return r;
    }
    finish(r.stages[0], begin, true, "success");
    size_t active = 1;
    try {
        begin = Clock::now();
        r.search_path = astar_.search(start, goal);
        const bool found = reaches(r.search_path, start, goal);
        finish(r.stages[1], begin, found, found ? "success" : "goal_not_reached_or_invalid_output");
        if (!found) return r;

        active = 2; begin = Clock::now();
        // 独立容器保护原始 A* 路径；非空后才调用不接受空输入的化简器。
        r.simplified_path = r.search_path;
        r.simplified_path = astar_.simplifyPath(r.simplified_path, config_.simplify_threshold);
        r.simplified_path = astar_.simplifyPathHypot(r.simplified_path);
        bool simplified = reaches(r.simplified_path, start, goal);
        for (const auto& p : r.simplified_path) simplified = free(p) && simplified;
        if (simplified) for (size_t i = 1; i < r.simplified_path.size(); ++i)
            simplified = !astar_.lineInObsticle(r.simplified_path[i-1], r.simplified_path[i]) && simplified;
        finish(r.stages[2], begin, simplified, simplified ? "success" : "invalid_simplified_path");
        if (!simplified) return r;

        active = 3; begin = Clock::now();
        input_.setPath(r.simplified_path);
        r.backend = solver_.solve(input_);
        bool valid = reaches(r.backend.path, start, goal) && finiteCorridor(r.backend.corridor);
        for (const auto& p : r.backend.path) valid = free(p) && valid;
        // 范围检查先行，避免把越界结果传给原碰撞检测；有限失败结果照常保留。
        if (valid) for (size_t i = 1; i < r.backend.path.size(); ++i)
            valid = !solver_.lineInObsticle(r.backend.path[i-1], r.backend.path[i]) && valid;
        const bool ok = r.backend.success && valid;
        finish(r.stages[3], begin, ok, !r.backend.success ? r.backend.exitReason :
               (valid ? "success" : "output_validation_failure"));
    } catch (const std::exception& e) {
        finish(r.stages[active], begin, false, std::string("exception: ") + e.what());
    }
    return r;
}
}  // namespace single_path_publisher
