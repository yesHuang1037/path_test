#pragma once

#include "single_path_publisher/config.hpp"
#include "YAstar/yastar.hpp"
#include "MinimumSnapOsqp/minimumSnap.hpp"
#include <array>
#include <vector>

namespace single_path_publisher {
enum class State { NotExecuted, Success, Failure };
struct Stage {
    State state = State::NotExecuted;
    std::string reason = "not_executed";
    double elapsed_ms = 0.;
};
using Path = std::vector<Eigen::Vector2f>;
struct PlanningResult {
    Path search_path;
    Path simplified_path;
    MinimumSnap::SolveOutput backend;
    // input, search, simplify, optimize；backend.success 保留原求解器结论。
    std::array<Stage, 4> stages;
    bool success() const { return stages.back().state == State::Success; }
};

class Planner {
public:
    explicit Planner(const Config& config);
    PlanningResult plan(const Eigen::Vector2f& start_m, const Eigen::Vector2f& goal_m);
    const cv::Mat& map() const { return map_; }
private:
    Config config_;
    cv::Mat map_;
    YAstar astar_;
    MinimumSnap solver_;
    MinimumSnap::SolveInput input_;
    void applyParameters();
    bool inside(const Eigen::Vector2f& p) const;
    bool free(const Eigen::Vector2f& p) const;
    bool reaches(const Path& path, const Eigen::Vector2f& start,
                 const Eigen::Vector2f& goal) const;
};

bool finitePath(const Path& path);
bool finiteCorridor(const std::vector<MinimumSnap::PointPair>& corridor);
const char* stateName(State state);
}  // namespace single_path_publisher
