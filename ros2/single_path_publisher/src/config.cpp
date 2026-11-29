#include "single_path_publisher/config.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace single_path_publisher {
namespace {
template<class T>
void optional(const YAML::Node& group, const char* name, T& dest) {
    if (!group) return;
    if (group[name]) dest = group[name].as<T>();
}
Eigen::Vector2f point(const YAML::Node& node, const char* name) {
    if (!node.IsSequence() || node.size() != 2)
        throw std::runtime_error(std::string(name) + " must contain two coordinates in metres");
    return {node[0].as<float>(), node[1].as<float>()};
}
void require(bool ok, const std::string& reason) {
    if (!ok) throw std::runtime_error(reason);
}
}  // namespace

void validateConfig(const Config& c) {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0.; };
    const auto nonnegative = [](double x) { return std::isfinite(x) && x >= 0.; };
    require(!c.image.empty(), "map.image is required");
    require(positive(c.resolution), "map.resolution must be finite and positive");
    require(c.start.allFinite() && c.goal.allFinite(), "start_m and goal_m must be finite");
    require(positive(c.publish_rate_hz) &&
            1.e9 / c.publish_rate_hz >= 1. &&
            1.e9 / c.publish_rate_hz < static_cast<double>(std::numeric_limits<int64_t>::max()),
            "publish_rate_hz must produce a representable positive timer period");
    require(!c.frame_id.empty(), "frame_id must not be empty");
    require(c.mask_layers > 0, "frontend.mask_layers must be positive");
    require(nonnegative(c.cost_radius) && nonnegative(c.cost_gain) && positive(c.cost_offset),
            "invalid frontend cost field parameters");
    require(nonnegative(c.simplify_threshold), "simplify_threshold must be finite and nonnegative");
    // 当前端点约束需要 2*(max_derivative) 个系数，导数阶数由原求解器支持。
    require(c.max_derivative >= 2 && c.max_derivative <= 3 &&
            c.order >= 2 * c.max_derivative && c.order <= 12,
            "backend requires 2 <= max_derivative <= 3 and 2*max_derivative <= order <= 12");
    require(positive(c.time_limit) && c.max_iterations > 0 && positive(c.reference_speed) &&
            positive(c.reference_acceleration), "invalid backend time/iteration/allocation parameters");
    require(nonnegative(c.corridor_range) && nonnegative(c.corridor_shrink),
            "corridor distances must be finite and nonnegative");
    // 原算法用 int 计算膨胀网格与索引；超大半径无法安全传给它。
    require(c.cost_radius / static_cast<double>(c.resolution) < 16384.,
            "cost_radius/resolution exceeds supported grid radius");
}

Config loadConfig(const std::filesystem::path& file) {
    try {
        const auto root = YAML::LoadFile(file.string());
        Config c;
        c.image = root["map"]["image"].as<std::string>();
        c.resolution = root["map"]["resolution"].as<float>();
        c.start = point(root["start_m"], "start_m");
        c.goal = point(root["goal_m"], "goal_m");
        const auto f = root["frontend"];
        optional(f, "mask_layers", c.mask_layers);
        optional(f, "cost_radius", c.cost_radius);
        optional(f, "cost_gain", c.cost_gain);
        optional(f, "cost_offset", c.cost_offset);
        optional(f, "simplify_threshold", c.simplify_threshold);
        const auto b = root["backend"];
        optional(b, "order", c.order);
        optional(b, "max_derivative", c.max_derivative);
        optional(b, "time_limit", c.time_limit);
        optional(b, "max_iterations", c.max_iterations);
        optional(b, "reference_speed", c.reference_speed);
        optional(b, "reference_acceleration", c.reference_acceleration);
        const auto box = root["corridor"];
        optional(box, "max_range", c.corridor_range);
        optional(box, "shrink", c.corridor_shrink);
        const auto p = root["publication"];
        optional(p, "publish_rate_hz", c.publish_rate_hz);
        optional(p, "frame_id", c.frame_id);
        validateConfig(c);
        if (c.image.is_relative()) c.image = std::filesystem::absolute(file).parent_path() / c.image;
        return c;
    } catch (const std::exception& e) {
        throw std::runtime_error("config " + file.string() + ": " + e.what());
    }
}
}  // namespace single_path_publisher
