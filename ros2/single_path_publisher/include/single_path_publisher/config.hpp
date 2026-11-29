#pragma once

#include <Eigen/Core>
#include <filesystem>
#include <string>

namespace single_path_publisher {
struct Config {
    std::filesystem::path image;
    float resolution = 0.05f;
    Eigen::Vector2f start = Eigen::Vector2f::Zero();
    Eigen::Vector2f goal = Eigen::Vector2f::Zero();
    int mask_layers = 4;
    float cost_radius = 1.f;
    float cost_gain = 0.5f;
    float cost_offset = 0.1f;
    float simplify_threshold = 0.1f;
    int order = 6;
    int max_derivative = 3;
    double time_limit = 10.;
    int max_iterations = 6;
    float reference_speed = 3.f;
    float reference_acceleration = 1.f;
    float corridor_range = 2.5f;
    float corridor_shrink = 0.f;
    double publish_rate_hz = 20.;
    std::string frame_id = "map";
};

// 必要输入不提供隐含默认值；相对图片路径以 YAML 目录为基准。
Config loadConfig(const std::filesystem::path& file);
void validateConfig(const Config& config);
}  // namespace single_path_publisher
