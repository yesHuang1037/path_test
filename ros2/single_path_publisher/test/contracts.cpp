#include "single_path_publisher/messages.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <limits>
#include <unistd.h>

namespace spp = single_path_publisher;
namespace {
class Contracts : public ::testing::Test {
protected:
    std::filesystem::path dir;
    spp::Config config;
    void SetUp() override {
        std::string pattern = (std::filesystem::temp_directory_path() / "single-path-test-XXXXXX").string();
        char* path = mkdtemp(pattern.data());
        ASSERT_NE(path, nullptr);
        dir = path;
        config.image = dir / "map.png";
        config.resolution = 1.f;
        config.start = {1.f, 1.f}; config.goal = {6.f, 5.f};
    }
    void TearDown() override { if (!dir.empty()) std::filesystem::remove_all(dir); }
    void save(const cv::Mat& world) {
        cv::Mat original; cv::flip(world, original, 0);
        ASSERT_TRUE(cv::imwrite(config.image.string(), original));
    }
};

TEST_F(Contracts, AsymmetricMapCoordinatesAndPixelRules) {
    cv::Mat world(8, 9, CV_8UC1, cv::Scalar(255));
    world.at<unsigned char>(6, 2) = 0;
    world.at<unsigned char>(1, 2) = 128;
    world.at<unsigned char>(1, 3) = 1;
    save(world);
    spp::Planner planner(config);
    const auto result = planner.plan(config.start, config.goal);
    EXPECT_TRUE(result.success()) << result.stages[3].reason;
    ASSERT_GT(result.search_path.size(), result.simplified_path.size());
    EXPECT_TRUE(result.search_path.front().isApprox(config.start));
    EXPECT_TRUE(result.search_path.back().isApprox(config.goal));
    const auto messages = spp::makeMessages(config, planner.map(), result);
    EXPECT_EQ(messages.map.data[6 * 9 + 2], 100);
    EXPECT_EQ(messages.map.data[1 * 9 + 2], 0);
    EXPECT_EQ(messages.map.data[1 * 9 + 3], 0);
    EXPECT_DOUBLE_EQ(messages.search.poses.front().pose.position.y, 1.);
    EXPECT_DOUBLE_EQ(messages.search.poses.front().pose.position.x, 1.);
    EXPECT_DOUBLE_EQ(messages.map.info.origin.position.x, 0.);
    EXPECT_DOUBLE_EQ(messages.search.poses.front().pose.orientation.w, 1.);
    EXPECT_EQ(planner.plan({2, 6}, config.goal).stages[0].state, spp::State::Failure);
    EXPECT_EQ(planner.plan({2, 1}, {3, 1}).stages[0].state, spp::State::Success);
}

TEST_F(Contracts, InvalidInputsUnreachableAndSinglePoint) {
    cv::Mat world(8, 9, CV_8UC1, cv::Scalar(255));
    world.col(4).setTo(0);
    save(world);
    spp::Planner planner(config);
    for (const Eigen::Vector2f point : {Eigen::Vector2f(-.01f, 1), {9, 1}, {1, 8}, {4, 1}}) {
        auto result = planner.plan(point, config.goal);
        EXPECT_EQ(result.stages[0].state, spp::State::Failure);
        EXPECT_EQ(result.stages[1].state, spp::State::NotExecuted);
        EXPECT_TRUE(result.search_path.empty());
    }
    auto unreachable = planner.plan(config.start, config.goal);
    EXPECT_EQ(unreachable.stages[1].state, spp::State::Failure);
    ASSERT_EQ(unreachable.search_path.size(), 1u);  // 原算法返回起点，仍发布
    EXPECT_TRUE(unreachable.simplified_path.empty());
    EXPECT_EQ(unreachable.stages[3].state, spp::State::NotExecuted);
    auto same = planner.plan(config.start, config.start);
    EXPECT_TRUE(same.success()) << same.stages[3].reason;
    EXPECT_EQ(same.search_path.size(), 1u);
    EXPECT_EQ(same.simplified_path.size(), 1u);
    EXPECT_EQ(same.backend.path.size(), 1u);
    EXPECT_TRUE(same.backend.corridor.empty());
    EXPECT_THROW(planner.plan({std::numeric_limits<float>::quiet_NaN(), 0}, config.goal), std::runtime_error);
}

TEST_F(Contracts, ResolutionAndUpperBoundary) {
    config.resolution = .25f;
    save(cv::Mat(8, 9, CV_8UC1, cv::Scalar(255)));
    spp::Planner planner(config);
    const auto result = planner.plan({.5f, .25f}, {1.5f, 1.25f});
    ASSERT_FALSE(result.search_path.empty());
    EXPECT_FLOAT_EQ(result.search_path.front().x(), .5f);
    EXPECT_FLOAT_EQ(result.search_path.back().y(), 1.25f);
    EXPECT_EQ(planner.plan({2.25f, 1.f}, {.5f, .25f}).stages[0].state, spp::State::Failure);
    EXPECT_EQ(planner.plan({std::nextafter(2.25f, 0.f), 1.f}, {.5f, .25f}).stages[0].state,
              spp::State::Success);
}

TEST_F(Contracts, FailedBackendKeepsActualGeometryAndDiagnostics) {
    spp::PlanningResult r;
    for (auto& s : r.stages) { s.state = spp::State::Success; s.reason = "success"; }
    r.stages[3] = {spp::State::Failure, "iteration_limit", 12.};
    r.backend.path = {{1, 2}, {3, 4}};
    r.backend.corridor = {{0, 1, 2, 3}};
    r.backend.exitReason = "iteration_limit";
    r.backend.iterationLimitReached = true;
    r.backend.osqpStatus = 7;
    auto m = spp::makeMessages(config, cv::Mat(8, 9, CV_8UC1, cv::Scalar(255)), r);
    ASSERT_EQ(m.optimized.poses.size(), 2u);
    EXPECT_DOUBLE_EQ(m.optimized.poses[1].pose.position.x, 3.);
    EXPECT_EQ(m.status.status[0].level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
    ASSERT_EQ(m.markers.markers.size(), 5u);
    const auto& box = m.markers.markers[3];
    ASSERT_EQ(box.points.size(), 8u);
    EXPECT_DOUBLE_EQ(box.points[0].x, 0.);
    EXPECT_DOUBLE_EQ(box.points[0].y, 1.);
    EXPECT_DOUBLE_EQ(box.points[1].x, 2.);
    EXPECT_NE(m.markers.markers.back().text.find("iteration_limit"), std::string::npos);
    builtin_interfaces::msg::Time stamp; stamp.sec = 42;
    spp::stampMessages(m, stamp);
    EXPECT_EQ(m.map.header.stamp.sec, 42);
    EXPECT_EQ(m.optimized.poses.back().header.stamp.sec, 42);
    EXPECT_EQ(m.status.header.stamp.sec, 42);
    EXPECT_EQ(m.markers.markers.back().header.stamp.sec, 42);
}

TEST_F(Contracts, EmptyAndNonfiniteOutputsClearMarkers) {
    spp::PlanningResult r;
    r.backend.path = {{std::numeric_limits<float>::infinity(), 0}};
    auto m = spp::makeMessages(config, cv::Mat(8, 9, CV_8UC1, cv::Scalar(255)), r);
    EXPECT_TRUE(m.optimized.poses.empty());
    EXPECT_EQ(m.status.status.back().level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
    EXPECT_EQ(m.markers.markers.front().action, visualization_msgs::msg::Marker::DELETEALL);
    EXPECT_EQ(m.markers.markers.size(), 4u);
    r = {};
    m = spp::makeMessages(config, cv::Mat(8, 9, CV_8UC1, cv::Scalar(255)), r);
    EXPECT_TRUE(m.search.poses.empty());
    EXPECT_TRUE(m.optimized.poses.empty());
    EXPECT_EQ(m.status.status.back().message, "not_executed");
}

TEST_F(Contracts, ConfigurationAndRelativePaths) {
    const auto yaml = dir / "input.yaml";
    {
        std::ofstream out(yaml);
        out << "map: {image: map.png, resolution: 0.25}\nstart_m: [1, 2]\ngoal_m: [3, 4]\n";
    }
    auto c = spp::loadConfig(yaml);
    EXPECT_EQ(c.image, dir / "map.png");
    EXPECT_DOUBLE_EQ(c.publish_rate_hz, 20.);
    c.max_derivative = 1;
    EXPECT_THROW(spp::validateConfig(c), std::runtime_error);
    c.max_derivative = 3;
    for (double invalid : {0., -1., std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
        c.publish_rate_hz = invalid;
        EXPECT_THROW(spp::validateConfig(c), std::runtime_error);
    }
    std::ofstream(yaml) << "map: {image: map.png, resolution: wrong}\nstart_m: [1,2]\n";
    EXPECT_THROW(spp::loadConfig(yaml), std::runtime_error);
    config.image = dir / "missing.png";
    EXPECT_THROW(spp::Planner{config}, std::runtime_error);
}

TEST(Example, RepositoryMapHasVerifiedPair) {
    auto config = spp::loadConfig(std::filesystem::path(PACKAGE_SOURCE_DIR) / "config/single_path.yaml");
    config.image = std::filesystem::path(PACKAGE_SOURCE_DIR) / "../../images/inside_map_clear.png";
    spp::Planner planner(config);
    const auto result = planner.plan(config.start, config.goal);
    for (size_t i = 0; i < result.stages.size(); ++i)
        EXPECT_EQ(result.stages[i].state, spp::State::Success) << i << ": " << result.stages[i].reason;
    EXPECT_FALSE(result.backend.corridor.empty());
}
}  // namespace
