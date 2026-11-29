#include "single_path_publisher/messages.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include <memory>

namespace single_path_publisher {
class PublisherNode : public rclcpp::Node {
public:
    PublisherNode() : Node("single_path_publisher") {
        const auto default_file = ament_index_cpp::get_package_share_directory("single_path_publisher") +
            "/config/single_path.yaml";
        const auto config = loadConfig(declare_parameter<std::string>("config_file", default_file));
        // 仅启动时求解一次，Planner 离开作用域后定时器无法重新运行算法。
        Planner planner(config);
        const auto result = planner.plan(config.start, config.goal);
        messages_ = makeMessages(config, planner.map(), result);
        const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
        search_ = create_publisher<nav_msgs::msg::Path>("search_path", qos);
        simplified_ = create_publisher<nav_msgs::msg::Path>("simplified_path", qos);
        optimized_ = create_publisher<nav_msgs::msg::Path>("optimized_path", qos);
        map_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map", qos);
        markers_ = create_publisher<visualization_msgs::msg::MarkerArray>("markers", qos);
        status_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("status", qos);
        RCLCPP_INFO(get_logger(), "Planned once. %s. Publishing cached results at %.3f Hz",
                    messages_.status.status.front().message.c_str(), config.publish_rate_hz);
        publish();
        timer_ = create_wall_timer(std::chrono::nanoseconds(
            static_cast<int64_t>(1.e9 / config.publish_rate_hz)), [this] { publish(); });
    }
private:
    void publish() {
        stampMessages(messages_, now());
        search_->publish(messages_.search); simplified_->publish(messages_.simplified);
        optimized_->publish(messages_.optimized); map_->publish(messages_.map);
        markers_->publish(messages_.markers); status_->publish(messages_.status);
    }
    Messages messages_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr search_, simplified_, optimized_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_;
    rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace single_path_publisher

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        rclcpp::spin(std::make_shared<single_path_publisher::PublisherNode>());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("single_path_publisher"), "%s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
