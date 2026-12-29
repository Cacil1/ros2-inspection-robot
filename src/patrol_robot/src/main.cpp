#include <memory>

#include "patrol_robot/patrol_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    // 注意：这里不要调用 rclcpp::spin(node)
    // executor 的驱动权在 PatrolNode::run() 的 tick 循环里
    auto node = std::make_shared<patrol_robot::PatrolNode>();
    const int rc = node->run();

    rclcpp::shutdown();
    return rc;
}
