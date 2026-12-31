#ifndef PATROL_ROBOT__BT__CAPTURE_IMAGE_ACTION_HPP_
#define PATROL_ROBOT__BT__CAPTURE_IMAGE_ACTION_HPP_

#include <memory>
#include <optional>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "patrol_interfaces/srv/capture_image.hpp"
#include "rclcpp/rclcpp.hpp"

namespace patrol_robot
{

    class PatrolNode;   // 前向声明

    // 图像采集
    class CaptureImageAction : public BT::StatefulActionNode
    {
    public:
        CaptureImageAction(const std::string &name, const BT::NodeConfig &cfg);

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        rclcpp::Node::SharedPtr node_;
        rclcpp::Client<patrol_interfaces::srv::CaptureImage>::SharedPtr client_;
        std::optional<rclcpp::Client<patrol_interfaces::srv::CaptureImage>::FutureAndRequestId> future_;
        PatrolNode *patrol_{nullptr};
    };

} // namespace patrol_robot

#endif // PATROL_ROBOT__BT__CAPTURE_IMAGE_ACTION_HPP_