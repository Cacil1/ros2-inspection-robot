#ifndef PATROL_ROBOT__BT__SPEAK_TEXT_ACTION_HPP_
#define PATROL_ROBOT__BT__SPEAK_TEXT_ACTION_HPP_

#include <memory>
#include <optional>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "patrol_interfaces/srv/speak_text.hpp"
#include "rclcpp/rclcpp.hpp"

namespace patrol_robot
{

    // 语音播报
    class SpeakTextAction : public BT::StatefulActionNode
    {
    public:
        SpeakTextAction(const std::string &name, const BT::NodeConfig &cfg);

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        rclcpp::Node::SharedPtr node_;
        rclcpp::Client<patrol_interfaces::srv::SpeakText>::SharedPtr client_;
        std::optional<rclcpp::Client<patrol_interfaces::srv::SpeakText>::FutureAndRequestId> future_;
    };

} // namespace patrol_robot

#endif // PATROL_ROBOT__BT__SPEAK_TEXT_ACTION_HPP_