#ifndef PATROL_ROBOT__BT_NODES_HPP_
#define PATROL_ROBOT__BT_NODES_HPP_

#include <future>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "patrol_interfaces/srv/capture_image.hpp"
#include "patrol_interfaces/srv/speak_text.hpp"
#include "patrol_robot/service_action_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace patrol_robot
{

    using NavigateToPose = nav2_msgs::action::NavigateToPose;

    class PatrolNode;

    // 导航到目标点：两阶段状态机（goal 被接受 → 拿到结果）
    class NavigateToPoseAction : public BT::StatefulActionNode
    {
    public:
        NavigateToPoseAction(const std::string &name, const BT::NodeConfig &cfg);

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        rclcpp::Node::SharedPtr node_;
        rclcpp_action::Client<NavigateToPose>::SharedPtr client_;

        NavigateToPose::Goal goal_;
        rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr goal_handle_;

        std::shared_future<rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr> goal_future_;
        std::shared_future<rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult> result_future_;
        bool result_ready_{false};
    };

    // 语音播报：继承模板基类
    class SpeakTextAction : public ServiceActionNode<patrol_interfaces::srv::SpeakText>
    {
    public:
        SpeakTextAction(const std::string &name, const BT::NodeConfig &cfg);

        static BT::PortsList providedPorts();

        void fillRequest(patrol_interfaces::srv::SpeakText::Request &req) override;
        bool isSucceeded(patrol_interfaces::srv::SpeakText::Response::SharedPtr res) override;
    };

    // 图像采集：继承模板基类
    class CaptureImageAction : public ServiceActionNode<patrol_interfaces::srv::CaptureImage>
    {
    public:
        CaptureImageAction(const std::string &name, const BT::NodeConfig &cfg);

        static BT::PortsList providedPorts();

        void fillRequest(patrol_interfaces::srv::CaptureImage::Request &req) override;
        bool isSucceeded(patrol_interfaces::srv::CaptureImage::Response::SharedPtr res) override;

    private:
        PatrolNode *patrol_{nullptr};
    };

    // 取下一个巡检点
    class NextWaypoint : public BT::StatefulActionNode
    {
    public:
        NextWaypoint(const std::string &name, const BT::NodeConfig &cfg);

        static BT::PortsList providedPorts();

        BT::NodeStatus onStart() override;
        BT::NodeStatus onRunning() override;
        void onHalted() override;

    private:
        PatrolNode *patrol_{nullptr};
    };

} // namespace patrol_robot

#endif // PATROL_ROBOT__BT_NODES_HPP_