#include "patrol_robot/bt/navigate_to_pose_action.hpp"

#include <chrono>
#include <future>

namespace patrol_robot
{

    // =====================================================================
    // NavigateToPoseAction
    // =====================================================================

    NavigateToPoseAction::NavigateToPoseAction(
        const std::string &name, const BT::NodeConfig &cfg)
        : BT::StatefulActionNode(name, cfg)
    {
        // 在patrol_node.cpp中将ROS2节点指针和PatrolNode指针存入黑板
        // 这里从黑板中取出来，主要为了显示日志、创建client等
        if (!config().blackboard->get<rclcpp::Node::SharedPtr>("node", node_))
        {
            throw BT::RuntimeError("NavigateToPoseAction: blackboard 缺少键 'node'");
        }

        // 创建导航客户端
        client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
    }

    BT::PortsList NavigateToPoseAction::providedPorts()
    {
        // 定义goal端口
        return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "导航目标位姿")};
    }

    BT::NodeStatus NavigateToPoseAction::onStart()
    {
        geometry_msgs::msg::PoseStamped goal;
        if (!getInput("goal", goal))        // 从端口读goal，参考patrol_loop.xml中，NextWaypoint已经提前把坐标写进了goal黑板，并且将黑板goal传给了NavigateToPoseAction的goal端口
        {
            RCLCPP_WARN(node_->get_logger(), "NavigateToPose: 未设置 goal");
            return BT::NodeStatus::FAILURE;
        }

        goal_.pose = goal;
        goal_.pose.header.frame_id = "map";
        goal_.pose.header.stamp = node_->now();

        goal_future_ = client_->async_send_goal(goal_);
        goal_handle_.reset();
        result_ready_ = false;
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus NavigateToPoseAction::onRunning()
    {
        // 阶段一：等 goal 被接受
        if (!result_ready_)
        {
            if (goal_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            {
                return BT::NodeStatus::RUNNING;
            }

            // 接受之后，可以通过get拿到凭证goal_handle_
            goal_handle_ = goal_future_.get();
            if (!goal_handle_)
            {
                RCLCPP_WARN(node_->get_logger(), "NavigateToPose: 目标被拒绝");
                return BT::NodeStatus::FAILURE;
            }

            // 目标被接受，开始等待结果
            result_future_ = client_->async_get_result(goal_handle_);
            result_ready_ = true;
            return BT::NodeStatus::RUNNING;
        }

        // 阶段二：等结果
        if (result_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        {
            return BT::NodeStatus::RUNNING;
        }

        auto result = result_future_.get();
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
        {
            RCLCPP_INFO(node_->get_logger(), "NavigateToPose: 已到达目标点");
            return BT::NodeStatus::SUCCESS;
        }
        RCLCPP_WARN(
            node_->get_logger(), "NavigateToPose: 导航未成功 code=%d",
            static_cast<int>(result.code));
        return BT::NodeStatus::FAILURE;
    }

    void NavigateToPoseAction::onHalted()
    {
        if (goal_handle_)
        {
            RCLCPP_WARN(node_->get_logger(), "NavigateToPose: 被 halt，取消导航目标");
            client_->async_cancel_goal(goal_handle_);
        }
        goal_handle_.reset();
        result_ready_ = false;
    }

} // namespace patrol_robot