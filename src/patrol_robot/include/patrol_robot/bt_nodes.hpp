#ifndef PATROL_ROBOT__BT_NODES_HPP_
#define PATROL_ROBOT__BT_NODES_HPP_

#include <chrono>
#include <future>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "patrol_interfaces/srv/capture_image.hpp"
#include "patrol_interfaces/srv/speak_text.hpp"
#include "patrol_robot/patrol_node.hpp"
#include "patrol_robot/service_action_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace patrol_robot
{

    using NavigateToPose = nav2_msgs::action::NavigateToPose;

    // =====================================================================
    // 导航到目标点：两阶段状态机（goal 被接受 → 拿到结果）
    // =====================================================================
    class NavigateToPoseAction : public BT::StatefulActionNode
    {
    public:
        NavigateToPoseAction(const std::string &name, const BT::NodeConfig &cfg)
            : BT::StatefulActionNode(name, cfg)
        {
            if (!config().blackboard->get<rclcpp::Node::SharedPtr>("node", node_))
            {
                throw BT::RuntimeError("NavigateToPoseAction: blackboard 缺少键 'node'");
            }
            client_ = rclcpp_action::create_client<NavigateToPose>(node_, "navigate_to_pose");
        }

        static BT::PortsList providedPorts()
        {
            return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "导航目标位姿")};
        }

        BT::NodeStatus onStart() override
        {
            geometry_msgs::msg::PoseStamped goal;
            if (!getInput("goal", goal))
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

        BT::NodeStatus onRunning() override
        {
            // 阶段一：等 goal 被接受
            if (!result_ready_)
            {
                if (goal_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
                {
                    return BT::NodeStatus::RUNNING;
                }
                goal_handle_ = goal_future_.get();
                if (!goal_handle_)
                {
                    RCLCPP_WARN(node_->get_logger(), "NavigateToPose: 目标被拒绝");
                    return BT::NodeStatus::FAILURE;
                }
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

        void onHalted() override
        {
            if (goal_handle_)
            {
                RCLCPP_WARN(node_->get_logger(), "NavigateToPose: 被 halt，取消导航目标");
                client_->async_cancel_goal(goal_handle_);
            }
            goal_handle_.reset();
            result_ready_ = false;
        }

    private:
        rclcpp::Node::SharedPtr node_;
        rclcpp_action::Client<NavigateToPose>::SharedPtr client_;

        NavigateToPose::Goal goal_;
        rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr goal_handle_;

        std::shared_future<rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr> goal_future_;
        std::shared_future<rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult> result_future_;
        bool result_ready_{false};
    };

    // =====================================================================
    // 语音播报：继承模板基类，只写业务逻辑
    // =====================================================================
    class SpeakTextAction : public ServiceActionNode<patrol_interfaces::srv::SpeakText>
    {
    public:
        SpeakTextAction(const std::string &name, const BT::NodeConfig &cfg)
            : ServiceActionNode<patrol_interfaces::srv::SpeakText>(name, "speak_text", cfg) {}

        static BT::PortsList providedPorts()
        {
            return {
                BT::InputPort<std::string>("text", "播报文本（留空则用 index 拼接）"),
                BT::InputPort<int>("index", "点位序号，从 1 开始"),
            };
        }

        void fillRequest(patrol_interfaces::srv::SpeakText::Request &req) override
        {
            std::string text;
            int index = -1;
            getInput("text", text);
            getInput("index", index);

            if (text.empty())
            {
                text = index > 0 ? ("已到达目标点 " + std::to_string(index)) : "已到达目标点";
            }
            req.text = text;
        }

        bool isSucceeded(patrol_interfaces::srv::SpeakText::Response::SharedPtr res) override
        {
            if (!res->success)
            {
                RCLCPP_WARN(node_->get_logger(), "SpeakText: 播报失败");
                return false;
            }
            return true;
        }
    };

    // =====================================================================
    // 图像采集：继承模板基类
    // =====================================================================
    class CaptureImageAction : public ServiceActionNode<patrol_interfaces::srv::CaptureImage>
    {
    public:
        CaptureImageAction(const std::string &name, const BT::NodeConfig &cfg)
            : ServiceActionNode<patrol_interfaces::srv::CaptureImage>(name, "capture_image", cfg)
        {
            if (!config().blackboard->get<PatrolNode *>("patrol", patrol_))
            {
                throw BT::RuntimeError("CaptureImageAction: blackboard 缺少键 'patrol'");
            }
        }

        static BT::PortsList providedPorts()
        {
            return {BT::InputPort<int>("index", "点位序号，用于生成文件名")};
        }

        void fillRequest(patrol_interfaces::srv::CaptureImage::Request &req) override
        {
            int index = 0;
            getInput("index", index);
            req.file_path = patrol_->nextImagePath(index);
        }

        bool isSucceeded(patrol_interfaces::srv::CaptureImage::Response::SharedPtr res) override
        {
            if (!res->success)
            {
                RCLCPP_WARN(node_->get_logger(), "CaptureImage: 拍照失败");
                return false;
            }
            return true;
        }

    private:
        PatrolNode *patrol_{nullptr};
    };

    // =====================================================================
    // 取下一个巡检点
    // =====================================================================
    class NextWaypoint : public BT::StatefulActionNode
    {
    public:
        NextWaypoint(const std::string &name, const BT::NodeConfig &cfg)
            : BT::StatefulActionNode(name, cfg)
        {
            if (!config().blackboard->get<PatrolNode *>("patrol", patrol_))
            {
                throw BT::RuntimeError("NextWaypoint: blackboard 缺少键 'patrol'");
            }
        }

        static BT::PortsList providedPorts()
        {
            return {
                BT::OutputPort<geometry_msgs::msg::PoseStamped>("goal", "导航目标"),
                BT::OutputPort<int>("index", "点位序号"),
            };
        }

        BT::NodeStatus onStart() override
        {
            geometry_msgs::msg::PoseStamped goal;
            int index = 0;
            if (!patrol_->nextWaypoint(goal, index))
            {
                RCLCPP_INFO(patrol_->get_logger(), "NextWaypoint: 点位已遍历完");
                return BT::NodeStatus::FAILURE;
            }
            setOutput("goal", goal);
            setOutput("index", index);
            RCLCPP_INFO(patrol_->get_logger(), "NextWaypoint: 第 %d 个点", index);
            return BT::NodeStatus::SUCCESS;
        }

        BT::NodeStatus onRunning() override { return BT::NodeStatus::SUCCESS; }

        void onHalted() override {}

    private:
        PatrolNode *patrol_{nullptr};
    };

} // namespace patrol_robot

#endif // PATROL_ROBOT__BT_NODES_HPP_
