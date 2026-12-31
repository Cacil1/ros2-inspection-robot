#include "patrol_robot/bt_nodes.hpp"

#include <chrono>
#include <future>

#include "patrol_robot/patrol_node.hpp"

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

    // =====================================================================
    // SpeakTextAction
    // =====================================================================

    SpeakTextAction::SpeakTextAction(
        const std::string &name, const BT::NodeConfig &cfg)
        : ServiceActionNode<patrol_interfaces::srv::SpeakText>(name, "speak_text", cfg)
    {
    }

    // 定义SpeakText节点的端口
    BT::PortsList SpeakTextAction::providedPorts()
    {
        return {
            BT::InputPort<std::string>("text", "播报文本（留空则用 index 拼接）"),
            BT::InputPort<int>("index", "点位序号，从 1 开始"),
        };
    }

    void SpeakTextAction::fillRequest(patrol_interfaces::srv::SpeakText::Request &req)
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

    bool SpeakTextAction::isSucceeded(patrol_interfaces::srv::SpeakText::Response::SharedPtr res)
    {
        if (!res->success)
        {
            RCLCPP_WARN(node_->get_logger(), "SpeakText: 播报失败");
            return false;
        }
        return true;
    }

    // =====================================================================
    // CaptureImageAction
    // =====================================================================

    CaptureImageAction::CaptureImageAction(
        const std::string &name, const BT::NodeConfig &cfg)
        : ServiceActionNode<patrol_interfaces::srv::CaptureImage>(name, "capture_image", cfg)
    {
        if (!config().blackboard->get<PatrolNode *>("patrol", patrol_))
        {
            throw BT::RuntimeError("CaptureImageAction: blackboard 缺少键 'patrol'");
        }
    }

    BT::PortsList CaptureImageAction::providedPorts()
    {
        return {BT::InputPort<int>("index", "点位序号，用于生成文件名")};
    }

    void CaptureImageAction::fillRequest(patrol_interfaces::srv::CaptureImage::Request &req)
    {
        int index = 0;
        getInput("index", index);
        req.file_path = patrol_->nextImagePath(index);
    }

    bool CaptureImageAction::isSucceeded(patrol_interfaces::srv::CaptureImage::Response::SharedPtr res)
    {
        if (!res->success)
        {
            RCLCPP_WARN(node_->get_logger(), "CaptureImage: 拍照失败");
            return false;
        }
        return true;
    }

    // =====================================================================
    // NextWaypoint
    // =====================================================================

    NextWaypoint::NextWaypoint(
        const std::string &name, const BT::NodeConfig &cfg)
        : BT::StatefulActionNode(name, cfg)
    {
        if (!config().blackboard->get<PatrolNode *>("patrol", patrol_))
        {
            throw BT::RuntimeError("NextWaypoint: blackboard 缺少键 'patrol'");
        }
    }

    BT::PortsList NextWaypoint::providedPorts()
    {
        return {
            BT::OutputPort<geometry_msgs::msg::PoseStamped>("goal", "导航目标"),
            BT::OutputPort<int>("index", "点位序号"),
        };
    }

    BT::NodeStatus NextWaypoint::onStart()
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

    BT::NodeStatus NextWaypoint::onRunning()
    {
        return BT::NodeStatus::SUCCESS;
    }

    void NextWaypoint::onHalted()
    {
    }

} // namespace patrol_robot