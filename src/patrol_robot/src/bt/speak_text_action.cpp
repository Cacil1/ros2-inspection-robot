#include "patrol_robot/bt/speak_text_action.hpp"

#include <chrono>

namespace patrol_robot
{

    // =====================================================================
    // SpeakTextAction
    // =====================================================================

    SpeakTextAction::SpeakTextAction(
        const std::string &name, const BT::NodeConfig &cfg)
        : BT::StatefulActionNode(name, cfg)
    {
        if (!config().blackboard->get<rclcpp::Node::SharedPtr>("node", node_))
        {
            throw BT::RuntimeError(name + ": blackboard 缺少键 'node'");
        }
        client_ = node_->create_client<patrol_interfaces::srv::SpeakText>("speak_text");
    }

    // 定义SpeakText节点的端口
    BT::PortsList SpeakTextAction::providedPorts()
    {
        return {
            BT::InputPort<std::string>("text", "播报文本（留空则用 index 拼接）"),
            BT::InputPort<int>("index", "点位序号，从 1 开始"),
        };
    }

    BT::NodeStatus SpeakTextAction::onStart()
    {
        // 原 fillRequest 逻辑：填充请求
        auto req = std::make_shared<patrol_interfaces::srv::SpeakText::Request>();

        std::string text;
        int index = -1;
        getInput("text", text);
        getInput("index", index);

        if (text.empty())
        {
            text = index > 0 ? ("已到达目标点 " + std::to_string(index)) : "已到达目标点";
        }
        req->text = text;

        // 关键：直接存 FutureAndRequestId 本身，包在 optional 里，
        // 避免派生类→基类的二义性转换
        future_ = client_->async_send_request(req);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus SpeakTextAction::onRunning()
    {
        if (!future_)
        {
            return BT::NodeStatus::FAILURE;
        }
        if (future_->wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        {
            return BT::NodeStatus::RUNNING;
        }

        // 原 isSucceeded 逻辑：判断响应是否算成功
        auto res = future_->get();
        if (!res->success)
        {
            RCLCPP_WARN(node_->get_logger(), "SpeakText: 播报失败");
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::SUCCESS;
    }

    void SpeakTextAction::onHalted()
    {
        future_.reset();
    }

} // namespace patrol_robot