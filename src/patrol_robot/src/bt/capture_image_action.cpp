#include "patrol_robot/bt/capture_image_action.hpp"

#include <chrono>

#include "patrol_robot/patrol_node.hpp"

namespace patrol_robot
{

    // =====================================================================
    // CaptureImageAction
    // =====================================================================

    CaptureImageAction::CaptureImageAction(
        const std::string &name, const BT::NodeConfig &cfg)
        : BT::StatefulActionNode(name, cfg)
    {
        if (!config().blackboard->get<rclcpp::Node::SharedPtr>("node", node_))
        {
            throw BT::RuntimeError(name + ": blackboard 缺少键 'node'");
        }
        if (!config().blackboard->get<PatrolNode *>("patrol", patrol_))
        {
            throw BT::RuntimeError("CaptureImageAction: blackboard 缺少键 'patrol'");
        }
        client_ = node_->create_client<patrol_interfaces::srv::CaptureImage>("capture_image");
    }

    BT::PortsList CaptureImageAction::providedPorts()
    {
        return {BT::InputPort<int>("index", "点位序号，用于生成文件名")};
    }

    BT::NodeStatus CaptureImageAction::onStart()
    {
        // 原 fillRequest 逻辑：填充请求
        auto req = std::make_shared<patrol_interfaces::srv::CaptureImage::Request>();

        int index = 0;
        getInput("index", index);
        req->file_path = patrol_->nextImagePath(index);

        // 关键：直接存 FutureAndRequestId 本身，包在 optional 里，
        // 避免派生类→基类的二义性转换
        future_ = client_->async_send_request(req);
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus CaptureImageAction::onRunning()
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
            RCLCPP_WARN(node_->get_logger(), "CaptureImage: 拍照失败");
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::SUCCESS;
    }

    void CaptureImageAction::onHalted()
    {
        future_.reset();
    }

} // namespace patrol_robot