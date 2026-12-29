#ifndef PATROL_ROBOT__SERVICE_ACTION_NODE_HPP_
#define PATROL_ROBOT__SERVICE_ACTION_NODE_HPP_

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"

namespace patrol_robot
{

    /**
     * @brief 服务调用型 BT 节点的通用基类
     *
     * 子类只需实现 fillRequest()，可选重写 isSucceeded()。
     */
    template <typename ServiceT>
    class ServiceActionNode : public BT::StatefulActionNode
    {
    public:
        using FutureT = typename rclcpp::Client<ServiceT>::FutureAndRequestId;

        ServiceActionNode(
            const std::string &name,
            const std::string &service_name,
            const BT::NodeConfig &cfg)
            : BT::StatefulActionNode(name, cfg)
        {
            if (!config().blackboard->get<rclcpp::Node::SharedPtr>("node", node_))
            {
                throw BT::RuntimeError(name + ": blackboard 缺少键 'node'");
            }
            client_ = node_->create_client<ServiceT>(service_name);
        }

        virtual ~ServiceActionNode() override = default;

    protected:
        /// 子类必须实现：填充请求
        virtual void fillRequest(typename ServiceT::Request &) = 0;

        /// 子类可选：判断响应是否算成功，默认一律成功
        virtual bool isSucceeded(typename ServiceT::Response::SharedPtr) { return true; }

        BT::NodeStatus onStart() override
        {
            auto req = std::make_shared<typename ServiceT::Request>();
            fillRequest(*req);

            // 关键：直接存 FutureAndRequestId 本身，包在 optional 里，
            // 避免派生类→基类的二义性转换
            future_ = client_->async_send_request(req);
            return BT::NodeStatus::RUNNING;
        }

        BT::NodeStatus onRunning() override
        {
            if (!future_)
            {
                return BT::NodeStatus::FAILURE;
            }
            if (future_->wait_for(std::chrono::seconds(0)) != std::future_status::ready)
            {
                return BT::NodeStatus::RUNNING;
            }
            return isSucceeded(future_->get()) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
        }

        void onHalted() override
        {
            future_.reset();
        }

        rclcpp::Node::SharedPtr node_;
        typename rclcpp::Client<ServiceT>::SharedPtr client_;

    private:
        std::optional<FutureT> future_;
    };

} // namespace patrol_robot

#endif // PATROL_ROBOT__SERVICE_ACTION_NODE_HPP_
