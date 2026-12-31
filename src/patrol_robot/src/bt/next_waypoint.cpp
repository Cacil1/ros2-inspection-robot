#include "patrol_robot/bt/next_waypoint.hpp"

#include "patrol_robot/patrol_node.hpp"

namespace patrol_robot
{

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