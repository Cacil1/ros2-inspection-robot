#ifndef PATROL_ROBOT__BT__NEXT_WAYPOINT_HPP_
#define PATROL_ROBOT__BT__NEXT_WAYPOINT_HPP_

#include <string>

#include "behaviortree_cpp/action_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace patrol_robot
{

    class PatrolNode;   // 前向声明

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

#endif // PATROL_ROBOT__BT__NEXT_WAYPOINT_HPP_