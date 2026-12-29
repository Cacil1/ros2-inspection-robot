#ifndef PATROL_ROBOT__PATROL_NODE_HPP_
#define PATROL_ROBOT__PATROL_NODE_HPP_

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace patrol_robot
{

    class PatrolNode : public rclcpp::Node
    {
    public:
        using NavigateToPose = nav2_msgs::action::NavigateToPose;

        explicit PatrolNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
        ~PatrolNode() override = default;

        /// 主循环：建树 + tick + spin_some
        int run();

        /// 取下一个巡检点，供 BT 节点调用
        bool nextWaypoint(geometry_msgs::msg::PoseStamped &pose, int &index);

        /// 生成不重复的图片路径
        std::string nextImagePath(int index);

    private:
        void loadWaypoints();
        void registerNodes(BT::BehaviorTreeFactory &factory);

        std::vector<geometry_msgs::msg::PoseStamped> waypoints_;
        std::atomic<size_t> wp_index_{0};
        std::atomic<int> image_seq_{0};

        std::string image_dir_;
        bool loop_{true};
        std::string bt_xml_;
        int bt_tick_ms_{100};
        bool enable_groot_{true};
        int groot_port_{1667};
    };

    /// 内置默认行为树
    extern const char *kDefaultTreeXml;

} // namespace patrol_robot

#endif // PATROL_ROBOT__PATROL_NODE_HPP_
