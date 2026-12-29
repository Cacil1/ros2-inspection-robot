#include "patrol_robot/patrol_node.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <thread>
#include <type_traits>
#include <utility>

#include "patrol_robot/bt_nodes.hpp"

namespace patrol_robot
{
    const char *kDefaultTreeXml = R"(
<root BTCPP_format="4" main_tree_to_execute="PatrolLoop">
  <BehaviorTree ID="PatrolLoop">
    <KeepRunningUntilFailure>
      <Sequence>
        <NextWaypoint goal="{goal}" index="{idx}"/>
        <ForceSuccess>
          <Sequence>
            <RetryUntilSuccessful num_attempts="3">
              <NavigateToPose goal="{goal}"/>
            </RetryUntilSuccessful>
            <SpeakText index="{idx}"/>
            <CaptureImage index="{idx}"/>
          </Sequence>
        </ForceSuccess>
      </Sequence>
    </KeepRunningUntilFailure>
  </BehaviorTree>
</root>
)";

    PatrolNode::PatrolNode(const rclcpp::NodeOptions &options)
        : rclcpp::Node("patrol_node", options)
    {
        this->declare_parameter<std::vector<double>>("waypoints", std::vector<double>{});
        this->declare_parameter<std::string>("image_dir", "/tmp/patrol_images");
        this->declare_parameter<bool>("loop", true);
        this->declare_parameter<std::string>("bt_xml", "");
        this->declare_parameter<int>("bt_tick_ms", 100);
        this->declare_parameter<bool>("enable_groot", true);
        this->declare_parameter<int>("groot_port", 1667);

        image_dir_ = this->get_parameter("image_dir").as_string();
        loop_ = this->get_parameter("loop").as_bool();
        bt_xml_ = this->get_parameter("bt_xml").as_string();
        bt_tick_ms_ = static_cast<int>(this->get_parameter("bt_tick_ms").as_int());
        enable_groot_ = this->get_parameter("enable_groot").as_bool();
        groot_port_ = static_cast<int>(this->get_parameter("groot_port").as_int());

        std::filesystem::create_directories(image_dir_);

        loadWaypoints();
    }

    void PatrolNode::loadWaypoints()
    {
        auto flat = this->get_parameter("waypoints").as_double_array();

        if (flat.empty())
        {
            RCLCPP_ERROR(get_logger(), "waypoints 参数为空，无法巡检");
            return;
        }
        if (flat.size() % 3 != 0)
        {
            RCLCPP_ERROR(
                get_logger(), "waypoints 必须为 [x,y,yaw] 三元组列表，当前 size=%zu", flat.size());
            return;
        }

        for (size_t i = 0; i < flat.size(); i += 3)
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = "map";
            pose.header.stamp = this->now();

            pose.pose.position.x = flat[i];
            pose.pose.position.y = flat[i + 1];
            pose.pose.position.z = 0.0;

            const double yaw = flat[i + 2];
            pose.pose.orientation.z = std::sin(yaw / 2.0);
            pose.pose.orientation.w = std::cos(yaw / 2.0);

            waypoints_.push_back(pose);
        }

        RCLCPP_INFO(get_logger(), "已加载 %zu 个目标点（循环模式: %s）",
                    waypoints_.size(), loop_ ? "true" : "false");
    }

    bool PatrolNode::nextWaypoint(geometry_msgs::msg::PoseStamped &pose, int &index)
    {
        if (waypoints_.empty())
        {
            return false;
        }

        size_t i = wp_index_.load();
        if (!loop_ && i >= waypoints_.size())
        {
            return false; // 单轮模式：跑完一轮就结束
        }
        i %= waypoints_.size();

        pose = waypoints_[i];
        index = static_cast<int>(i) + 1;
        wp_index_.store(i + 1);
        return true;
    }

    std::string PatrolNode::nextImagePath(int index)
    {
        const int seq = image_seq_++;
        return image_dir_ + "/patrol_p" + std::to_string(index) +
               "_" + std::to_string(seq) + ".jpg";
    }

    void PatrolNode::registerNodes(BT::BehaviorTreeFactory &factory)
    {
        factory.registerNodeType<NavigateToPoseAction>("NavigateToPose");
        factory.registerNodeType<SpeakTextAction>("SpeakText");
        factory.registerNodeType<CaptureImageAction>("CaptureImage");
        factory.registerNodeType<NextWaypoint>("NextWaypoint");
    }

    int PatrolNode::run()
    {
        if (waypoints_.empty())
        {
            RCLCPP_ERROR(get_logger(), "没有可用点位，退出");
            return 1;
        }

        const auto node = shared_from_this();

        // -----------------------------------------------------------------
        // 就绪等待：此处阻塞是安全的，因为还没进入 BT tick 循环
        // -----------------------------------------------------------------
        RCLCPP_INFO(get_logger(), "等待 navigate_to_pose action server ...");
        auto nav_client = rclcpp_action::create_client<NavigateToPose>(node, "navigate_to_pose");
        if (!nav_client->wait_for_action_server(std::chrono::seconds(60)))
        {
            RCLCPP_ERROR(get_logger(), "等待 navigate_to_pose 超时");
            return 1;
        }

        auto speak_client = node->create_client<patrol_interfaces::srv::SpeakText>("speak_text");
        RCLCPP_INFO(get_logger(), "等待 speak_text service ...");
        if (!speak_client->wait_for_service(std::chrono::seconds(30)))
        {
            RCLCPP_ERROR(get_logger(), "等待 speak_text 超时");
            return 1;
        }

        auto capture_client =
            node->create_client<patrol_interfaces::srv::CaptureImage>("capture_image");
        RCLCPP_INFO(get_logger(), "等待 capture_image service ...");
        if (!capture_client->wait_for_service(std::chrono::seconds(30)))
        {
            RCLCPP_ERROR(get_logger(), "等待 capture_image 超时");
            return 1;
        }
        nav_client.reset();
        speak_client.reset();
        capture_client.reset();

        // -----------------------------------------------------------------
        // 建树
        // -----------------------------------------------------------------
        BT::BehaviorTreeFactory factory;
        registerNodes(factory);

        auto blackboard = BT::Blackboard::create();
        blackboard->set<rclcpp::Node::SharedPtr>("node", node);
        blackboard->set<PatrolNode *>("patrol", this);

        BT::Tree tree;
        if (!bt_xml_.empty())
        {
            RCLCPP_INFO(get_logger(), "从文件加载行为树: %s", bt_xml_.c_str());
            tree = factory.createTreeFromFile(bt_xml_, blackboard);
        }
        else
        {
            RCLCPP_INFO(get_logger(), "使用内置默认行为树");
            tree = factory.createTreeFromText(kDefaultTreeXml, blackboard);
        }

        // -----------------------------------------------------------------
        // Groot2 可视化（可选）
        // -----------------------------------------------------------------
        std::unique_ptr<BT::Groot2Publisher> groot;
        if (enable_groot_)
        {
            groot = std::make_unique<BT::Groot2Publisher>(
                tree, static_cast<uint16_t>(groot_port_));
            RCLCPP_INFO(get_logger(), "Groot2 监听端口 %d", groot_port_);
        }

        // -----------------------------------------------------------------
        // 核心：tick 与 spin 交替进行，节点内部绝不 spin
        // -----------------------------------------------------------------
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);

        BT::NodeStatus status = BT::NodeStatus::RUNNING;
        RCLCPP_INFO(get_logger(), "行为树开始运行，tick 周期 %d ms", bt_tick_ms_);

        while (rclcpp::ok() && status == BT::NodeStatus::RUNNING)
        {
            status = tree.tickExactlyOnce(); // ← 唯一改动
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(bt_tick_ms_));
        }

        // 收尾：让正在 RUNNING 的节点（如导航）走 onHalted() 取消目标
        tree.haltTree();

        RCLCPP_INFO(get_logger(), "行为树结束，status=%d", static_cast<int>(status));
        return status == BT::NodeStatus::SUCCESS ? 0 : 2;
    }

} // namespace patrol_robot
