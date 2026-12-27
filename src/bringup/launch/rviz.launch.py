import os
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # 获取功能包的 install share 目录
    pkg_share = get_package_share_directory('description')

    # URDF 文件路径（纯 URDF，不是 xacro）
    model_path = os.path.join(pkg_share, 'urdf', 'r3x.urdf')

    # RViz 配置文件路径
    rviz_config_path = os.path.join(pkg_share, 'config', 'default.rviz')

    # 直接读取 URDF 文件内容（纯文本 XML）
    with open(model_path, 'r') as f:
        robot_description_content = f.read()

    # TF 发布节点：把 URDF 内容作为 robot_description 参数传入
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description_content,
        }],
        output='screen',
    )

    # 关节状态发布节点：订阅 /robot_description，发布 /joint_states
    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
    )

    # RViz 节点
    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen',
    )

    return launch.LaunchDescription([
        joint_state_publisher_node,
        robot_state_publisher_node,
        rviz_node,
    ])