import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription, TimerAction, SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('description')

    model_path = os.path.join(pkg_share, 'urdf', 'r3x.ros2_control.urdf')
    rviz_config_path = os.path.join(pkg_share, 'config', 'default.rviz')

    # URDF可以直接read,如果是xacro，那么使用command处理
    # urdf里的ros2_control插件部分，填写yaml路径时使用了(find description)。但是ros_gz_sim create不会替换，这里使用python手动替换成share路径
    with open(model_path, 'r') as f:
        robot_description_content = f.read()
    robot_description_content = robot_description_content.replace(
            '$(find description)', pkg_share)

    # 让 Gazebo 能解析 model://description/...
    gz_resource_path = os.path.join(get_package_prefix('description'), 'share')
    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=gz_resource_path,
    )

    # 启动robot_state_publisher节点
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # 启动rviz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # 启动gazebo，添加世界模型
    world_file = os.path.join(pkg_share, 'config', 'house.sdf')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r -v 4 {world_file}'}.items(),
    )

    # 桥接时间话题
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # 
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_r3x',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'r3x',
            '-x', '0', '-y', '0', '-z', '0.05',
        ],
    )
    # 延迟 spawn，等 Gazebo 起来
    spawn_delayed = TimerAction(period=5.0, actions=[spawn_robot])

    spawn_controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', 'diff_drive_controller'],
        output='screen',
    )
    # 再延迟 spawner，等模型 spawn 完、controller_manager 起好
    controllers_delayed = TimerAction(period=8.0, actions=[spawn_controllers])

    return LaunchDescription([
        set_gz_resource_path,
        robot_state_publisher,
        rviz,
        gazebo,
        bridge,
        spawn_delayed,
        controllers_delayed,
    ])