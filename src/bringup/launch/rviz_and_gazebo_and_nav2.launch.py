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

    # URDF中使用了mesh文件，gazebo需要知道mesh的路径。这里设置GZ_SIM_RESOURCE_PATH环境变量，指向description包的share目录
    # 这个环境变量只会影响之后启动的进程，并且只影响launch启动的进程，在外面的shell中不生效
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

    # 启动gazebo，添加世界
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

    # 把机器人模型放进gazebo世界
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


    # t=0s    launch 启动
    #     ├─ robot_state_publisher 起来，立刻发布 /robot_description
    #     ├─ gz_sim.launch.py 开始拉起 gz server + GUI（要几秒）
    #     └─ rviz 起来

    # t=5s    spawn_robot 启动：
    #           ros_gz_sim create -topic robot_description
    #           → 订阅 /robot_description 拿到 URDF
    #           → 调 Gazebo 的 spawn 服务把模型放进世界

    # t≈5~7s  模型被 spawn 进世界后，它自带的 gz_ros2_control 插件才执行 Configure
    #         → 这时 controller_manager 节点才出现

    # t=8s    spawner 启动 → 找 /controller_manager/list_controllers
    #         → 加载并激活 joint_state_broadcaster、diff_drive_controller

    patrol_robot_share = get_package_share_directory('patrol_robot')
    patrol_params_file = os.path.join(patrol_robot_share, 'config', 'patrol.yaml')
    patrol_node = Node(
        package='patrol_robot',
        executable='patrol_node',
        name='patrol_node',
        output='screen',
        parameters=[
            patrol_params_file,
            {'use_sim_time': True},
        ],
    )
    patrol_delayed = TimerAction(period=15.0, actions=[patrol_node])

    return LaunchDescription([
        set_gz_resource_path,
        robot_state_publisher,
        rviz,
        gazebo,
        bridge,
        spawn_delayed,
        controllers_delayed,
        patrol_delayed,
    ])