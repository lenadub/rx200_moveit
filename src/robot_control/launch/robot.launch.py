import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    hardware_type_arg = DeclareLaunchArgument(
        'hardware_type',
        default_value='fake',
        description='Robot hardware type (fake or real)'
    )
    rviz_config = os.path.join(get_package_share_directory('robot_control'), 'config', 'robot.rviz')
    filter_params = os.path.join(get_package_share_directory('robot_control'), 'config', 'filter_params.yaml')

    interbotix_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('interbotix_xsarm_moveit'), 'launch', 'xsarm_moveit.launch.py')),
        launch_arguments={
            'robot_model': 'rx200',
            'hardware_type': LaunchConfiguration('hardware_type'),
            'external_urdf_loc': os.path.join(
                get_package_share_directory('robot_control'), 'urdf', 'rx200_camera.urdf.xacro'
            ),
            'rviz_config_file': rviz_config,
        }.items())

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
        launch_arguments={
            'pointcloud.enable': 'true',
            'align_depth.enable': 'true',
        }.items())

    pointcloud_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('interbotix_perception_modules'), 'launch', 'pc_filter.launch.py')),
        launch_arguments={
            'enable_pipeline': 'true',
            'cloud_filter': '/camera/camera/depth/color/points',
            'use_pointcloud_tuner_gui': 'false',
            'filter_params': filter_params,
        }.items())

    action_client = Node(
        package='rx200_moveit_control',
        executable='action_client',
        name='action_client',
        output='screen'
    )
    cube_localization = Node(
        package='rx200_moveit_control',
        executable='cube_localization',
        name='cube_localization',
        output='screen'
    )
    rx200_gui = Node(
        package='rx200_moveit_control',
        executable='rx200_gui',
        name='rx200_gui',
        output='screen'
    )
    return LaunchDescription([
        hardware_type_arg,
        interbotix_launch,
        camera_launch,
        pointcloud_launch,
        action_client,
        cube_localization,
        rx200_gui
    ])
