import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument

def generate_launch_description():

    pkg_share = get_package_share_directory('hik_camera')
    default_config_path = os.path.join(pkg_share, 'config', 'config_path.yaml')

    # 声明 launch 参数
    declare_config_path_arg = DeclareLaunchArgument(
        'config_path',
        default_value=default_config_path,
        description='Path to the config file'
    )

    # 获取参数值
    config_path = LaunchConfiguration('config_path')

    # 定义节点
    camera_node = Node(
        package='hik_camera',
        executable='hik_camera', # 必须与 CMakeLists.txt 中的 add_executable 一致
        name='hik_camera',
        output='screen',
        parameters=[{'config_path': config_path}],
        arguments=[config_path]
    )

    return LaunchDescription([
        declare_config_path_arg,
        camera_node
    ])
