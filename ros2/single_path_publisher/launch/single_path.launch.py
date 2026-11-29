"""启动一次规划、持续发布的节点；可关闭默认 RViz。"""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    share = Path(get_package_share_directory('single_path_publisher'))
    config = LaunchConfiguration('config_file').perform(context)
    # Fixed Frame 随同一份配置变化，避免修改 frame_id 后 RViz 仍等待 map。
    with open(config, encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    frame = data.get('publication', {}).get('frame_id', 'map')
    return [
        Node(package='single_path_publisher', executable='single_path_node',
             parameters=[{'config_file': config}], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz/single_path.rviz'), '-f', str(frame)],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('single_path_publisher'))
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('config_file', default_value=str(share / 'config/single_path.yaml')),
        OpaqueFunction(function=start),
    ])
