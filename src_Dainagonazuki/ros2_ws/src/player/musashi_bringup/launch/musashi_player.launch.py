import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # ハードウェア、ビジョン、ビヘイビアの3つの主要ノードを起動します。
    # Phase 2 以降でシミュレータ（Flatland/Gazebo）の起動コマンドもここに追加可能です。

    hardware_node = Node(
        package='musashi_hardware',
        executable='hardware_node',
        name='hardware_node',
        output='screen',
        parameters=[
            # 今後追加されるパラメータ（ID等）
        ]
    )

    vision_node = Node(
        package='musashi_vision',
        executable='vision_node',
        name='vision_node',
        output='screen'
    )

    behavior_node = Node(
        package='musashi_behavior',
        executable='behavior_node',
        name='behavior_node',
        output='screen'
    )

    return LaunchDescription([
        hardware_node,
        vision_node,
        behavior_node
    ])
