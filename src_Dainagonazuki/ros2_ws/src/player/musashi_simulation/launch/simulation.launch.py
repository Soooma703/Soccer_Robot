import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # パッケージ共有ディレクトリのパスを取得
    sim_pkg_dir = get_package_share_directory('musashi_simulation')
    world_path = os.path.join(sim_pkg_dir, 'world', 'msl_field.yaml')
    robot_model_path = os.path.join(sim_pkg_dir, 'models', 'omni_robot.yaml')

    # 1. Flatland Server (シミュレータ本体) の起動
    # world_path を引数に渡し、22m x 14m のフィールドを生成します。
    flatland_server = Node(
        package='flatland_server',
        executable='flatland_server',
        output='screen',
        parameters=[{
            'world_path': world_path,
            'update_rate': 100.0,
            'step_size': 0.01,
            'show_viz': 1.0,
            'viz_pub_rate': 30.0
        }]
    )

    # 2. ロボットスポナー (サービスコールを実行してモデルを配置)
    from launch.actions import ExecuteProcess
    srv_args = '{"yaml_path": "' + robot_model_path + '", "name": "robot_1", "ns": "", "pose": {"x": 0.0, "y": 0.0, "theta": 0.0}}'
    spawn_robot = ExecuteProcess(
        cmd=['sleep 3 && ros2 service call /spawn_model flatland_msgs/srv/SpawnModel \'' + srv_args + '\''],
        shell=True,
        name='spawn_robot',
        output='screen'
    )

    # 3. Vision Node (Perception) の起動
    # シミュレーションの時間を共有するため、use_sim_time = True に設定します。
    vision_node = Node(
        package='musashi_vision',
        executable='vision_node',
        name='vision_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # 4. Behavior Node (AI) の起動
    # 実機かシミュレータかを意識せず、/cmd_vel を発行し続けます。
    behavior_node = Node(
        package='musashi_behavior',
        executable='behavior_node',
        name='behavior_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # hardware_node は Flatland がその役割 (HAL) を担うため起動しません。
    # Flatlandが /cmd_vel を受信し、/odom を配信します。

    return LaunchDescription([
        flatland_server,
        spawn_robot,
        vision_node,
        behavior_node
    ])
