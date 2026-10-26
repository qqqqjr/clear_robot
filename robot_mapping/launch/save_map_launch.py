from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo


def generate_launch_description():
    save_path = '/home/ztl/Share/clean_robot/src/robot_mapping/map/map'

    return LaunchDescription([
        LogInfo(msg='保存地图...'),

        # 1. pgm + yaml (AMCL 用)
        ExecuteProcess(
            cmd=['ros2', 'service', 'call', '/slam_toolbox/save_map',
                 'slam_toolbox/srv/SaveMap',
                 "'{name: {data: " + save_path + "}}'"],
            output='screen',
            shell=True,
            name='save_map'),

        # 2. posegraph + data (slam_toolbox 定位用)
        ExecuteProcess(
            cmd=['ros2', 'service', 'call', '/slam_toolbox/serialize_map',
                 'slam_toolbox/srv/SerializePoseGraph',
                 "'{filename: " + save_path + "}'"],
            output='screen',
            shell=True,
            name='save_posegraph'),
    ])
