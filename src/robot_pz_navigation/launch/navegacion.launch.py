"""SLAM (o AMCL con mapa guardado) + Nav2 + exploración. Sirve igual para el robot real con use_sim_time:=false."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('robot_pz_navigation')
    nav2 = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    params = os.path.join(pkg, 'config', 'nav2.yaml')
    cfg = LaunchConfiguration
    sim = {'use_sim_time': ParameterValue(cfg('use_sim_time'), value_type=bool)}
    num = lambda k: ParameterValue(cfg(k), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('slam', default_value='true'),
        DeclareLaunchArgument('mapa', default_value=os.path.join(pkg, 'maps', 'casa.yaml')),
        DeclareLaunchArgument('explorar', default_value='false'),
        DeclareLaunchArgument('guardar', default_value=os.path.expanduser('~/mapa_pz'),
                              description='Dónde guarda el mapa el explorador (sin extensión)'),
        DeclareLaunchArgument('x', default_value='0.0'), DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
             condition=IfCondition(cfg('slam')), parameters=[os.path.join(pkg, 'config', 'slam.yaml'), sim]),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             condition=UnlessCondition(cfg('slam')), parameters=[params, sim, {'yaml_filename': cfg('mapa')}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             condition=UnlessCondition(cfg('slam')),
             parameters=[params, sim, {'initial_pose.x': num('x'), 'initial_pose.y': num('y'), 'initial_pose.yaw': num('yaw')}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_localization',
             output='screen', condition=UnlessCondition(cfg('slam')),
             parameters=[sim, {'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(nav2, 'navigation_launch.py')),
                                 launch_arguments={'use_sim_time': cfg('use_sim_time'), 'params_file': params,
                                                   'autostart': 'true'}.items()),
        Node(package='robot_pz_navigation', executable='explorador.py', output='screen',
             condition=IfCondition(cfg('explorar')), parameters=[sim, {'guardar': cfg('guardar')}]),
    ])
