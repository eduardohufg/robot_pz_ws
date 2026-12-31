"""Simulación completa del robot PZ.

  ros2 launch robot_pz_gazebo gazebo.launch.py                    # SLAM + Nav2 + RViz
  ros2 launch robot_pz_gazebo gazebo.launch.py explorar:=true     # explora y mapea solo
  ros2 launch robot_pz_gazebo gazebo.launch.py slam:=false        # navega con el mapa guardado
  ros2 launch robot_pz_gazebo gazebo.launch.py mundo:=loft        # departamento | casa_familiar | loft | casa | vacio
  ros2 launch robot_pz_gazebo gazebo.launch.py nav:=false         # solo robot, sensores y EKF
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


RENDER = {
    'auto': {},
    'software': {'LIBGL_ALWAYS_SOFTWARE': '1', '__GLX_VENDOR_LIBRARY_NAME': 'mesa',
                 '__EGL_VENDOR_LIBRARY_FILENAMES': '/usr/share/glvnd/egl_vendor.d/50_mesa.json'},
    'nvidia': {'__NV_PRIME_RENDER_OFFLOAD': '1', '__GLX_VENDOR_LIBRARY_NAME': 'nvidia'},
    'ogre': {},
}


def ajusta_render(context):
    modo = LaunchConfiguration('render').perform(context)
    if modo not in RENDER:
        raise RuntimeError(f'render:={modo} no existe; usa {", ".join(RENDER)}')
    context.launch_configurations['motor'] = '--render-engine-server ogre ' if modo == 'ogre' else ''
    return [SetEnvironmentVariable(k, v) for k, v in RENDER[modo].items()]


def generate_launch_description():
    gz = get_package_share_directory('robot_pz_gazebo')
    desc = get_package_share_directory('robot_pz_description')
    nav = get_package_share_directory('robot_pz_navigation')
    cfg = LaunchConfiguration
    sin_pantalla = '' if os.environ.get('DISPLAY') else '--headless-rendering '

    args = [
        DeclareLaunchArgument('mundo', default_value='casa', description='departamento | casa_familiar | loft | casa | vacio'),
        DeclareLaunchArgument('x', default_value='0.0', description='Posición inicial en m'),
        DeclareLaunchArgument('y', default_value='0.0', description='Posición inicial en m'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Orientación inicial en rad'),
        DeclareLaunchArgument('masa', default_value='2.5', description='Masa total del robot en kg'),
        DeclareLaunchArgument('inclinacion_camara', default_value='0', description='Grados hacia arriba'),
        DeclareLaunchArgument('render', default_value='software',
                              description='software (CPU, el más seguro) | auto (GPU que use el sistema) | nvidia (laptop híbrida) | ogre'),
        DeclareLaunchArgument('gui', default_value='true', description='Ventana de Gazebo'),
        DeclareLaunchArgument('rviz', default_value='true', description='Ventana de RViz'),
        DeclareLaunchArgument('nav', default_value='true', description='Lanza SLAM/AMCL + Nav2'),
        DeclareLaunchArgument('slam', default_value='true', description='true: SLAM; false: mapa guardado + AMCL'),
        DeclareLaunchArgument('mapa', default_value=[os.path.join(nav, 'maps') + '/', cfg('mundo'), '.yaml'],
                              description='Mapa para slam:=false'),
        DeclareLaunchArgument('explorar', default_value='false', description='Explora solo, regresa y guarda el mapa'),
        DeclareLaunchArgument('guardar', default_value=os.path.expanduser('~/mapa_pz'),
                              description='Dónde guarda el mapa el explorador, sin extensión'),
    ]
    urdf = ParameterValue(Command(['xacro ', os.path.join(desc, 'urdf', 'robot_pz.urdf.xacro'),
                                   ' masa_total:=', cfg('masa'),
                                   ' inclinacion_camara:=', cfg('inclinacion_camara')]), value_type=str)
    mundo = [os.path.join(gz, 'worlds') + '/', cfg('mundo'), '.sdf']
    gz_launch = PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py'))

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': urdf, 'use_sim_time': True}])
    crear = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', 'robot_pz', '-topic', 'robot_description', '-z', '0.002',
                            '-x', cfg('x'), '-y', cfg('y'), '-Y', cfg('yaw')])
    puente = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': os.path.join(gz, 'config', 'puente.yaml'), 'use_sim_time': True}])
    ctrl = Node(package='controller_manager', executable='spawner', output='screen',
                arguments=['joint_state_broadcaster', 'diff_drive_controller', '--controller-manager-timeout', '120'])
    ekf = Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
               parameters=[os.path.join(nav, 'config', 'ekf.yaml'), {'use_sim_time': True}],
               remappings=[('odometry/filtered', '/odom')])
    navegacion = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'navegacion.launch.py')),
        condition=IfCondition(cfg('nav')),
        launch_arguments={'use_sim_time': 'true', 'slam': cfg('slam'), 'mapa': cfg('mapa'),
                          'explorar': cfg('explorar'), 'guardar': cfg('guardar'), 'x': cfg('x'), 'y': cfg('y'), 'yaw': cfg('yaw')}.items())
    revisa = Node(package='robot_pz_gazebo', executable='revisa_lidar.py', output='screen',
                  parameters=[{'mundo': cfg('mundo'), 'render': cfg('render')}])
    rviz = Node(package='rviz2', executable='rviz2', condition=IfCondition(cfg('rviz')),
                arguments=['-d', os.path.join(nav, 'rviz', 'navegacion.rviz')], parameters=[{'use_sim_time': True}])

    modelos = os.path.join(gz, 'models')
    return LaunchDescription(args + [
        OpaqueFunction(function=ajusta_render),
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', modelos),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', modelos),
        IncludeLaunchDescription(gz_launch, condition=IfCondition(cfg('gui')),
                                 launch_arguments={'gz_args': ['-r -v 2 ', cfg('motor')] + mundo, 'on_exit_shutdown': 'true'}.items()),
        IncludeLaunchDescription(gz_launch, condition=UnlessCondition(cfg('gui')),
                                 launch_arguments={'gz_args': ['-r -s -v 2 ' + sin_pantalla, cfg('motor')] + mundo}.items()),
        rsp, puente, crear, rviz,
        # El plugin de ros2_control existe hasta que el robot aparece. La navegación espera odometría y un LiDAR que ya ve:
        # si el SLAM recibe un primer barrido vacío, su mapa se queda en 0x0.
        RegisterEventHandler(OnProcessExit(target_action=crear, on_exit=[ctrl])),
        RegisterEventHandler(OnProcessExit(target_action=ctrl, on_exit=[ekf, revisa])),
        RegisterEventHandler(OnProcessExit(
            target_action=revisa, on_exit=lambda ev, ctx: [navegacion] if ev.returncode == 0 else None)),
    ])
