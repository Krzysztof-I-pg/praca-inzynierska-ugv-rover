import os
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Nazwa pakietu ROS 2 (dostosuj, jesli umiescisz pliki w innym pakiecie niz ugv_gazebo)
    pkg_name = 'ugv_gazebo'

    # Szukanie pliku moje.urdf w katalogu pakietu lub w katalogu obok pliku launch
    urdf_path = ''
    try:
        pkg_share = get_package_share_directory(pkg_name)
        candidate = os.path.join(pkg_share, 'urdf', 'moje.urdf')
        if os.path.exists(candidate):
            urdf_path = candidate
    except PackageNotFoundError:
        pass

    if not urdf_path:
        local_candidate = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'moje.urdf')
        if os.path.exists(local_candidate):
            urdf_path = local_candidate
        else:
            urdf_path = '/home/ws/src/ugv_gazebo/urdf/moje.urdf'

    with open(urdf_path, 'r', encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()

    # Argumenty uruchomieniowe
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    world = LaunchConfiguration('world')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw = LaunchConfiguration('yaw')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Uzyj zegara symulacji Gazebo (/clock)'
    )
    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Uruchom wizualizacje RViz2 razem z Gazebo'
    )
    declare_world = DeclareLaunchArgument(
        'world',
        default_value='',
        description='Opcjonalna sciezka do pliku swiata Gazebo (.world)'
    )
    declare_x_pose = DeclareLaunchArgument('x_pose', default_value='0.0')
    declare_y_pose = DeclareLaunchArgument('y_pose', default_value='0.0')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0')

    # 1. Publikacja drzewa transformacji TF i opisu robota (/robot_description)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description
        }]
    )

    # 2. Uruchomienie symulatora Gazebo Classic 11
    gazebo_pkg_share = get_package_share_directory('gazebo_ros')
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )

    # 3. Umieszczenie (spawn) wlasnego modelu URDF w swiecie Gazebo
    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_ugv_rover_custom',
        output='screen',
        arguments=[
            '-entity', 'ugv_rover_custom',
            '-topic', 'robot_description',
            '-x', x_pose,
            '-y', y_pose,
            '-z', '0.01',
            '-Y', yaw
        ]
    )

    # 4. Uruchomienie RViz2 do weryfikacji bryly i ukladow TF (laser_frame, kola, base_link)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        parameters=[{'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_use_rviz,
        declare_world,
        declare_x_pose,
        declare_y_pose,
        declare_yaw,
        robot_state_publisher_node,
        gazebo_launch,
        spawn_entity_node,
        rviz_node
    ])
