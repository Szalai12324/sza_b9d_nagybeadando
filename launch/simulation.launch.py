import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.actions import TimerAction

def generate_launch_description():
    pkg_name = 'sza_b9d_nagybeadando'
    pkg_share = get_package_share_directory(pkg_name)
    world_path = os.path.join(pkg_share, 'worlds', 'palya.world')

    
    turtlebot_model = os.environ.get('TURTLEBOT3_MODEL', 'burger')
    
    
    turtlebot_gazebo_pkg = get_package_share_directory('turtlebot3_gazebo')
    sdf_path = os.path.join(turtlebot_gazebo_pkg, 'models', f'turtlebot3_{turtlebot_model}', 'model.sdf')

    
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_path,
            'verbose': 'false'
        }.items()
    )

    
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'turtlebot3',
            '-file', sdf_path,
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.01',
            '-timeout', '300.0'
        ],
        output='screen'
    )

   

    return LaunchDescription([
        gazebo,
        spawn_entity,
        
    ])