from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='pontus',
        description='Yuklenecek Gazebo dunya adi (.sdf uzantisiz)'
    )

    wamv_urdf_path = PathJoinSubstitution([
        FindPackageShare('pontus_simulation'),
        'urdf',
        'pontus_wamv.urdf.xacro'
    ])

    vrx_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('vrx_gz'),
                'launch',
                'competition.launch.py'
            ])
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'urdf': wamv_urdf_path,
        }.items()
    )

    return LaunchDescription([
        world_arg,
        vrx_launch
    ])