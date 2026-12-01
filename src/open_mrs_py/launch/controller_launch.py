from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    num_robot = int(context.launch_configurations['num_robot'])
    if num_robot <= 0:
        raise ValueError('num_robot must be greater than zero')

    controllers = []
    for i in range(num_robot):
        controller = Node(
            package='open_mrs_py',
            executable='vel_controller',
            name=f'controller{i}',
            parameters=[{
                'self_idx': i,
                'num_robot': num_robot,
            }],
        )
        controllers.append(controller)

    eso_sync = Node(
        package='open_mrs_py',
        executable='eso_sync',
        name='eso_sync',
        parameters=[{'num_robot': num_robot}],
    )

    return controllers + [eso_sync]


def generate_launch_description():
    num_robot = DeclareLaunchArgument(
        'num_robot',
        default_value='5',
        description='Number of robots/controllers to launch',
    )

    return LaunchDescription([
        num_robot,
        OpaqueFunction(function=launch_setup),
    ])