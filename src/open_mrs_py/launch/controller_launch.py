from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node

def generate_launch_description(): 

    num_robot = DeclareLaunchArgument(
      'num_robot', default_value=TextSubstitution(text='5')
    )

    ld = LaunchDescription()

    controllers = []
    for i in range(num_robot):
        controller = Node(package='open_mrs_py', 
                          executable='vel_controller', 
                          name=f'controller{i}',
                          parameters=[{
                              'self_idx': i,
                              'num_robot': LaunchConfiguration('num_robot')
                          }])
        controllers.append(controller)
        ld.add_action(controller)

    eso_sync = Node(package='open_mrs_py',
                    executable='eso_sync',
                    name='eso_sync',
                    parameters=[{
                        'num_robot': LaunchConfiguration('num_robot')
                    }])
    
    ld.add_action(num_robot)
    ld.add_action(eso_sync)

    return ld