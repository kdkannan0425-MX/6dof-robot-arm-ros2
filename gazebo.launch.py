from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    share=Path(get_package_share_directory('dinesh_arm_demo'))
    description=(share/'urdf/arm.urdf').read_text().replace('$(find dinesh_arm_demo)/config/controllers.yaml',str(share/'config/controllers.yaml'))
    gazebo=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('ros_gz_sim'))/'launch/gz_sim.launch.py')),launch_arguments={'gz_args':'-r empty.sdf'}.items())
    state=Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':description,'use_sim_time':True}],output='screen')
    spawn=Node(package='ros_gz_sim',executable='create',arguments=['-name','dinesh_arm','-topic','robot_description'],output='screen')
    broadcaster=Node(package='controller_manager',executable='spawner',arguments=['joint_state_broadcaster','--controller-manager-timeout','90'],output='screen')
    trajectory=Node(package='controller_manager',executable='spawner',arguments=['joint_trajectory_controller','--controller-manager-timeout','90'],output='screen')
    clock=Node(package='ros_gz_bridge',executable='parameter_bridge',arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],output='screen')
    return LaunchDescription([gazebo,state,clock,RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=[broadcaster])),RegisterEventHandler(OnProcessExit(target_action=broadcaster,on_exit=[trajectory])),spawn])
