from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder("motoman_gp25", package_name='yaskawa_moveit_config').to_moveit_configs()

    yaskawa_node = Node(
        package='yaskawa_moveit',
        executable='yaskawa_moveit',
        output='screen',
        arguments=["--ros_args", "-p", "use_sim_time:=", "true"],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ]
    )

    return LaunchDescription([
        yaskawa_node
    ])