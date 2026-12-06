import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, AppendEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder 

def generate_launch_description():

    moveit_config = (MoveItConfigsBuilder(
        "motoman_gp25", package_name="yaskawa_moveit_config")
        .robot_description(mappings={"use_gazebo":"true"})
        .to_moveit_configs()
    )
    pkg =  get_package_share_directory("yaskawa_moveit_config")
    sim = {"use_sim_time": True}
    
    gz_model_path = AppendEnvironmentVariable(
        "GAZEBO_MODEL_PATH",
        os.path.dirname(get_package_share_directory("motoman_gp25_support")),
    )

    gz_local_models = AppendEnvironmentVariable(
        "GAZEBO_MODEL_PATH", os.path.join(pkg, 'models')
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")
        ),
        launch_arguments = {
                "verbose": "true",
                "world":os.path.join(pkg, "worlds", "workcell1.world"),
            }.items()
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[moveit_config.robot_description, sim],
        output="screen",
    )

    camera_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--x", "1.0", "--y", "0.0", "--z", "2.14",
                   "--qx", "0.7071", "--qy", "-0.7071", "--qz", "0.0", "--qw", "0.0",
                   "--frame-id","base_link",
                   "--child-frame-id","overhead_camera_optical",
        ],
    )

    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-topic", "robot_description", "-entity", "motoman_gp25"],
        output="screen",
    )

    jsb = Node(
        package="controller_manager", 
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    arm = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["yaskawa_arm_controller"],
    )
    move_group =Node(
        package="moveit_ros_move_group",
        executable="move_group",
        parameters=[moveit_config.to_dict(), sim], 
        output="screen",
    )

    movement_commands = Node(
        package="yaskawa_moveit", 
        executable="yaskawa_moveit",
        output="screen",
        parameters=[
            moveit_config.robot_description_kinematics,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description,
            sim,
        ]
    )

    rviz=Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", os.path.join(pkg, "config", "moveit.rviz")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            sim,
        ]
    )

    return LaunchDescription([
        gz_model_path,
        gz_local_models,
        gazebo,
        rsp,
        camera_tf,
        spawn,
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn,
                on_exit=[jsb])),
        RegisterEventHandler(
                    OnProcessExit(
                        target_action=jsb,
                        on_exit=[arm])),
        move_group,
        movement_commands,
        rviz,
    ])