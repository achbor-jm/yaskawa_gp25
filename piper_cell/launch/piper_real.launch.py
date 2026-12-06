import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

MOVEIT_PKG = "piper_with_gripper_moveit"     # ← your PiPER MoveIt config package (step 1)
ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]   # ← confirm with /joint_states_single (step 2)


def generate_launch_description():
    can_port = LaunchConfiguration("can_port")
    cell = get_package_share_directory("piper_cell")
    moveit_config = (
        MoveItConfigsBuilder("piper", package_name=MOVEIT_PKG)
        .robot_description(file_path=os.path.join(cell, "urdf", "piper_with_tool.urdf.xacro"))
        .robot_description_semantic(file_path=os.path.join(cell, "config", "piper_tool.srdf"))
        .to_moveit_configs()
    )     


    # MoveIt executes through our bridge instead of ros2_control
    controllers = {
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {
            "controller_names": ["piper_arm_controller"],
            "piper_arm_controller": {
                "type": "FollowJointTrajectory",
                "action_ns": "follow_joint_trajectory",
                "default": True,
                "joints": ARM_JOINTS,
            },
        },
        "trajectory_execution": {"allowed_execution_duration_scaling": 3.0},
    }

    pilz_limits = {
        "robot_description_planning":{
            "joint_limits":{
                j: {"has_acceleration_limits":True, "max_acceleration": 2.0} for j in ARM_JOINTS},
                "cartesian_limits":{
                    "max_trans_vel": 0.5, "max_trans_acc": 1.0,
                    "max_trans_dec": -1.0, "max_rot_vel": 1.57,
                }
            }
    }
    

    driver = Node(
        package="piper", executable="piper_single_ctrl", output="screen",
        parameters=[{"can_port": can_port, "auto_enable": True, "gripper_exist": True, "gripper_val_mutiple": 2}],
        remappings=[("joint_states_single", "/joint_states")],
    )
    bridge = Node(package="piper_cell", executable="piper_trajectory_bridge.py", output="screen")
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[moveit_config.robot_description])

    camera_tf = Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["--x", "0.59", "--y", "-0.23", "--z", "0.40",
                           "--qx", "0.7071", "--qy", "-0.7071", "--qz", "0.0", "--qw", "0.0",
                           "--frame-id","base_link",
                           "--child-frame-id","overhead_camera_optical",
                ],
    )
    
    move_group = Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                      parameters=[moveit_config.to_dict(), controllers, pilz_limits])
    rviz = Node(
        package="rviz2", executable="rviz2", output="log",
        arguments=["-d", os.path.join(get_package_share_directory(MOVEIT_PKG), "config", "moveit.rviz")],
        parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics, moveit_config.planning_pipelines,
                    moveit_config.joint_limits],
    )
    commander = Node(
        package="yaskawa_moveit", executable="yaskawa_moveit", output="screen",
        parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    os.path.join(cell, "config", "piper_commander.yaml")],
    )

    

    return LaunchDescription([
        DeclareLaunchArgument("can_port", default_value="can0"),
        driver,
        bridge,
        rsp,
        camera_tf,
        move_group,
        rviz,
        commander,
    ])