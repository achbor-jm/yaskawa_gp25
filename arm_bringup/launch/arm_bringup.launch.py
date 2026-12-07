import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Per Robot defaults. Anything on the command ine overrides these
ROBOTS = {
    "gp25": dict(pkg="yaskawa_moveit_config", launch="gazebo.launch.py", sim=True,
                 camera_tf = False, 
                 plane_z=0.75,
                 tool_yaw_deg=0.0,
                 max_reach=1.6),
    "piper": dict(pkg="piper_cell", launch="piper_real.launch.py", sim=False, camera_tf=True,
                  plane_z=0.0, tool_yaw_deg=180.0, max_reach=0.6,
            )
}

def setup(context):
    arg = lambda n : LaunchConfiguration(n).perform(context)
    robot = arg("robot")
    if robot not in ROBOTS:
        raise RuntimeError(f"The robot '{robot}' is unknown. Use one of {list(ROBOTS)}")
    cfg = ROBOTS[robot]
    pick = lambda x: float(arg(x)) if arg(x) else cfg[x]  #empty arg -> robot default

    actions =[IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory(cfg["pkg"]), "launch", cfg["launch"])
    ))]

    if cfg["camera_tf"]:
        actions.append(Node(
            package="tf2_ros",
            executable="static_transform_publisher", 
            name="camera_tf",
            arguments=["--x", arg("cam_x"), "--y", arg("cam_y"), "--z", arg("cam_z"),
                       "--qx", arg("cam_qx"), "--qy", arg("cam_qy"), "--qz", arg("cam_qz"), "--qw", arg("cam_qw"),
                       "--frame-id", "base_link", "--child-frame-id", "camera_optical",
                    ],
        ))

    if arg("selector") == "true":
        actions.append(TimerAction(period=float(arg("selector_delay")),
                                actions=[Node(
                                    package="yaskawa_moveit",
                                    executable="target_selector.py",
                                    name="target_selector",
                                    output="screen",
                                    parameters=[{
                                        "use_sim_time": cfg["sim"],
                                        "plane_z": pick("plane_z"),
                                        "tool_yaw_deg":pick("tool_yaw_deg"),
                                        "max_reach": pick("max_reach"),
                                        "camera_device":int(arg("camera_device")),
                                        "camera_info_file":os.path.expanduser(arg("camera_info_file")),
                                        "path_spacing": float(arg("path_spacing")),
                                        "path_height": float(arg("path_height")),
                                    }]
                                )]))
    return actions

def generate_launch_description():
    args=[
        ("robot", "gp25", "gp25 (Gazebo sim) or piper (real arm)"),
        ("selector", "true", "start the camera UI"),
        ("selector_delay", "5.0", "seconds to wait before starting the camera UI"),
        # camera pose in base_link (PiPER only); default = looking straight down from 0.6 m
        ("cam_x", "0.30", ""), ("cam_y", "0.0", ""), ("cam_z", "0.60", ""),
        ("cam_qx", "0.0", ""), ("cam_qy", "1.0", ""), ("cam_qz", "0.0", ""), ("cam_qw", "0.0", ""),
        # camera UI; empty = use the robot's default from ROBOTS
        ("plane_z", "", "work-surface height in base_link [m]"),
        ("tool_yaw_deg", "", "tool yaw (PiPER: 180)"),
        ("max_reach", "", "reject clicks beyond this radius [m]"),
        ("camera_device", "2", "/dev/videoN for the real camera"),
        ("camera_info_file", "~/arducam_calib/ost.yaml", "camera intrinsics"),
        ("path_spacing", "0.02", "coverage line spacing [m]"),
        ("path_height", "0.03", "TCP height above plane while covering [m]"),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(
            n, default_value=d, description=h) for n, d, h in args
        ] + [OpaqueFunction(function=setup)]
    ) 