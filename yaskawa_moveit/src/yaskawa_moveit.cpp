#include <memory>
#include <mutex>
#include <chrono>
#include <thread>
#include <optional>
#include <geometry_msgs/msg/pose_stamped.hpp>


#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

// for robot trajectory an dpath planning
#include <geometry_msgs/msg/pose_array.hpp>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>



int main(int argc, char* argv[]){

  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "yaskawa_moveit",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  );

  auto logger = node->get_logger();


  //spin thej node in the bakground so as it runsa forever
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin(); });


  // Making the script aware of different robots for debugging and testing
  std::string planning_group, ee_link, workcell;
  double approach_height, vel_scalling, path_vel;
  node->get_parameter_or<std::string>("planning_group", planning_group, "yaskawa_arm");
  node->get_parameter_or<std::string>("ee_link", ee_link, "afd120_tcp");
  node->get_parameter_or<std::string>("workcell", workcell, "gp25");
  node->get_parameter_or<double>("approach_height", approach_height, 0.20);
  node->get_parameter_or<double>("velocity_scaling", vel_scalling, 0.3);
  node->get_parameter_or<double>("path_velocity_scalling", path_vel, 0.1);
  RCLCPP_INFO(logger,"Group: %s | EE: %s | Workcell: %s",
    planning_group.c_str(),
    ee_link.c_str(),
    workcell.c_str()
  );


  using moveit::planning_interface::MoveGroupInterface;
  MoveGroupInterface move_group_interface(node, planning_group);
  move_group_interface.setEndEffectorLink(ee_link);

  move_group_interface.setPlanningPipelineId("pilz_industrial_motion_planner");
  move_group_interface.setPlannerId("PTP");
  move_group_interface.setPlanningTime(10.0);
  move_group_interface.setMaxVelocityScalingFactor(vel_scalling);
  move_group_interface.setMaxAccelerationScalingFactor(vel_scalling);

     // making a collision region
  auto make_box = [&](const std::string& id, double sx, double sy, double sz,
                    double x, double y, double z) {
  moveit_msgs::msg::CollisionObject obj;
  obj.header.frame_id = move_group_interface.getPlanningFrame();
  obj.id = id;
  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  box.dimensions = {sx, sy, sz};
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  pose.position.x = x; pose.position.y = y; pose.position.z = z;
  obj.primitives.push_back(box);
  obj.primitive_poses.push_back(pose);
  obj.operation = obj.ADD;
  return obj;
  };

  moveit::planning_interface::PlanningSceneInterface psi;
  // psi.applyCollisionObjects({
  //   make_box("table",      0.8, 1.2, 0.75,  1.0, 0.0, 0.375),
  //   make_box("fence_back", 0.05, 3.0, 2.0, -1.5, 0.0, 1.0),
  // });
  if (workcell == "gp25"){
  psi.applyCollisionObjects({
    make_box("table",          0.8,  1.2,  0.75,   1.0,  0.0,  0.375),
    make_box("floor",          5.0,  5.0,  0.02,   0.0,  0.0, -0.02),
    make_box("fence_back",     0.02, 5.0,  2.1,   -2.5,  0.0,  1.15),
    make_box("fence_front",    0.02, 5.0,  2.1,    2.5,  0.0,  1.15),
    make_box("fence_left",     5.0,  0.02, 2.1,    0.0,  2.5,  1.15),
    make_box("fence_right_a",  3.0,  0.02, 2.1,   -1.0, -2.5,  1.15),
    make_box("fence_right_b",  1.0,  0.02, 2.1,    2.0, -2.5,  1.15),
    make_box("door",           1.0,  0.03, 2.1,    1.0, -2.5,  1.15),
    make_box("camera_beam",    0.06, 5.0,  0.06,   1.0,  0.0,  2.2),
    make_box("overhead_camera",0.10, 0.15, 0.10,   1.0,  0.0,  2.14),
    // make_box("part",           0.10, 0.10, 0.10,   1.0,  0.0,  0.80),
  });
}
  //storing the latest received targets from the terminal/Userx;
  std::mutex mtx;
  std::optional<geometry_msgs::msg::PoseStamped> pending;

  auto sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "target_pose",
    10,
    [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mtx);
      pending = *msg;
      RCLCPP_INFO(logger, "New target: x = %.3f y = %.3f z=%.3f",
        msg->pose.position.x,
        msg->pose.position.y,
        msg->pose.position.z
      );
  });
  
  std::mutex path_mtx;
  geometry_msgs::msg::PoseArray::SharedPtr pending_path;
  auto path_sub = node->create_subscription<geometry_msgs::msg::PoseArray>(
    "coverage_path", 10,
    [&] (geometry_msgs::msg::PoseArray::SharedPtr msg) {
      std::lock_guard<std::mutex> lk(path_mtx);
      pending_path = msg;
      RCLCPP_INFO(node->get_logger(), "Coverage Path received: %zu poses", msg->poses.size());
    }
  );

  RCLCPP_INFO(logger, "Ready, Waiting for commands on /target_pose ...");

   // Plan + execute with Pilz (given planner), fall back to OMPL (avoids obstacles)
  /*auto plan_and_go = [&](const geometry_msgs::msg::PoseStamped& pose,
                         const std::string& pilz_planner) -> bool {
    move_group_interface.setStartStateToCurrentState();
    move_group_interface.setPoseTarget(pose, ee_link);
    MoveGroupInterface::Plan plan;

    move_group_interface.setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group_interface.setPlannerId(pilz_planner);
    bool ok = (move_group_interface.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if (!ok && pilz_planner == "PTP") {   // never replace a LIN move with a wandering path
      RCLCPP_WARN(logger, "Pilz %s failed, planning around obstacles with OMPL...", pilz_planner.c_str());
      move_group_interface.setPlanningPipelineId("ompl");
      move_group_interface.setPlannerId("RRTConnectkConfigDefault");
      ok = (move_group_interface.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    }
    if (!ok) return false;
    return move_group_interface.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS;
  };

  const double approach_height = 0.20;   // [m] safe height above the target
  */




  // Settig up the Coverage routine now
  auto run_coverage = [&](const geometry_msgs::msg::PoseArray& path) -> bool {
    using moveit::core::MoveItErrorCode;
    moveit::planning_interface::MoveGroupInterface::Plan plan;

    // 1) move in free space to hover about the first point (Pilz PTP, OMPL fallback)
    geometry_msgs::msg::Pose hover = path.poses.front();
    hover.position.z += approach_height;
    move_group_interface.setStartStateToCurrentState();
    move_group_interface.setPoseTarget(hover, ee_link);

    if (move_group_interface.plan(plan) != MoveItErrorCode::SUCCESS){
      move_group_interface.setPlanningPipelineId("ompl");
      move_group_interface.setPlannerId("RRTConnectkConfigDefault");
      bool ok = move_group_interface.plan(plan) == MoveItErrorCode::SUCCESS;
      move_group_interface.setPlanningPipelineId("pilz_industrial_motion_planner");
      move_group_interface.setPlannerId("PTP");
      
      if (!ok) {RCLCPP_ERROR(node->get_logger(), "Coverage cannot reach hover point"); return false;}
    }

    if (move_group_interface.execute(plan) != MoveItErrorCode::SUCCESS) return false;


    // 2) cartesina path: hover --> descend --> zig-zag movement --> retract
    std::vector<geometry_msgs::msg::Pose> wps{hover};
    wps.insert(wps.end(), path.poses.begin(), path.poses.end());
    geometry_msgs::msg::Pose up = path.poses.back();
    up.position.z += approach_height;
    wps.push_back(up);

    moveit_msgs::msg::RobotTrajectory traj;
    move_group_interface.setStartStateToCurrentState();
    double frac = move_group_interface.computeCartesianPath(wps, 0.005, 0.0, traj);
    if(frac < 0.99){
      RCLCPP_ERROR(node->get_logger(), "Covergae: only %.0f%% of path is feasible, aborting now!", frac * 100.0);
      return false;
    }


    // 30 re-time at a safe speed (computeCartesianPath times it at full speed)
    robot_trajectory::RobotTrajectory rt(move_group_interface.getRobotModel(), move_group_interface.getName());
    rt.setRobotTrajectoryMsg(*move_group_interface.getCurrentState(), traj);
    trajectory_processing::TimeOptimalTrajectoryGeneration time_opt_traj_gen;
    if (!time_opt_traj_gen.computeTimeStamps(rt, path_vel, path_vel)){
      RCLCPP_ERROR(node->get_logger(), "Coverage: Time parameterization failed!");
      return false;
    }
    rt.getRobotTrajectoryMsg(traj);
    plan.trajectory_ = traj;
    RCLCPP_INFO(node->get_logger(), "Coverage: Executing %zu points", traj.joint_trajectory.points.size());

    return move_group_interface.execute(plan) == MoveItErrorCode::SUCCESS;
  };



  // Main Looopp
  while (rclcpp::ok()){
    geometry_msgs::msg::PoseArray::SharedPtr path;
    {
      std::lock_guard<std::mutex> lk(path_mtx);
      path.swap(pending_path);
    }

    if (path && !path->poses.empty()){
      run_coverage(*path);
      continue;
    }


    std::optional<geometry_msgs::msg::PoseStamped> target;
    {
      std::lock_guard<std::mutex> lock(mtx);
      target.swap(pending);
    }

    if(target){
      if(target->header.frame_id.empty())
        target->header.frame_id = move_group_interface.getPlanningFrame();

      // Move to a point above the target (avoid the obstacles on the way)

      /*auto above = *target;
      above.pose.position.z += approach_height;
      if(!plan_and_go(above, "PTP")){
        RCLCPP_ERROR(logger, "Could not reach the approach point. Select another point");
        continue;
      }

      // Going dtrsaight to the desired position
      if(plan_and_go(*target, "LIN"))
        RCLCPP_INFO(logger, "Reached target. Waiting for the next pose");
      else
        RCLCPP_ERROR(logger, "Straight descent blocked or unreachable");
      */


      // the below block swept the tool across the plane with the haight

      move_group_interface.setStartStateToCurrentState();
      move_group_interface.setPoseTarget(*target, ee_link);

      MoveGroupInterface::Plan plan;
      bool ok = (move_group_interface.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
      if(!ok){
        RCLCPP_WARN(logger, "Pilz failed! Switching ot OMPL..");
        move_group_interface.setPlanningPipelineId("ompl");
        move_group_interface.setPlannerId("RRTConnectkConfigDefault");
        ok = (move_group_interface.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        move_group_interface.setPlanningPipelineId("pilz_industrial_motion_planner");
        move_group_interface.setPlannerId("PTP");
      }
      if(ok){
        RCLCPP_INFO(logger, "Plan Found, Executing ...");
        if (move_group_interface.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS)
          RCLCPP_INFO(logger, "Reached target. Waiting for the next pose.");
        else RCLCPP_INFO(logger, "Execution Failed!");
      }else{
        RCLCPP_INFO(logger, "Planning failed! Point unreachable or oUt of range. Select another point.");
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }




  rclcpp::shutdown();
  spinner.join();
  return 0;
}
/*int main(int argc, char * argv[])
{
  // Initialize ROS and create the Node
  rclcpp::init(argc, argv);
  auto const node = std::make_shared<rclcpp::Node>(
    "hello_moveit",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  );

  // Create a ROS logger
  auto const logger = rclcpp::get_logger("hello_moveit");

 

  // Next step goes here
  using moveit::planning_interface::MoveGroupInterface;
  auto move_group_interface = MoveGroupInterface(node, "yaskawa_arm");

  // Setting a target pose
  auto const target_pose = [] {
    geometry_msgs::msg::Pose msg;
    msg.orientation.x = 1.0;
    msg.orientation.y = 0.0;   // tool pointing down-ish; adjust to tf2_echo output
    msg.orientation.z = 0.0;
    msg.orientation.w = 0.0;
    msg.position.x = 1.0;
    msg.position.y = 0.0;
    msg.position.z = 0.97;
    return msg;
  } ();

  move_group_interface.setPoseTarget(tarFO] [1795679895.851303472] [target_selector]: Pixel (1006, 410) --->>> target x = 0.938 y = -0.458, z = 0.800
[INFO] [1795679897.103157256] [target_selector]: Click at pixel (992, 560)
[INFO] [1795679897.103610689] [target_selector]: Pixel (992, 560) --->>> target x = 0.750 y = -0.441, z = 0.800
^CTraceback (most recent call last):
  File "/home/irvis-robtics-2/ros_ws/yaskawa_ws/install/yaskawa_moveit/lib/yaskawa_moveit/target_selector.py", line 107, in main
    rclpy.spin_once(node, timeout_sec=0.01)
  File "/opt/ros/humble/local/lib/python3.10/dist-packages/rclpy/__init__.py", line 208, in spin_once
    executor.spin_once(timeout_sec=timeout_sec)
  File "/opt/ros/humble/local/lib/python3.10/dist-packages/rclpy/executors.py", line 812, in spin_once
    self._spin_once_impl(timeout_sec)
  File "/opt/ros/humble/local/lib/python3.10/dist-packages/rclpy/executors.py", line 801, in _spin_once_impl
    handler, entity, node = self.wait_for_ready_callbacks(timeout_sec=timeout_sec)
  File "/opt/ros/humble/local/lib/python3.10/dist-packages/rclpy/executors.py", line 784, in wait_for_ready_callbacks
    return next(self._cb_iter)
  File "/opt/ros/humble/local/lib/python3.10/dist-packages/rclpy/executors.py", line 681, in _wait_for_ready_callbacks
    wait_set.wait(timeout_nsec)
KeyboardInterrupt

During handling of the above exception, another exception occurred:
get_pose);
  // std::vector<double> joints = {0.0, 0.3, -0.3, 0.0, -0.5, 0.0};
  // move_group_interface.setJointValueTarget(joints);
  // move_group_interface.setPlanningTime(10.0);

   // making a collision region
  auto make_box = [&](const std::string& id, double sx, double sy, double sz,
                    double x, double y, double z) {
  moveit_msgs::msg::CollisionObject obj;
  obj.header.frame_id = move_group_interface.getPlanningFrame();
  obj.id = id;
  shape_msgs::msg::SolidPrimitive box;
  box.type = box.BOX;
  box.dimensions = {sx, sy, sz};
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  pose.position.x = x; pose.position.y = y; pose.position.z = z;
  obj.primitives.push_back(box);
  obj.primitive_poses.push_back(pose);
  obj.operation = obj.ADD;
  return obj;
};

moveit::planning_interface::PlanningSceneInterface psi;
psi.applyCollisionObjects({
  make_box("table",      0.8, 1.2, 0.75,  1.0, 0.0, 0.375),
  make_box("fence_back", 0.05, 3.0, 2.0, -1.5, 0.0, 1.0),
});
  

  // Create a plan to that target pose
  auto const [success, plan] = [&move_group_interface]{
    moveit::planning_interface::MoveGroupInterface::Plan msg;
    auto const ok = static_cast<bool>(move_group_interface.plan(msg));
    return std::make_pair(ok, msg);
  }();

  // Execute the plan
  if(success) {
    move_group_interface.execute(plan);
  } else {
    RCLCPP_ERROR(logger, "Planning failed!");
  }

  // Shutdown ROS
  rclcpp::shutdown();
  return 0;
}*/