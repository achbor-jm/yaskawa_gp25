#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose_stamped.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("click_to_move",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

        // Copy robot model params from the running move_group node
  {
    auto tmp = rclcpp::Node::make_shared("click_param_fetcher");
    auto client = std::make_shared<rclcpp::SyncParametersClient>(tmp, "/move_group");
    while (!client->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_INFO(node->get_logger(), "Waiting for /move_group parameters...");
    }
    auto names = client->list_parameters({"robot_description_kinematics"}, 10).names;
    names.push_back("robot_description");
    names.push_back("robot_description_semantic");

    for (const auto& p : client->get_parameters(names)) {
      if (!node->has_parameter(p.get_name())) {
        node->declare_parameter(p.get_name(), p.get_parameter_value());
      }
    }
  }

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
//   std::thread([&exec]() { exec.spin(); }).detach();

  moveit::planning_interface::MoveGroupInterface arm(node, "yaskawa_arm");  // your group name
  arm.setEndEffectorLink("afd120_tcp");
  arm.setMaxVelocityScalingFactor(0.2);
  auto pub =  node->create_publisher<geometry_msgs::msg::PoseStamped>("/target_pose", 10);

  auto sub = node->create_subscription<geometry_msgs::msg::PointStamped>(
    "/clicked_point", 10,
    [&](geometry_msgs::msg::PointStamped::SharedPtr msg) {
      geometry_msgs::msg::PoseStamped target;
      target.header = msg->header;
      target.pose.position = msg->point;
      target.pose.position.z += 0.10;           // hover 10 cm above surface
      target.pose.orientation.x = 1.0;          // tool pointing down (180° about X)
      target.pose.orientation.w = 0.0;

      arm.setPoseTarget(target);
      pub->publish(target);
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      if (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        arm.execute(plan);
      } else {
        RCLCPP_WARN(node->get_logger(), "Planning failed for clicked point");
      }
    });

  exec.spin();
//   rclcpp::spin(node);  // keep alive
  rclcpp::shutdown();
  return 0;
}