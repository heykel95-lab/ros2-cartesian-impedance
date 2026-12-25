#include <memory>
#include <optional>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "cartesian_impedance/controller.hpp"

/// Computes joint torques for every joint state. Holds the first pose until a target arrives.
class ControllerNode : public rclcpp::Node
{
public:
  ControllerNode()
  : Node("impedance_controller")
  {
    const double linear = declare_parameter("translational_stiffness", 400.0);
    const double angular = declare_parameter("rotational_stiffness", 20.0);
    gains_.stiffness << linear, linear, linear, angular, angular, angular;
    gains_.damping_ratio = declare_parameter("damping_ratio", 1.0);
    gains_.nullspace_damping = declare_parameter("nullspace_damping", 2.0);

    torques_ = create_publisher<std_msgs::msg::Float64MultiArray>("joint_torques", 10);
    pose_ = create_publisher<geometry_msgs::msg::PoseStamped>("ee_pose", 10);
    targets_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "target_pose", 10,
      [this](const geometry_msgs::msg::PoseStamped & msg) {set_target(msg);});
    states_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10, [this](const sensor_msgs::msg::JointState & msg) {update(msg);});
  }

private:
  void set_target(const geometry_msgs::msg::PoseStamped & msg)
  {
    const auto & p = msg.pose.position;
    const auto & o = msg.pose.orientation;
    const Eigen::Quaterniond q(o.w, o.x, o.y, o.z);
    if (q.norm() < 1e-6) {
      RCLCPP_WARN(get_logger(), "Target ignored: the orientation is not a valid quaternion");
      return;
    }
    Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
    target.translation() << p.x, p.y, p.z;
    target.linear() = q.normalized().toRotationMatrix();
    target_ = target;
  }

  void update(const sensor_msgs::msg::JointState & msg)
  {
    using cartesian_impedance::Vector7;
    if (msg.position.size() != 7 || msg.velocity.size() != 7) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Expected 7 joints");
      return;
    }
    const Vector7 q = Eigen::Map<const Vector7>(msg.position.data());
    const Vector7 dq = Eigen::Map<const Vector7>(msg.velocity.data());
    const Eigen::Isometry3d pose = cartesian_impedance::kinematics(q).pose;
    if (!target_) {
      target_ = pose;
    }
    const Vector7 torque = cartesian_impedance::impedance_torque(q, dq, *target_, gains_);
    std_msgs::msg::Float64MultiArray command;
    command.data.assign(torque.data(), torque.data() + 7);
    torques_->publish(command);

    const Eigen::Quaterniond o(pose.linear());
    geometry_msgs::msg::PoseStamped current;
    current.header.stamp = msg.header.stamp;
    current.header.frame_id = "base";
    current.pose.position.x = pose.translation().x();
    current.pose.position.y = pose.translation().y();
    current.pose.position.z = pose.translation().z();
    current.pose.orientation.w = o.w();
    current.pose.orientation.x = o.x();
    current.pose.orientation.y = o.y();
    current.pose.orientation.z = o.z();
    pose_->publish(current);
  }

  cartesian_impedance::Gains gains_;
  std::optional<Eigen::Isometry3d> target_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr torques_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr targets_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr states_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControllerNode>());
  rclcpp::shutdown();
}
