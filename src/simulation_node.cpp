#include <chrono>
#include <memory>

#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "cartesian_impedance/model.hpp"

/// Simulates the arm at 1 kHz: joint torques in, joint states and contact force out.
class SimulationNode : public rclcpp::Node
{
public:
  SimulationNode()
  : Node("arm_simulation")
  {
    arm_.surface_z = declare_parameter("surface_z", -1.0);
    arm_.surface_stiffness = declare_parameter("surface_stiffness", 5000.0);
    states_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    contact_ = create_publisher<geometry_msgs::msg::WrenchStamped>("contact_wrench", 10);
    torques_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      "joint_torques", 10, [this](const std_msgs::msg::Float64MultiArray & msg) {
        if (msg.data.size() != 7) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Expected 7 joint torques");
          return;
        }
        torque_ = Eigen::Map<const cartesian_impedance::Vector7>(msg.data.data());
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] {step();});
  }

private:
  void step()
  {
    arm_.step(torque_, 0.001);
    sensor_msgs::msg::JointState state;
    state.header.stamp = now();
    for (int i = 0; i < 7; ++i) {
      state.name.push_back("fr3_joint" + std::to_string(i + 1));
    }
    state.position.assign(arm_.q.data(), arm_.q.data() + 7);
    state.velocity.assign(arm_.dq.data(), arm_.dq.data() + 7);
    state.effort.assign(torque_.data(), torque_.data() + 7);
    states_->publish(state);

    geometry_msgs::msg::WrenchStamped contact;
    contact.header.stamp = state.header.stamp;
    contact.header.frame_id = "base";
    contact.wrench.force.z = arm_.contact_force;
    contact_->publish(contact);
  }

  cartesian_impedance::ArmSimulation arm_;
  cartesian_impedance::Vector7 torque_ = cartesian_impedance::Vector7::Zero();
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr states_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr contact_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr torques_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimulationNode>());
  rclcpp::shutdown();
}
