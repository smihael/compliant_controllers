#pragma once

#include <compliant_controllers/controller_input_snapshot.hpp>
#include <compliant_controllers_msgs/srv/get_controller_state.hpp>

namespace compliant_controllers {
inline void fillControllerInputs(
    const ControllerInputSnapshot& sample,
    compliant_controllers_msgs::srv::GetControllerState::Response& response) {
  const auto copy_pose = [](auto& pose, const auto& input) {
    pose.position.x = input.position.x();
    pose.position.y = input.position.y();
    pose.position.z = input.position.z();
    pose.orientation.x = input.orientation.x();
    pose.orientation.y = input.orientation.y();
    pose.orientation.z = input.orientation.z();
    pose.orientation.w = input.orientation.w();
  };
  const auto copy_vector = [](auto& out, const Eigen::VectorXd& in) {
    out.assign(in.data(), in.data() + in.size());
  };
  const auto& input = sample.command;
  auto& cart = response.cartesian_command;
  auto& joint = response.joint_command;
  auto& state = response.joint_state;
  cart.header.stamp = joint.header.stamp = state.header.stamp = response.sample_stamp;
  cart.header.frame_id = response.reference_frame;
  cart.target_frame = response.control_frame;
  cart.nj = joint.nj = static_cast<uint8_t>(sample.state.size());
  copy_pose(cart.pose, input);
  cart.velocity.linear.x = input.velocity[0];
  cart.velocity.linear.y = input.velocity[1];
  cart.velocity.linear.z = input.velocity[2];
  cart.velocity.angular.x = input.velocity[3];
  cart.velocity.angular.y = input.velocity[4];
  cart.velocity.angular.z = input.velocity[5];
  cart.wrench_ff.force.x = input.wrench[0];
  cart.wrench_ff.force.y = input.wrench[1];
  cart.wrench_ff.force.z = input.wrench[2];
  cart.wrench_ff.torque.x = input.wrench[3];
  cart.wrench_ff.torque.y = input.wrench[4];
  cart.wrench_ff.torque.z = input.wrench[5];
  for (int row = 0; row < 6; ++row) {
    for (int col = 0; col < 6; ++col) {
      response.stiffness[row * 6 + col] = input.stiffness(row, col);
      response.damping[row * 6 + col] = input.damping(row, col);
    }
  }
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      const auto i = row * 3 + col;
      cart.stiffness_pos[i] = input.stiffness(row, col);
      cart.stiffness_ori[i] = input.stiffness(row + 3, col + 3);
      cart.damping_pos[i] = input.damping(row, col);
      cart.damping_ori[i] = input.damping(row + 3, col + 3);
    }
  }
  copy_vector(cart.nullspace_position, input.q_ns_des);
  copy_vector(cart.nullspace_stiffness, input.k_ns);
  copy_vector(cart.nullspace_damping, input.d_ns);
  copy_vector(cart.torques_ff, input.tau_ff);
  copy_vector(joint.position, input.joint_position);
  copy_vector(joint.velocity, input.joint_velocity);
  copy_vector(joint.stiffness, input.joint_stiffness);
  copy_vector(joint.damping, input.joint_damping);
  copy_vector(joint.torques_ff, input.joint_torque_ff);
  copy_vector(state.position, sample.state.q);
  copy_vector(state.velocity, sample.state.dq);
  copy_vector(state.effort, sample.state.tau);
  copy_pose(response.pose, sample.state);
}
}  // namespace compliant_controllers
