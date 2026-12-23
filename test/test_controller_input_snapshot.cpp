#include "controller_state_conversion.hpp"
#include <gtest/gtest.h>
#include <compliant_controllers/controller_input_snapshot.hpp>
#include <atomic>
#include <thread>
using namespace compliant_controllers;
TEST(InputSnapshot, UnavailableUntilCapturedAndInvalidation) {
  ControllerInputSnapshotBuffer buffer; buffer.initialize(7);
  ControllerInputSnapshot out(7); EXPECT_FALSE(buffer.copy(out));
  control::ControlCommand command(7); control::ControllerState state(7);
  state.position.setZero(); state.orientation.setIdentity();
  command.stiffness(1,4)=42.0; command.joint_torque_ff[6]=9.0;
  command.tau_ff[3]=11.0; state.q[2]=0.4;
  ASSERT_TRUE(buffer.tryPublish(command,state,123,3,0.001));
  ASSERT_TRUE(buffer.copy(out)); EXPECT_EQ(out.stamp_ns,123); EXPECT_EQ(out.clock_type,3);
  EXPECT_DOUBLE_EQ(out.period,.001); EXPECT_DOUBLE_EQ(out.command.stiffness(1,4),42.);
  EXPECT_DOUBLE_EQ(out.command.joint_torque_ff[6],9.); EXPECT_DOUBLE_EQ(out.command.tau_ff[3],11.);
  EXPECT_DOUBLE_EQ(out.state.q[2],.4); EXPECT_EQ(out.sequence,1u);
  buffer.invalidate(); EXPECT_FALSE(buffer.copy(out));
}
TEST(InputSnapshot, ConcurrentReadsNeverMixInputsFromDifferentSteps) {
  ControllerInputSnapshotBuffer buffer; buffer.initialize(7);
  std::atomic<bool> done{false}; std::atomic<int> errors{0};
  std::thread reader([&]{ ControllerInputSnapshot out(7); while(!done.load()) {
    if (buffer.copy(out) && (out.command.position.x()!=out.state.q[0] ||
        out.command.wrench[5]!=out.state.q[0] ||
        out.pivot.frame.T_ES.translation().z()!=out.state.q[0] ||
        out.stamp_ns!=static_cast<std::int64_t>(out.state.q[0]))) ++errors;
  }});
  control::ControlCommand command(7); control::ControllerState state(7);
  state.position.setZero(); state.orientation.setIdentity();
  CommandPivot pivot;
  pivot.frame.enabled = true;
  for(int i=1;i<20000;++i) {
    command.position.x()=i; command.wrench[5]=i; state.q[0]=i;
    pivot.frame.T_ES.translation().z() = i;
    buffer.tryPublish(command,state,i,3,.001,pivot);
  }
  done=true; reader.join(); EXPECT_EQ(errors.load(),0);
}

TEST(InputSnapshot, MapsEffectiveInputsToExistingMessages) {
  ControllerInputSnapshot sample(7);
  sample.command.position.x() = 0.1;
  sample.command.velocity[5] = 0.2;
  sample.command.wrench[4] = 0.3;
  sample.command.q_ns_des[0] = 0.4;
  sample.command.tau_ff[6] = 0.5;
  sample.command.joint_position[0] = 0.6;
  sample.command.joint_torque_ff[6] = 0.7;
  sample.state.position.setZero();
  sample.state.orientation.setIdentity();
  sample.state.q[0] = 0.8;
  sample.state.dq[1] = 0.9;
  sample.state.tau[6] = 1.0;
  for (int i = 0; i < 36; ++i) {
    sample.command.stiffness(i / 6, i % 6) = i;
    sample.command.damping(i / 6, i % 6) = 100 + i;
  }

  compliant_controllers_msgs::srv::GetControllerState::Response response;
  response.sample_stamp.sec = 42;
  response.reference_frame = "base";
  response.control_frame = "tcp";
  fillControllerInputs(sample, response);
  const auto& cart = response.cartesian_command;
  const auto& joint = response.joint_command;
  const auto& state = response.joint_state;
  EXPECT_EQ(cart.header.frame_id, "base");
  EXPECT_EQ(cart.target_frame, "tcp");
  EXPECT_EQ(cart.header.stamp, response.sample_stamp);
  EXPECT_EQ(joint.header.stamp, response.sample_stamp);
  EXPECT_EQ(state.header.stamp, response.sample_stamp);
  EXPECT_EQ(cart.nj, 7);
  EXPECT_EQ(joint.nj, 7);
  EXPECT_DOUBLE_EQ(cart.pose.position.x, 0.1);
  EXPECT_DOUBLE_EQ(cart.velocity.angular.z, 0.2);
  EXPECT_DOUBLE_EQ(cart.wrench_ff.torque.y, 0.3);
  EXPECT_DOUBLE_EQ(cart.wrench.torque.y, 0.0);
  EXPECT_DOUBLE_EQ(cart.nullspace_position.at(0), 0.4);
  EXPECT_DOUBLE_EQ(cart.torques_ff.at(6), 0.5);
  EXPECT_DOUBLE_EQ(joint.position.at(0), 0.6);
  EXPECT_DOUBLE_EQ(joint.torques_ff.at(6), 0.7);
  EXPECT_DOUBLE_EQ(response.pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(state.position.at(0), 0.8);
  EXPECT_DOUBLE_EQ(state.velocity.at(1), 0.9);
  EXPECT_DOUBLE_EQ(state.effort.at(6), 1.0);
  for (int i = 0; i < 36; ++i) {
    EXPECT_DOUBLE_EQ(response.stiffness[i], i);
    EXPECT_DOUBLE_EQ(response.damping[i], 100 + i);
  }
  EXPECT_DOUBLE_EQ(cart.stiffness_pos[1], 1);
  EXPECT_DOUBLE_EQ(cart.stiffness_ori[1], 22);
  EXPECT_DOUBLE_EQ(cart.damping_pos[3], 106);
  EXPECT_DOUBLE_EQ(cart.damping_ori[3], 127);
}
