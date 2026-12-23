#include <compliant_controllers/cartesian_impedance_impl.hpp>
#include <gtest/gtest.h>

namespace compliant_controllers {
TEST(OnlinePivot, RotatingAboutSelectedPointOnlyCancelsItsOwnSpringTorque) {
  RobotModel model;
  ASSERT_TRUE(model.init(R"(
    <robot name="hinge">
      <link name="base"/><link name="flange"/>
      <joint name="tilt" type="revolute">
        <parent link="base"/><child link="flange"/><axis xyz="0 1 0"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/>
      </joint>
    </robot>)", "flange", {"tilt"}));
  control::ControllerState state(1);
  state.q.setZero();
  state.dq.setZero();
  ASSERT_TRUE(model.update(state.q));
  ASSERT_TRUE(model.getPose(state.position, state.orientation));
  CartesianImpedanceImpl controller(1);
  controller.setRobotModel(&model);
  control::ControlCommand command(1);
  command.stiffness.topLeftCorner<3, 3>() = 1000.0 * Eigen::Matrix3d::Identity();
  // Compare two flange poses related by a tilt around the virtual point.
  constexpr double angle = 0.1;
  command.orientation = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY());
  const Eigen::Vector3d tip(0., 0., 0.1714);
  command.position = tip - command.orientation * tip;
  Eigen::VectorXd torque(1);
  ComplianceFrame pivot;
  pivot.enabled = true;
  for (double z : {0.1364, 0.1714, 0.1364}) {
    pivot.T_ES.translation().z() = z;
    controller.configureComplianceFrame(pivot);
    ASSERT_TRUE(controller.step(command, state, torque, 0.001));
    EXPECT_NEAR(torque[0], 1000.0 * z * (z - tip.z()) * std::sin(angle), 1e-10);
  }
}
}  // namespace compliant_controllers
