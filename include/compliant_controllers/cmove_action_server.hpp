#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <control/ControlCommand.hpp>

namespace compliant_controllers {

class CMoveActionServer {
public:
  CMoveActionServer();
  ~CMoveActionServer();

  void configure(const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
                 const std::string& urdf_xml, const std::string& control_frame,
                 const std::vector<std::string>& joints, bool joint_space,
                 double max_position_error = 0.08, double max_orientation_error = 0.35);
  void activate();
  void deactivate();
  bool acceptsTopicCommands();
  void releaseHold();
  bool update(const control::ControllerState& state, bool pose_valid, double period);
  void apply(control::ControlCommand& command) const;

private:
  struct Impl;
  std::shared_ptr<Impl> impl_;
};

}  // namespace compliant_controllers
