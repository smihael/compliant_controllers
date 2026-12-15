#include <compliant_controllers/generic_joint_controller_wrapper.hpp>

#include <algorithm>
#include <cmath>
#include <sstream>

#include <pluginlib/class_list_macros.hpp>

namespace compliant_controllers {

namespace {
bool validStepInput(const control::ControlCommand& command,
                    const control::ControllerState& current_state,
                    const Eigen::VectorXd& control_output,
                    int num_joints) {
  return control_output.size() == num_joints &&
         current_state.q.size() == num_joints &&
         current_state.dq.size() == num_joints &&
         command.joint_position.size() == num_joints &&
         command.joint_velocity.size() == num_joints &&
         command.joint_stiffness.size() == num_joints &&
         command.joint_damping.size() == num_joints &&
         command.joint_torque_ff.size() == num_joints &&
         current_state.q.allFinite() &&
         current_state.dq.allFinite() &&
         command.joint_position.allFinite() &&
         command.joint_velocity.allFinite() &&
         command.joint_stiffness.allFinite() &&
         command.joint_damping.allFinite() &&
         command.joint_torque_ff.allFinite();
}

Eigen::VectorXd vector_or_constant(const rclcpp_lifecycle::LifecycleNode& node,
                                  const std::string& name, int size) {
  rclcpp::Parameter parameter;
  if (!node.get_parameter(name, parameter)) {
    return Eigen::VectorXd::Zero(size);
  }
  if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
    return Eigen::VectorXd::Constant(size, parameter.as_double());
  }
  const auto& values = parameter.as_double_array();
  if (values.size() == static_cast<size_t>(size)) {
    return Eigen::Map<const Eigen::VectorXd>(values.data(), size);
  }
  return Eigen::VectorXd::Constant(size, values.size() == 1 ? values.front() : 0.);
}
}  // namespace

CallbackReturn GenericJointControllerWrapper::on_init() {
  joint_command_sub_ = get_node()->create_subscription<compliant_controllers_msgs::msg::JointCommand>(
    "joint_command", rclcpp::QoS(rclcpp::KeepLast(1)),
    std::bind(&GenericJointControllerWrapper::joint_command_callback, this, std::placeholders::_1));

  logger_ = get_node()->get_logger();
  configureLogging("GenericJointControllerWrapper");
  auto_declare<std::string>("control_frame", "");
  auto_declare<bool>("friction_compensation_enabled", false);
  auto_declare<std::string>("friction_compensation.model", "");
  auto_declare<double>("friction_compensation.scale", 1.0);
  auto_declare<std::vector<double>>("friction_compensation.phi1", {});
  auto_declare<std::vector<double>>("friction_compensation.phi2", {});
  auto_declare<std::vector<double>>("friction_compensation.phi3", {});
  auto_declare<std::vector<double>>("friction_compensation.hyst", {});
  auto_declare<std::vector<double>>("friction_compensation.fvp", {});
  auto_declare<std::vector<double>>("friction_compensation.fcp", {});
  auto_declare<std::vector<double>>("friction_compensation.fvn", {});
  auto_declare<std::vector<double>>("friction_compensation.fcn", {});
  return CallbackReturn::SUCCESS;
}

CallbackReturn GenericJointControllerWrapper::on_configure(const rclcpp_lifecycle::State&) {
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  joint_names_ = get_node()->get_parameter("joints").as_string_array();
  if (joint_names_.empty()) {
    RCLCPP_ERROR(logger_, "'joints' parameter must not be empty. Define the controlled joint names in the controller YAML.");
    return CallbackReturn::ERROR;
  }
  num_joints_ = static_cast<int>(joint_names_.size());

  init_stiffness_ = vector_or_constant(*get_node(), "joint_impedance.initial_stiffness", num_joints_);
  init_damping_ = vector_or_constant(*get_node(), "joint_impedance.initial_damping", num_joints_);
  double filter_alpha{0.99};
  double max_tau_delta{1.0};
  get_node()->get_parameter("joint_impedance.filter_alpha", filter_alpha);
  get_node()->get_parameter("joint_impedance.max_tau_delta", max_tau_delta);
  if (!std::isfinite(filter_alpha) || filter_alpha < 0.0 || filter_alpha > 1.0) {
    RCLCPP_ERROR(logger_, "joint_impedance.filter_alpha must be finite and in [0, 1].");
    return CallbackReturn::ERROR;
  }
  if (!std::isfinite(max_tau_delta) || max_tau_delta <= 0.0) {
    RCLCPP_ERROR(logger_, "joint_impedance.max_tau_delta must be finite and positive.");
    return CallbackReturn::ERROR;
  }

  add_friction_compensation_ = false;
  get_node()->get_parameter("friction_compensation_enabled", add_friction_compensation_);
  if (!friction_compensation_.configure(get_node(), num_joints_, true)) {
    RCLCPP_ERROR(logger_, "Failed to configure friction compensation.");
    return CallbackReturn::ERROR;
  }

  impl_library_ = get_node()->get_parameter("impl_library").as_string();

  std::string control_frame_hint;
  get_node()->get_parameter("control_frame", control_frame_hint);
  if (!robot_description_loader_.load(get_node())) {
    return CallbackReturn::ERROR;
  }
  if (!robot_model_.init(robot_description_loader_.urdfXml(), control_frame_hint, joint_names_)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize RobotModel with provided URDF");
    return CallbackReturn::ERROR;
  }
  if (!joint_limit_repulsion_.configure(
        get_node(), robot_description_loader_.urdfXml(), joint_names_)) {
    return CallbackReturn::ERROR;
  }

  std::string load_err;
  if (!instantiateImplementation(load_err)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to instantiate joint implementation: %s", load_err.c_str());
    return CallbackReturn::ERROR;
  }
  setImplementationParameter("joint_impedance.filter_alpha", filter_alpha);
  setImplementationParameter("joint_impedance.max_tau_delta", max_tau_delta);
  cmove_.configure(get_node(), robot_description_loader_.urdfXml(),
                   robot_model_.endEffectorFrame(), joint_names_, true);
  cmove_command_ = control::ControlCommand(num_joints_);
  configureStateService();
  logConfigurationSummary();
  return CallbackReturn::SUCCESS;
}

CallbackReturn GenericJointControllerWrapper::on_activate(const rclcpp_lifecycle::State&) {
  input_snapshot_.invalidate();
  state_buffer_ = control::ControllerState(num_joints_);
  readControllerState(state_buffer_);
  active_since_ = get_node()->get_clock()->now();
  first_update_logged_ = false;

  control::ControlCommand init_cmd(static_cast<size_t>(num_joints_));
  init_cmd.joint_position = state_buffer_.q;
  init_cmd.joint_velocity.setZero();
  init_cmd.joint_stiffness = init_stiffness_;
  init_cmd.joint_damping = init_damping_;
  init_cmd.joint_torque_ff.setZero();
  rt_joint_cmd_buffer_.writeFromNonRT(init_cmd);

  tau_out_.setZero(num_joints_);
  constexpr double controller_period = 0.001;
  if (!validStepInput(init_cmd, state_buffer_, tau_out_, num_joints_)) {
    RCLCPP_ERROR(logger_, "Invalid state/command input or output size; refusing activation.");
    writeZeroTorques();
    return CallbackReturn::ERROR;
  }
  if (!robot_model_.update(state_buffer_.q)) {
    RCLCPP_ERROR(logger_, "RobotModel update failed; refusing activation.");
    writeZeroTorques();
    return CallbackReturn::ERROR;
  }
  const bool init_step_ok = impl_ && impl_->step(init_cmd, state_buffer_, tau_out_, controller_period);
  if (!init_step_ok) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Joint impl '%s' failed during activation step(); refusing activation.",
                 name_fn_ ? name_fn_() : "<unknown>");
    writeZeroTorques();
    return CallbackReturn::ERROR;
  }
  writeZeroTorques();

  cmove_.activate();
  logActivationSummary();
  return CallbackReturn::SUCCESS;
}

CallbackReturn GenericJointControllerWrapper::on_deactivate(const rclcpp_lifecycle::State&) {
  cmove_.deactivate();
  writeZeroTorques();
  return CallbackReturn::SUCCESS;
}

void GenericJointControllerWrapper::joint_command_callback(
  const compliant_controllers_msgs::msg::JointCommand::SharedPtr msg) {
  if (!cmove_.acceptsTopicCommands()) return;
  const bool has_stamp = (msg->header.stamp.sec != 0) || (msg->header.stamp.nanosec != 0);
  if (!has_stamp) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                         "Dropping JointCommand with invalid zero timestamp.");
    return;
  }
  const rclcpp::Time msg_stamp(msg->header.stamp, RCL_ROS_TIME);
  const auto now = get_node()->get_clock()->now();
  if (msg_stamp < active_since_ || msg_stamp < now - rclcpp::Duration::from_seconds(0.5)) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                         "Dropping stale JointCommand.");
    return;
  }
  const auto expected = static_cast<size_t>(num_joints_);
  if (msg->position.size() != expected || msg->velocity.size() != expected ||
      msg->stiffness.size() != expected || msg->damping.size() != expected) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                         "Dropping JointCommand with invalid dimensions.");
    return;
  }

  control::ControlCommand cmd(static_cast<size_t>(num_joints_));
  cmd.joint_position = Eigen::Map<const Eigen::VectorXd>(msg->position.data(), num_joints_);
  cmd.joint_velocity = Eigen::Map<const Eigen::VectorXd>(msg->velocity.data(), num_joints_);
  cmd.joint_stiffness = Eigen::Map<const Eigen::VectorXd>(msg->stiffness.data(), num_joints_);
  cmd.joint_damping = Eigen::Map<const Eigen::VectorXd>(msg->damping.data(), num_joints_);
  if (msg->torques_ff.size() == expected) {
    cmd.joint_torque_ff = Eigen::Map<const Eigen::VectorXd>(msg->torques_ff.data(), num_joints_);
  } else {
    cmd.joint_torque_ff.setZero();
  }
  rt_joint_cmd_buffer_.writeFromNonRT(cmd);
  cmove_.releaseHold();
}

controller_interface::return_type GenericJointControllerWrapper::update(
  const rclcpp::Time& time, const rclcpp::Duration& period) {
  readControllerState(state_buffer_);
  if (!state_buffer_.q.allFinite() || !state_buffer_.dq.allFinite()) {
    RCLCPP_ERROR(logger_,
                 "Invalid state/command input or output size; writing zero torque and returning ERROR.");
    writeZeroTorques();
    return controller_interface::return_type::ERROR;
  }
  if (!robot_model_.update(state_buffer_.q)) {
    cmove_.update(state_buffer_, false, period.seconds());
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                          "RobotModel update failed; writing zero torque.");
    writeZeroTorques();
    return controller_interface::return_type::OK;
  }
  const bool pose_ok = robot_model_.getPose(state_buffer_.position, state_buffer_.orientation);
  const bool cmove_active = cmove_.update(state_buffer_, pose_ok, period.seconds());
  const auto* latest_cmd = rt_joint_cmd_buffer_.readFromRT();
  if (!latest_cmd || !validStepInput(*latest_cmd, state_buffer_, tau_out_, num_joints_)) {
    RCLCPP_ERROR(logger_, "Invalid joint command; writing zero torque.");
    writeZeroTorques();
    return controller_interface::return_type::ERROR;
  }
  if (cmove_active) {
    cmove_command_.joint_stiffness = latest_cmd->joint_stiffness;
    cmove_command_.joint_damping = latest_cmd->joint_damping;
    cmove_.apply(cmove_command_);
    latest_cmd = &cmove_command_;
  }
  captureImplementationInput(*latest_cmd, time, period);
  if (!(impl_ && impl_->step(*latest_cmd, state_buffer_, tau_out_, period.seconds()))) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Joint impl '%s' reported step() failure.",
                 name_fn_ ? name_fn_() : "<unknown>");
    writeZeroTorques();
    return controller_interface::return_type::ERROR;
  }
  if (add_friction_compensation_) {
    if (!friction_compensation_.add(
          state_buffer_.q, state_buffer_.dq, period.seconds(), tau_out_)) {
      RCLCPP_ERROR(logger_, "Friction compensation failed; writing zero torque.");
      writeZeroTorques();
      return controller_interface::return_type::ERROR;
    }
  }
  if (!joint_limit_repulsion_.addTorque(state_buffer_.q, state_buffer_.dq, tau_out_)) {
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                          "Joint limit repulsion produced invalid torque; writing zero torque.");
    writeZeroTorques();
    return controller_interface::return_type::OK;
  }
  sanitizeTorqueOutput();
  writeTorqueOutput();
  logFirstUpdateSummary();
  return controller_interface::return_type::OK;
}

void GenericJointControllerWrapper::logConfigurationSummary() {
  RCLCPP_INFO(get_node()->get_logger(),
              "Joint wrapper configured: arm_id='%s', joints=%d, urdf='%s', impl='%s'",
              arm_id_.c_str(), num_joints_,
              robot_description_loader_.sourceDescription().c_str(),
              name_fn_ ? name_fn_() : "<unknown>");
}

void GenericJointControllerWrapper::logActivationSummary() {
  RCLCPP_INFO_STREAM(get_node()->get_logger(),
                     "Joint wrapper activated: impl='" << (name_fn_ ? name_fn_() : "<unknown>")
                     << "', q=[" << state_buffer_.q.transpose()
                     << "], stiffness=[" << init_stiffness_.transpose()
                     << "], damping=[" << init_damping_.transpose() << "]");
}

void GenericJointControllerWrapper::logFirstUpdateSummary() {
  if (first_update_logged_) {
    return;
  }
  first_update_logged_ = true;
  RCLCPP_INFO_STREAM(get_node()->get_logger(),
                     "First joint update completed: impl='" << (name_fn_ ? name_fn_() : "<unknown>")
                     << "', tau_out=[" << tau_out_.transpose()
                     << "], q=[" << state_buffer_.q.transpose()
                     << "], dq=[" << state_buffer_.dq.transpose() << "]");
}

}  // namespace compliant_controllers

PLUGINLIB_EXPORT_CLASS(compliant_controllers::GenericJointControllerWrapper,
                       controller_interface::ControllerInterface)
