#include <compliant_controllers/generic_cartesian_controller_wrapper.hpp>
#include <compliant_controllers/cartesian_impedance_impl.hpp>
#include <compliant_controllers/resolve_compliance_frame.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <sstream>
#include <vector>

#include <pluginlib/class_list_macros.hpp>

#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int32.hpp>
#include <control/ControlCommand.hpp>
#include <control/ControlStates.hpp>

namespace compliant_controllers {

namespace {

bool validStepInput(const control::ControlCommand& command,
                    const control::ControllerState& current_state,
                    int num_joints) {
  return current_state.q.size() == num_joints && current_state.dq.size() == num_joints &&
         current_state.q.allFinite() && current_state.dq.allFinite() &&
         command.position.allFinite() && command.velocity.allFinite() &&
         command.wrench.allFinite() && command.stiffness.allFinite() &&
         command.damping.allFinite();
}

}  // namespace

CallbackReturn GenericCartesianControllerWrapper::on_init() {

  logger_ = get_node()->get_logger();
  configureLogging("GenericCartesianControllerWrapper");
  auto_declare<std::string>("control_frame", "");
  auto_declare<std::string>("compliance_frame", "");
  auto_declare<bool>("gravity_compensation_enabled", false);
  auto_declare<bool>("payload_compensation_enabled", false);
  auto_declare<double>("payload_compensation_alpha", 0.01);
  auto_declare<bool>("dithering_enabled", false);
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
  auto_declare<std::string>("log_file", "");
  auto_declare<std::string>("plugin_params_file", "");
  auto_declare<bool>("max_step_guard_enabled", max_step_guard_enabled_);
  auto_declare<double>("max_position_command_step_m", max_position_command_step_m_);
  auto_declare<double>("max_orientation_command_step_rad", max_orientation_command_step_rad_);

  return CallbackReturn::SUCCESS;
}

CallbackReturn GenericCartesianControllerWrapper::on_configure(const rclcpp_lifecycle::State & /*previous_state*/) {

  std::lock_guard<std::mutex> service_lock(service_mutex_);
  payload_configured_ = false;
  controller_active_ = false;
  payload_apply_on_activation_ = false;
  payload_activation_target_ = PayloadProperties{};
  payload_target_base_ = PayloadProperties{};
  payload_service_.reset();
  impedance_ = nullptr;
  compliance_service_.reset();
  static_tf_subscription_.reset();
  static_tf_.reset();
  payload_compensation_.reset();
  rt_payload_buffer_.writeFromNonRT(PayloadProperties{});
  get_node()->get_parameter("payload_compensation_enabled", payload_compensation_enabled_);
  get_node()->get_parameter("payload_compensation_alpha", payload_compensation_alpha_);
  if (!std::isfinite(payload_compensation_alpha_) || payload_compensation_alpha_ <= 0 ||
      payload_compensation_alpha_ > 1) {
    RCLCPP_ERROR(logger_, "payload_compensation_alpha must be finite and in (0, 1]");
    return CallbackReturn::ERROR;
  }
  // Cartesian command subscription (non RT -> pushes into realtime buffer)
  const auto command_qos = rclcpp::QoS(rclcpp::KeepLast(1));

  cartesian_command_sub_ = get_node()->create_subscription<compliant_controllers_msgs::msg::CartesianCommand>(
    "cartesian_command", command_qos,
    std::bind( &GenericCartesianControllerWrapper::cartesian_command_callback, this, std::placeholders::_1));

  position_stiffness_sub_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
    "stiffness_pos", command_qos,
    std::bind(&GenericCartesianControllerWrapper::position_stiffness_callback,
              this, std::placeholders::_1));
  orientation_stiffness_sub_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
    "stiffness_ori", command_qos,
    std::bind(&GenericCartesianControllerWrapper::orientation_stiffness_callback,
              this, std::placeholders::_1));

  // Check if explicit joint names are provided
  joint_names_ = get_node()->get_parameter("joints").as_string_array();
  if (joint_names_.empty()) {
    RCLCPP_ERROR(logger_, "'joints' parameter must not be empty. Define the controlled joint names in the controller YAML.");
    return CallbackReturn::ERROR;
  }
  num_joints_ = static_cast<int>(joint_names_.size());
  RCLCPP_INFO(logger_, "Using %zu configured joints", joint_names_.size());
  dither_jacobian_.resize(6, num_joints_);
  dither_torque_.setZero(num_joints_);

  get_node()->get_parameter("arm_id", arm_id_);
  get_node()->get_parameter("init_k_pos", init_k_pos_);
  get_node()->get_parameter("init_k_ori", init_k_ori_);
  get_node()->get_parameter("gravity_compensation_enabled", robot_gravity_compensation_enabled_);
  get_node()->get_parameter("dithering_enabled", dithering_enabled_);
  get_node()->get_parameter("max_step_guard_enabled", max_step_guard_enabled_);
  get_node()->get_parameter("max_position_command_step_m", max_position_command_step_m_);
  get_node()->get_parameter("max_orientation_command_step_rad", max_orientation_command_step_rad_);

  if (!friction_compensation_.configure(get_node(), num_joints_, true)) {
    RCLCPP_ERROR(logger_, "Failed to configure friction compensation.");
    return CallbackReturn::ERROR;
  }

  diagnostic_logger_.configure(get_node(), num_joints_);

  impl_library_ = get_node()->get_parameter("impl_library").as_string();

  std::string control_frame_hint = get_node()->get_parameter("control_frame").as_string();
  if (!robot_description_loader_.load(get_node())) {
    return CallbackReturn::ERROR;
  }

  urdf::Model urdf_model;
  if (!urdf_model.initString(robot_description_loader_.urdfXml()) || !urdf_model.getRoot()) {
    RCLCPP_ERROR(logger_, "Cannot determine robot-base frame from URDF");
    return CallbackReturn::ERROR;
  }
  if (control_frame_hint.empty() ||
      (!urdf_model.getLink(control_frame_hint) && !urdf_model.getJoint(control_frame_hint))) {
    RCLCPP_ERROR(logger_, "control_frame must name a robot control frame in the URDF "
                         "(for example fr3_link8 for Franka FR3).");
    return CallbackReturn::ERROR;
  }
  robot_base_frame_ = urdf_model.getRoot()->name;
  command_tf_listener_.reset();
  command_tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_node()->get_clock());
  command_tf_listener_ = std::make_unique<tf2_ros::TransformListener>(
      *command_tf_buffer_, get_node(), true);
  RCLCPP_INFO(logger_, "Cartesian command coordinates will be transformed into robot base '%s'",
              robot_base_frame_.c_str());

  // Initialize robot model owned by wrapper
  if(!robot_model_.init(robot_description_loader_.urdfXml(), control_frame_hint, joint_names_)) {
    RCLCPP_ERROR(logger_, "Failed to initialize RobotModel with provided URDF");
    return CallbackReturn::ERROR;
  }
  target_frame_transforms_.clear();
  robot_frames_.clear();
  std::vector<urdf::LinkSharedPtr> links;
  urdf_model.getLinks(links);
  for (const auto& link : links) {
    robot_frames_.insert(link->name);
    if (link->parent_joint) robot_frames_.insert(link->parent_joint->name);
    try {
      const auto rigid = resolveComplianceFrame(robot_description_loader_.urdfXml(),
                                                robot_model_.endEffectorFrame(), link->name);
      target_frame_transforms_.emplace(link->name, rigid.T_ES);
      if (link->parent_joint) {
        target_frame_transforms_.emplace(link->parent_joint->name, rigid.T_ES);
      }
    } catch (const std::invalid_argument&) {
    }
  }
  target_frame_transforms_[robot_model_.endEffectorFrame()] = Eigen::Isometry3d::Identity();

  if (!joint_limit_repulsion_.configure(
        get_node(), robot_description_loader_.urdfXml(), joint_names_)) {
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "Robot model initialized: modeled_frame='%s', controlled_dofs=%d",
              robot_model_.endEffectorFrame().c_str(),
              robot_model_.dofs());

  // Instantiate implementation only; defer initialize() until activation
  std::string load_err;
  if(!instantiateImplementation(load_err)) {
    RCLCPP_ERROR(logger_, "Failed to instantiate implementation: %s", load_err.c_str());
    return CallbackReturn::ERROR;
  }
  const auto compliance_frame = get_node()->get_parameter("compliance_frame").as_string();
  try {
    const auto frame = resolveComplianceFrame(robot_description_loader_.urdfXml(),
                                              robot_model_.endEffectorFrame(), compliance_frame);
    auto* impedance = dynamic_cast<CartesianImpedanceImpl*>(impl_);
    if (frame.enabled && !impedance) {
      throw std::invalid_argument("compliance_frame requires CartesianImpedanceImpl");
    }
    configured_compliance_ = frame;
    if (impedance) impedance->configureComplianceFrame(frame);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(logger_, "Failed to configure compliance_frame '%s': %s",
                 compliance_frame.c_str(), e.what());
    destroyImplementation();
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "control_frame='%s', compliance_frame='%s' (%s)",
              robot_model_.endEffectorFrame().c_str(), compliance_frame.c_str(),
              compliance_frame.empty() ? "legacy base-axis gains" : "rigid remote compliance point and axes");
  if (impl_) {
    impl_->setRobotModel(static_cast<void*>(&robot_model_));
    std::string plugin_params_file;
    std::string log_file;
    get_node()->get_parameter("plugin_params_file", plugin_params_file);
    get_node()->get_parameter("log_file", log_file);
    if (!plugin_params_file.empty()) {
      setImplementationParameter("plugin_params_file", plugin_params_file);
    }
    if (!log_file.empty()) {
      setImplementationParameter("log_file", log_file);
    }
  }
  RCLCPP_INFO(logger_, "Instantiated control implementation library (initialization deferred): %s", impl_library_.c_str());
  if (payload_compensation_enabled_ && !dynamic_cast<CartesianImpedanceImpl*>(impl_)) {
    RCLCPP_ERROR(logger_, "Payload compensation requires CartesianImpedanceImpl");
    destroyImplementation();
    return CallbackReturn::ERROR;
  }
  payload_jacobian_.setZero(6, num_joints_);
  payload_torque_.setZero(num_joints_);
  payload_configured_ = true;
  impedance_ = dynamic_cast<CartesianImpedanceImpl*>(impl_);
  if (impedance_) {
    configureComplianceService();
    payload_service_ = get_node()->create_service<compliant_controllers_msgs::srv::SetPayload>(
      "~/set_payload", std::bind(&GenericCartesianControllerWrapper::setPayload, this,
                                std::placeholders::_1, std::placeholders::_2));
  }
  cmove_.configure(get_node(), robot_description_loader_.urdfXml(),
                   robot_model_.endEffectorFrame(), joint_names_, false,
                   max_step_guard_enabled_ ? std::min(max_position_command_step_m_, 0.08) : 0.08,
                   max_step_guard_enabled_ ? std::min(max_orientation_command_step_rad_, 0.35) : 0.35);
  cmove_command_ = control::ControlCommand(num_joints_);
  configureStateService();
  logConfigurationSummary();

  return CallbackReturn::SUCCESS;
}

void GenericCartesianControllerWrapper::logConfigurationSummary() {

  RCLCPP_INFO(logger_,
              "Wrapper configured: arm_id='%s', joints=%d, control_frame='%s', urdf='%s', impl='%s'",
              arm_id_.c_str(), num_joints_,
              robot_model_.endEffectorFrame().c_str(),
              robot_description_loader_.sourceDescription().c_str(),
              name_fn_ ? name_fn_() : "<unknown>");
  RCLCPP_INFO(logger_,
              "Compensation configured: gravity=%s, friction=%s (scale=%.3f), dithering=%s",
              robot_gravity_compensation_enabled_ ? "enabled" : "disabled",
              friction_compensation_.enabled() ? friction_compensation_.modelName().c_str() : "disabled",
              friction_compensation_.scale(),
              dithering_enabled_ ? "enabled" : "disabled");
  RCLCPP_INFO(logger_,
              "Error-biased dither: %s, world-y rotation, frequency=%.1fHz, amplitude=%.3fNm, alpha=%.1f, beta=%.2f",
              dithering_enabled_ ? "enabled" : "disabled",
              CartesianErrorBiasedDither::kFrequencyHz,
              CartesianErrorBiasedDither::kBaseAmplitudeNm,
              CartesianErrorBiasedDither::kAlpha,
              CartesianErrorBiasedDither::kBeta);
  if (diagnostic_logger_.enabled()) {
    RCLCPP_INFO(logger_,
                "Diagnostic logging: enabled file='%s', log_filter_tag=%d",
                diagnostic_logger_.outputPath().c_str(),
                diagnostic_logger_.logFilterTag());
  }
}

void GenericCartesianControllerWrapper::logActivationSummary() {
  RCLCPP_INFO(logger_,
              "Wrapper activated: impl='%s', command_interfaces=%zu, state_interfaces=%zu, initial_step=ok",
              name_fn_ ? name_fn_() : "<unknown>",
              command_interfaces_.size(),
              state_interfaces_.size());
  RCLCPP_INFO_STREAM(logger_,
                     "Initial state: q=[" << state_buffer_.q.transpose()
                     << "], tau_measured=[" << state_buffer_.tau.transpose()
                     << "], ee_position=[" << state_buffer_.position.transpose()
                     << "]");
  RCLCPP_DEBUG_STREAM(logger_,
                      "Initial command: stiffness_diag=["
                      << init_k_pos_ << ", " << init_k_pos_ << ", " << init_k_pos_
                      << ", " << init_k_ori_ << ", " << init_k_ori_ << ", " << init_k_ori_
                      << "], q_ns_des=[" << state_buffer_.q.transpose() << "]");
}

CallbackReturn GenericCartesianControllerWrapper::on_activate(const rclcpp_lifecycle::State & /*previous_state*/) {
  input_snapshot_.invalidate();
  std::lock_guard<std::mutex> service_lock(service_mutex_);
  controller_active_ = false;
  state_buffer_ = control::ControllerState(num_joints_);
  readControllerState(state_buffer_);
  const bool activation_model_ok = robot_model_.update(state_buffer_.q);
  const bool pose_ok = robot_model_.getPose(state_buffer_.position, state_buffer_.orientation);
  if (!pose_ok) {
    RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                         "RobotModel pose update failed; keeping previous EE state.");
  }
  payload_compensation_.reset();
  if (payload_apply_on_activation_) payload_compensation_.setApplied(payload_activation_target_);
  active_since_ = get_node()->get_clock()->now();
  error_biased_dither_.reset();
  diagnostic_logger_.start();

  if (impedance_) {
    impedance_->configureComplianceFrame(configured_compliance_);
  }
  CartesianInput init_cmd(static_cast<size_t>(num_joints_));
  init_cmd.position = state_buffer_.position;
  init_cmd.orientation = state_buffer_.orientation;
  init_cmd.velocity.setZero();
  init_cmd.wrench.setZero();
  init_cmd.stiffness.setZero();
  init_cmd.damping.setZero();
  init_cmd.stiffness.topLeftCorner(3, 3) = init_k_pos_ * Eigen::Matrix3d::Identity();
  init_cmd.stiffness.bottomRightCorner(3, 3) = init_k_ori_ * Eigen::Matrix3d::Identity();
  init_cmd.damping.topLeftCorner(3, 3) = 2.0 * sqrt(init_k_pos_) * Eigen::Matrix3d::Identity();
  init_cmd.damping.bottomRightCorner(3, 3) = 2.0 * sqrt(init_k_ori_) * Eigen::Matrix3d::Identity();
  init_cmd.q_ns_des = state_buffer_.q;
  init_cmd.k_ns = 5.0 * Eigen::VectorXd::Ones(num_joints_);
  init_cmd.d_ns = 2.0 * std::sqrt(5.0) * Eigen::VectorXd::Ones(num_joints_);
  rt_cartesian_cmd_buffer_.writeFromNonRT(init_cmd);
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    last_command_ = init_cmd;
    have_last_command_ = true;
  }

  tau_out_.setZero(num_joints_);
  constexpr double controller_period = 0.001;
  if (!validStepInput(init_cmd, state_buffer_, num_joints_)) {
    RCLCPP_ERROR(logger_, "Invalid state/command input (size or non-finite); refusing activation.");
    writeZeroTorques();
    diagnostic_logger_.stop();
    return CallbackReturn::ERROR;
  }
  const bool init_step_ok = impl_ && impl_->step(init_cmd, state_buffer_, tau_out_, controller_period);
  if (!init_step_ok) {
    RCLCPP_ERROR(logger_,
                 "Controller impl '%s' failed during activation step(); refusing activation.",
                 name_fn_ ? name_fn_() : "<unknown>");
    writeZeroTorques();
    diagnostic_logger_.stop();
    return CallbackReturn::ERROR;
  }

  if (payload_compensation_enabled_ && payload_apply_on_activation_) {
    // Preload payload torque before the first write.
    bool compensation_ok = activation_model_ok;
    if (robot_gravity_compensation_enabled_) {
      Eigen::VectorXd gravity = Eigen::VectorXd::Zero(num_joints_);
      compensation_ok = compensation_ok && robot_model_.getGravity(gravity) && gravity.allFinite();
      if (compensation_ok) tau_out_ += gravity;
    }
    compensation_ok = compensation_ok && addPayloadCompensation(pose_ok);
    if (!compensation_ok) {
      RCLCPP_ERROR(logger_, "Cannot initialize full payload compensation; refusing activation.");
      writeZeroTorques();
      diagnostic_logger_.stop();
      return CallbackReturn::ERROR;
    }
    sanitizeTorqueOutput();
    writeTorqueOutput();
  }
  controller_active_ = true;
  cmove_.activate();
  logActivationSummary();
  RCLCPP_DEBUG_STREAM(logger_, "Initial q: " << state_buffer_.q.transpose() << " | tau: " << state_buffer_.tau.transpose() << " | ee: [" << state_buffer_.position.transpose() << "]");
  
  return CallbackReturn::SUCCESS;
}

CallbackReturn GenericCartesianControllerWrapper::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) {
  cmove_.deactivate();
  std::lock_guard<std::mutex> service_lock(service_mutex_);
  diagnostic_logger_.stop();
  for (auto & ci : command_interfaces_) { ci.set_value(0.0); }
  controller_active_ = false;
  return CallbackReturn::SUCCESS;
}

void GenericCartesianControllerWrapper::cartesian_command_callback(const compliant_controllers_msgs::msg::CartesianCommand::SharedPtr msg) {
  if (!cmove_.acceptsTopicCommands()) return;

  const bool has_stamp = (msg->header.stamp.sec != 0) || (msg->header.stamp.nanosec != 0);
  if (!has_stamp) {
    RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 2000,
                         "Dropping CartesianCommand with invalid (zero) header timestamp.");
    return;
  }

  const rclcpp::Time msg_stamp(msg->header.stamp, RCL_ROS_TIME);
  const rclcpp::Time now = get_node()->get_clock()->now();
  if (msg_stamp < active_since_) {
    RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 2000,
                         "Dropping CartesianCommand stamped before controller activation (%.3fs before activation).",
                         (active_since_ - msg_stamp).seconds());
    return;
  }
  if (msg_stamp < now - rclcpp::Duration::from_seconds(0.5)) {
    RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 2000,
                         "Dropping stale CartesianCommand (%.3fs old).",
                         (now - msg_stamp).seconds());
    return;
  }

  auto source_frame = msg->header.frame_id;
  while (!source_frame.empty() && source_frame.front() == '/') source_frame.erase(0, 1);
  if (source_frame.empty()) {
    RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 2000,
                         "Dropping CartesianCommand with empty coordinate frame_id.");
    return;
  }
  auto target_frame = msg->target_frame;
  while (!target_frame.empty() && target_frame.front() == '/') target_frame.erase(0, 1);
  if (target_frame.empty()) {
    RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 2000,
                         "Dropping CartesianCommand with empty target_frame.");
    return;
  }
  // Resolve the controller-local alias and publish the new reference under
  // the same non-RT lock as the service, so neither can undo the other.
  std::lock_guard<std::mutex> lock(command_mutex_);
  Eigen::Isometry3d T_EC = Eigen::Isometry3d::Identity();
  const auto controlled = target_frame_transforms_.find(target_frame);
  if (target_frame == kVirtualPivot) {
    if (!last_command_.pivot.frame.enabled || target_frame != last_command_.pivot.name.data()) {
      RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 2000, "No virtual pivot selected.");
      return;
    }
    T_EC = last_command_.pivot.frame.T_ES;
  } else if (controlled != target_frame_transforms_.end()) {
    T_EC = controlled->second;
  } else {
    try {
      const auto tf = command_tf_buffer_->lookupTransform(
          robot_model_.endEffectorFrame(), target_frame, msg_stamp);
      const auto& t = tf.transform.translation;
      const auto& q = tf.transform.rotation;
      T_EC.translation() << t.x, t.y, t.z;
      T_EC.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 2000,
                           "Dropping CartesianCommand: cannot transform target_frame '%s' "
                           "to control_frame '%s': %s", target_frame.c_str(),
                           robot_model_.endEffectorFrame().c_str(), e.what());
      return;
    }
  }

  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  if (source_frame != robot_base_frame_) {
    try {
      const auto tf = command_tf_buffer_->lookupTransform(robot_base_frame_, source_frame, msg_stamp);
      const auto& t = tf.transform.translation;
      const auto& q = tf.transform.rotation;
      translation << t.x, t.y, t.z;
      R = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 2000,
                           "Dropping CartesianCommand: cannot transform '%s' to '%s': %s",
                           source_frame.c_str(), robot_base_frame_.c_str(), e.what());
      return;
    }
  }

  CartesianInput cmd(static_cast<size_t>(num_joints_));
  cmd.pivot = last_command_.pivot;

  cmd.position = {msg->pose.position.x, msg->pose.position.y, msg->pose.position.z};

  cmd.orientation = Eigen::Quaterniond(msg->pose.orientation.w, msg->pose.orientation.x,
                                       msg->pose.orientation.y, msg->pose.orientation.z).normalized();

  cmd.position = R * cmd.position + translation;
  cmd.orientation = Eigen::Quaterniond(R) * cmd.orientation;

  cmd.orientation = (cmd.orientation * Eigen::Quaterniond(T_EC.linear()).conjugate()).normalized();
  cmd.position -= cmd.orientation * T_EC.translation();

  const double position_step = (cmd.position - state_buffer_.position).norm();
  const double orientation_dot = std::clamp(
      std::abs(cmd.orientation.dot(state_buffer_.orientation.normalized())), 0.0, 1.0);
  const double orientation_step = 2.0 * std::acos(orientation_dot);
  if (!std::isfinite(position_step) ||
      (max_step_guard_enabled_ && position_step > max_position_command_step_m_)) {
    RCLCPP_WARN_THROTTLE(
        logger_, *get_node()->get_clock(), 1000,
        "CartesianCommand translation jump is %.3f mm (limit %.3f mm); "
        "using the current end-effector position.",
        1000.0 * position_step, 1000.0 * max_position_command_step_m_);
    cmd.position = state_buffer_.position;
  }
  if (!std::isfinite(orientation_step) ||
      (max_step_guard_enabled_ &&
       orientation_step > max_orientation_command_step_rad_)) {
    RCLCPP_WARN_THROTTLE(
        logger_, *get_node()->get_clock(), 1000,
        "CartesianCommand orientation jump is %.3f deg (limit %.3f deg); "
        "using the current end-effector orientation.",
        180.0 * orientation_step / std::numbers::pi,
        180.0 * max_orientation_command_step_rad_ / std::numbers::pi);
    cmd.orientation = state_buffer_.orientation;
  }

  if (cmd.orientation.coeffs().dot(state_buffer_.orientation.coeffs()) < 0.0) {
    cmd.orientation.coeffs() *= -1.0;
  }

  cmd.velocity.head(3) << msg->velocity.linear.x, msg->velocity.linear.y, msg->velocity.linear.z;
  cmd.velocity.tail(3) << msg->velocity.angular.x, msg->velocity.angular.y, msg->velocity.angular.z;
  cmd.wrench.head(3) << msg->wrench_ff.force.x, msg->wrench_ff.force.y, msg->wrench_ff.force.z;
  cmd.wrench.tail(3) << msg->wrench_ff.torque.x, msg->wrench_ff.torque.y, msg->wrench_ff.torque.z;

  cmd.stiffness.setZero();
  cmd.damping.setZero();
  // Cartesian Impedance: two 3x3 row-major blocks for position(0:8) and orientation(9:17)
  if (msg->stiffness_pos.size() == 9 && msg->stiffness_ori.size() == 9) {
    Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>> Kp(msg->stiffness_pos.data());
    Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>> Ko(msg->stiffness_ori.data());
    cmd.stiffness.topLeftCorner(3, 3) = Kp;
    cmd.stiffness.bottomRightCorner(3, 3) = Ko;
  }
  if (msg->damping_pos.size() == 9 && msg->damping_ori.size() == 9) {
    Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>> Dp(msg->damping_pos.data());
    Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>> Do(msg->damping_ori.data());
    cmd.damping.topLeftCorner(3, 3) = Dp;
    cmd.damping.bottomRightCorner(3, 3) = Do;
  }

  // Shift twist at the desired pose and wrench at the measured pose.
  cmd.velocity.head<3>() = (R * cmd.velocity.head<3>()).eval();
  cmd.velocity.tail<3>() = (R * cmd.velocity.tail<3>()).eval();
  cmd.wrench.head<3>() = (R * cmd.wrench.head<3>()).eval();
  cmd.wrench.tail<3>() = (R * cmd.wrench.tail<3>()).eval();
  const Eigen::Vector3d desired_lever = cmd.orientation * T_EC.translation();
  const Eigen::Vector3d measured_lever = state_buffer_.orientation * T_EC.translation();
  cmd.velocity.head<3>() -= cmd.velocity.tail<3>().cross(desired_lever);
  cmd.wrench.tail<3>() += measured_lever.cross(cmd.wrench.head<3>());
  if (!configured_compliance_.enabled && !cmd.pivot.frame.enabled) {
    cmd.stiffness.topLeftCorner<3, 3>() =
        (R * cmd.stiffness.topLeftCorner<3, 3>() * R.transpose()).eval();
    cmd.stiffness.bottomRightCorner<3, 3>() =
        (R * cmd.stiffness.bottomRightCorner<3, 3>() * R.transpose()).eval();
    cmd.damping.topLeftCorner<3, 3>() =
        (R * cmd.damping.topLeftCorner<3, 3>() * R.transpose()).eval();
    cmd.damping.bottomRightCorner<3, 3>() =
        (R * cmd.damping.bottomRightCorner<3, 3>() * R.transpose()).eval();
  }

  const auto joint_count = static_cast<size_t>(num_joints_);
  if (msg->nullspace_position.size() == joint_count &&
      msg->nullspace_stiffness.size() == joint_count) {
    cmd.q_ns_des = Eigen::Map<const Eigen::VectorXd>(msg->nullspace_position.data(), num_joints_);
    cmd.k_ns = Eigen::Map<const Eigen::VectorXd>(msg->nullspace_stiffness.data(), num_joints_);
    if (msg->nullspace_damping.size() == joint_count) {
      cmd.d_ns = Eigen::Map<const Eigen::VectorXd>(msg->nullspace_damping.data(), num_joints_);
    }
  }
  if (!msg->torques_ff.empty()) {
    cmd.tau_ff = Eigen::Map<const Eigen::VectorXd>(msg->torques_ff.data(), static_cast<long>(msg->torques_ff.size()));
  }

  // print all cmd fields
  std::ostringstream oss;
  oss << "Received CartesianCommand:\n";
  oss << "  reference_frame: " << source_frame << "\n";
  oss << "  target_frame: " << target_frame << "\n";
  oss << "  converted_to: " << robot_model_.endEffectorFrame()
      << " in " << robot_base_frame_ << " coordinates\n";
  oss << "  position: [" << cmd.position.x() << ", " << cmd.position.y() << ", " << cmd.position.z() << "]\n";
  oss << "  orientation: [" << cmd.orientation.w() << ", " << cmd.orientation.x() << ", " << cmd.orientation.y() << ", " << cmd.orientation.z() << "]\n";
  oss << "  velocity: " << cmd.velocity.transpose() << "\n";
  oss << "  wrench: " << cmd.wrench.transpose() << "\n";
  oss << "  stiffness:\n" << cmd.stiffness << "\n";
  oss << "  damping:\n" << cmd.damping << "\n";
  oss << "  nullspace desired position: " << cmd.q_ns_des.transpose() << "\n";
  oss << "  nullspace stiffness: " << cmd.k_ns.transpose() << "\n";
  oss << "  nullspace damping: " << cmd.d_ns.transpose() << "\n";
  oss << "  torque feedforward: " << cmd.tau_ff.transpose() << "\n";  
  RCLCPP_DEBUG(logger_, "%s", oss.str().c_str());

  last_command_ = cmd;
  have_last_command_ = true;
  rt_cartesian_cmd_buffer_.writeFromNonRT(last_command_);
  cmove_.releaseHold();
}

void GenericCartesianControllerWrapper::position_stiffness_callback(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
  if (msg->data.size() != 9) {
    RCLCPP_ERROR(logger_, "Position stiffness must contain exactly 9 row-major values; got %zu.",
                 msg->data.size());
    return;
  }

  const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> input(msg->data.data());
  if (!input.array().isFinite().all() || !input.isApprox(input.transpose(), 1e-9)) {
    RCLCPP_ERROR(logger_, "Position stiffness must be finite and symmetric.");
    return;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(input);
  if (solver.info() != Eigen::Success || solver.eigenvalues().minCoeff() < -1e-9) {
    RCLCPP_ERROR(logger_, "Position stiffness must be positive semidefinite.");
    return;
  }
  const Eigen::Vector3d damping_eigenvalues =
    2.0 * solver.eigenvalues().cwiseMax(0.0).cwiseSqrt();
  const Eigen::Matrix3d damping =
    solver.eigenvectors() * damping_eigenvalues.asDiagonal() * solver.eigenvectors().transpose();

  std::lock_guard<std::mutex> lock(command_mutex_);
  if (!have_last_command_) {
    RCLCPP_WARN(logger_, "Ignoring stiffness update before the controller reference is initialized.");
    return;
  }
  last_command_.stiffness.topLeftCorner<3, 3>() = input;
  last_command_.damping.topLeftCorner<3, 3>() = damping;
  rt_cartesian_cmd_buffer_.writeFromNonRT(last_command_);
  RCLCPP_INFO_STREAM(logger_, "Position stiffness updated without changing the Cartesian reference:\n"
                     << input);
}

void GenericCartesianControllerWrapper::orientation_stiffness_callback(
    const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
  if (msg->data.size() != 9) {
    RCLCPP_ERROR(logger_, "Orientation stiffness must contain exactly 9 row-major values; got %zu.",
                 msg->data.size());
    return;
  }

  const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> input(msg->data.data());
  if (!input.array().isFinite().all() || !input.isApprox(input.transpose(), 1e-9)) {
    RCLCPP_ERROR(logger_, "Orientation stiffness must be finite and symmetric.");
    return;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(input);
  if (solver.info() != Eigen::Success || solver.eigenvalues().minCoeff() < -1e-9) {
    RCLCPP_ERROR(logger_, "Orientation stiffness must be positive semidefinite.");
    return;
  }
  const Eigen::Vector3d damping_eigenvalues =
    2.0 * solver.eigenvalues().cwiseMax(0.0).cwiseSqrt();
  const Eigen::Matrix3d damping =
    solver.eigenvectors() * damping_eigenvalues.asDiagonal() * solver.eigenvectors().transpose();

  std::lock_guard<std::mutex> lock(command_mutex_);
  if (!have_last_command_) {
    RCLCPP_WARN(logger_, "Ignoring stiffness update before the controller reference is initialized.");
    return;
  }
  last_command_.stiffness.bottomRightCorner<3, 3>() = input;
  last_command_.damping.bottomRightCorner<3, 3>() = damping;
  rt_cartesian_cmd_buffer_.writeFromNonRT(last_command_);
  RCLCPP_INFO_STREAM(logger_, "Orientation stiffness updated without changing the Cartesian reference:\n"
                     << input);
}

controller_interface::return_type GenericCartesianControllerWrapper::update(const rclcpp::Time & time, const rclcpp::Duration & period) {

  readControllerState(state_buffer_);   // updates joint positions, velocities, and torques from hardware interface
  if (!state_buffer_.q.allFinite() || !state_buffer_.dq.allFinite()) {
    RCLCPP_ERROR(logger_,
                 "Invalid state/command input (size or non-finite); writing zero torque and returning ERROR.");
    writeZeroTorques();
    return controller_interface::return_type::ERROR;
  }
  const bool model_ok = robot_model_.update(state_buffer_.q); // passes current joint positions to the robot model
  if (!model_ok) {
    cmove_.update(state_buffer_, false, period.seconds());
    RCLCPP_ERROR_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                          "RobotModel update failed; writing zero torque for this cycle.");
    writeZeroTorques();
    return controller_interface::return_type::OK;
  }

  const bool pose_ok = robot_model_.getPose(state_buffer_.position, state_buffer_.orientation);
  if (!pose_ok) {
    RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                         "RobotModel pose update failed; keeping previous EE state.");
  }
  if (tau_out_.size() != num_joints_) {
    RCLCPP_ERROR(logger_, "Control output size mismatch; writing zero torque and returning ERROR.");
    writeZeroTorques();
    return controller_interface::return_type::ERROR;
  }
  const bool cmove_active = cmove_.update(state_buffer_, pose_ok, period.seconds());
  const auto* input = rt_cartesian_cmd_buffer_.readFromRT();
  const control::ControlCommand* latest_cmd = input;
  if (!latest_cmd || !validStepInput(*latest_cmd, state_buffer_, num_joints_)) {
    RCLCPP_ERROR(logger_, "Invalid Cartesian command; writing zero torque.");
    writeZeroTorques();
    return controller_interface::return_type::ERROR;
  }
  if (cmove_active) {
    cmove_command_.stiffness = latest_cmd->stiffness;
    cmove_command_.damping = latest_cmd->damping;
    cmove_command_.q_ns_des = latest_cmd->q_ns_des;
    cmove_command_.k_ns = latest_cmd->k_ns;
    cmove_command_.d_ns = latest_cmd->d_ns;
    cmove_.apply(cmove_command_);
    latest_cmd = &cmove_command_;
  }
  // Only the update thread changes the active implementation's spring point.
  if (impedance_) {
    const auto& frame = input->pivot.frame.enabled ? input->pivot.frame : configured_compliance_;
    impedance_->configureComplianceFrame(frame);
  }
  captureImplementationInput(*latest_cmd, time, period, input->pivot);
  const bool step_ok = impl_ && impl_->step(*latest_cmd, state_buffer_, tau_out_, period.seconds());
  if (!step_ok) {
    RCLCPP_ERROR(logger_,
                 "Controller impl '%s' reported step() failure; writing zero torque and returning ERROR.",
                 name_fn_ ? name_fn_() : "<unknown>");
    writeZeroTorques();
    return controller_interface::return_type::ERROR;
  }

  Eigen::VectorXd gravity;
  bool gravity_ok = false;
  if (robot_gravity_compensation_enabled_ || diagnostic_logger_.enabled()) {
    gravity.setZero(num_joints_);
    gravity_ok = robot_model_.getGravity(gravity);
    if (robot_gravity_compensation_enabled_ && !gravity_ok) {
      RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                           "Gravity compensation skipped because the robot model could not provide gravity torques.");
    } else if (robot_gravity_compensation_enabled_ && !gravity.array().isFinite().all()) {
      RCLCPP_WARN_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                           "Gravity compensation skipped because the robot model returned non-finite torques.");
      gravity_ok = false;
    }
    if (robot_gravity_compensation_enabled_ && gravity_ok) {
      tau_out_ += gravity;
    }
  }
  if (!addPayloadCompensation(pose_ok)) {
    RCLCPP_ERROR_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                         "Invalid payload compensation; writing zero torque.");
    writeZeroTorques();
    return controller_interface::return_type::OK;
  }
  addFrictionCompensation(period.seconds());
  addErrorBiasedDither(*latest_cmd, period.seconds());
  if (!joint_limit_repulsion_.addTorque(state_buffer_.q, state_buffer_.dq, tau_out_)) {
    RCLCPP_ERROR_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                          "Joint limit repulsion produced invalid torque; writing zero torque.");
    writeZeroTorques();
    return controller_interface::return_type::OK;
  }
  sanitizeTorqueOutput();
  if (diagnostic_logger_.enabled()) {
    Eigen::VectorXd coriolis = Eigen::VectorXd::Zero(num_joints_);
    Eigen::MatrixXd inertia = Eigen::MatrixXd::Zero(num_joints_, num_joints_);
    robot_model_.getCoriolis(state_buffer_.dq, coriolis);
    robot_model_.getMassMatrix(inertia);
    diagnostic_logger_.record(get_node()->get_clock()->now().seconds(),
                              state_buffer_.q,
                              state_buffer_.dq,
                              state_buffer_.tau,
                              tau_out_,
                              gravity,
                              coriolis,
                              inertia);
  }
  
  writeTorqueOutput();
  
  return controller_interface::return_type::OK;
}

void GenericCartesianControllerWrapper::addFrictionCompensation(double dt) {
  if (!friction_compensation_.add(state_buffer_.q, state_buffer_.dq, dt, tau_out_)) {
    RCLCPP_ERROR_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                          "Friction compensation failed; disabling compensation.");
  }
}

void GenericCartesianControllerWrapper::addErrorBiasedDither(
    const control::ControlCommand& command, double dt) {
  if (!dithering_enabled_) {
    return;
  }

  if (!error_biased_dither_.compute(command, state_buffer_, dt, dither_wrench_)) {
    RCLCPP_ERROR_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                          "Error-biased Cartesian dither computation failed; skipping this cycle.");
    return;
  }
  if (!robot_model_.getJacobian(dither_jacobian_) ||
      !dither_jacobian_.array().isFinite().all()) {
    RCLCPP_ERROR_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                          "Error-biased Cartesian dither could not obtain a finite Jacobian.");
    return;
  }

  dither_torque_.noalias() = dither_jacobian_.transpose() * dither_wrench_;
  if (!dither_torque_.array().isFinite().all()) {
    RCLCPP_ERROR_THROTTLE(logger_, *get_node()->get_clock(), 1000,
                          "Error-biased Cartesian dither produced non-finite joint torque.");
    return;
  }
  tau_out_ += dither_torque_;
}


} // namespace compliant_controllers

PLUGINLIB_EXPORT_CLASS(compliant_controllers::GenericCartesianControllerWrapper, controller_interface::ControllerInterface)
