#include <compliant_controllers/generic_controller_wrapper.hpp>
#include "controller_state_conversion.hpp"
#include <urdf/model.h>
#include <compliant_controllers/resolve_compliance_frame.hpp>

namespace compliant_controllers {
void GenericControllerWrapper::setImplementationParameter(
    const std::string& name, const control::AbstractController::ParameterValue& value) {
  impl_->setParameter(name,value);
  implementation_parameters_.push_back(std::visit([&](const auto& v) {
    return rclcpp::Parameter(name,v).to_parameter_msg();
  },value));
}
void GenericControllerWrapper::configureStateService() {
  std::lock_guard<std::mutex> metadata_lock(state_service_metadata_mutex_);
  input_snapshot_.initialize(static_cast<std::size_t>(num_joints_));
  urdf::Model model;
  snapshot_reference_frame_.clear();
  if (model.initString(robot_description_loader_.urdfXml()) && model.getRoot())
    snapshot_reference_frame_=model.getRoot()->name;
  snapshot_control_frame_=robot_model_.endEffectorFrame();
  snapshot_compliance_frame_.clear();
  if (get_node()->has_parameter("compliance_frame"))
    snapshot_compliance_frame_=get_node()->get_parameter("compliance_frame").as_string();
  const auto compliance=resolveComplianceFrame(robot_description_loader_.urdfXml(),
                                                snapshot_control_frame_, snapshot_compliance_frame_);
  snapshot_compliance_enabled_=compliance.enabled;
  snapshot_control_to_compliance_=compliance.T_ES;
  snapshot_implementation_=name_fn_ ? name_fn_() : "";
  snapshot_implementation_library_=impl_library_;
  snapshot_joint_names_=joint_names_;
  snapshot_implementation_parameters_=implementation_parameters_;
  snapshot_robot_description_=robot_description_loader_.urdfXml();
  state_service_=get_node()->create_service<compliant_controllers_msgs::srv::GetControllerState>(
      "~/get_controller_state",
      [this](const std::shared_ptr<compliant_controllers_msgs::srv::GetControllerState::Request> request,
             std::shared_ptr<compliant_controllers_msgs::srv::GetControllerState::Response> response) {
        getControllerState(request,response);
      });
}
void GenericControllerWrapper::captureImplementationInput(
    const control::ControlCommand& command, const rclcpp::Time& time,
    const rclcpp::Duration& period, const CommandPivot& pivot) {
  input_snapshot_.tryPublish(command,state_buffer_,time.nanoseconds(),
                            static_cast<int>(time.get_clock_type()),period.seconds(),pivot);
}
void GenericControllerWrapper::getControllerState(
    const std::shared_ptr<compliant_controllers_msgs::srv::GetControllerState::Request> request,
    std::shared_ptr<compliant_controllers_msgs::srv::GetControllerState::Response> response) {
  std::lock_guard<std::mutex> metadata_lock(state_service_metadata_mutex_);
  const auto lifecycle=get_node()->get_current_state();
  response->lifecycle_state_id=lifecycle.id();
  response->lifecycle_state_label=lifecycle.label();
  response->implementation=snapshot_implementation_;
  response->implementation_library=snapshot_implementation_library_;
  response->implementation_parameters=snapshot_implementation_parameters_;
  response->reference_frame=snapshot_reference_frame_;
  response->control_frame=snapshot_control_frame_;
  ControllerInputSnapshot sample(snapshot_joint_names_.size());
  response->available=input_snapshot_.copy(sample);
  const bool override_pivot = response->available && sample.pivot.frame.enabled;
  response->compliance_frame = override_pivot ? sample.pivot.name.data() : snapshot_compliance_frame_;
  response->compliance_frame_enabled = override_pivot || snapshot_compliance_enabled_;
  const auto& transform = override_pivot ? sample.pivot.frame.T_ES : snapshot_control_to_compliance_;
  const auto translation = transform.translation();
  const Eigen::Quaterniond rotation(transform.linear());
  response->control_to_compliance.translation.x=translation.x();
  response->control_to_compliance.translation.y=translation.y();
  response->control_to_compliance.translation.z=translation.z();
  response->control_to_compliance.rotation.x=rotation.x();
  response->control_to_compliance.rotation.y=rotation.y();
  response->control_to_compliance.rotation.z=rotation.z();
  response->control_to_compliance.rotation.w=rotation.w();
  response->joint_state.name=snapshot_joint_names_;
  if (request->include_robot_description) response->robot_description=snapshot_robot_description_;
  if (!response->available) {
    response->message="No implementation input captured since configure/activation.";
    return;
  }
  response->message="Last coherent captured step input; read-only, not an execution acknowledgement. Check sample age and lifecycle state.";
  response->sample_stamp=rclcpp::Time(sample.stamp_ns,static_cast<rcl_clock_type_t>(sample.clock_type));
  response->sample_clock_type=static_cast<std::uint8_t>(sample.clock_type);
  response->sequence=sample.sequence;
  response->step_period=sample.period;
  const auto now=get_node()->get_clock()->now();
  response->age_valid=static_cast<int>(now.get_clock_type())==sample.clock_type;
  if (response->age_valid) response->sample_age=(now.nanoseconds()-sample.stamp_ns)*1e-9;
  fillControllerInputs(sample, *response);
}
}  // namespace compliant_controllers
