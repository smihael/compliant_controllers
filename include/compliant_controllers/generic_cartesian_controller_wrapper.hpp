#pragma once

#include <set>
#include <tf2/buffer_core.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <compliant_controllers_msgs/srv/set_compliance_frame.hpp>
#include <compliant_controllers/payload_compensation.hpp>
#include <compliant_controllers_msgs/srv/set_payload.hpp>
#include <array>
#include <mutex>
#include <map>
#include <numbers>
#include <string>
#include <Eigen/Eigen>
#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>

#include <compliant_controllers/generic_controller_wrapper.hpp>
#include <compliant_controllers/cartesian_error_biased_dither.hpp>
#include <compliant_controllers_msgs/msg/cartesian_command.hpp>
#include <control/AbstractController.hpp> // Requires implementations define static constexpr kName


using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace compliant_controllers {

class CartesianImpedanceImpl;

class GenericCartesianControllerWrapper : public GenericControllerWrapper {
public:
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

private:
  bool payload_compensation_enabled_{false};
  double payload_compensation_alpha_{0.01};
  PayloadCompensation payload_compensation_;
  PayloadProperties payload_target_base_;
  realtime_tools::RealtimeBuffer<PayloadProperties> rt_payload_buffer_;
  std::mutex service_mutex_;
  bool payload_configured_{false};
  // Guarded by service_mutex_.
  bool controller_active_{false};
  bool payload_apply_on_activation_{false};
  PayloadProperties payload_activation_target_;
  std::set<std::string> robot_frames_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> payload_jacobian_;
  Eigen::VectorXd payload_torque_;
  rclcpp::Service<compliant_controllers_msgs::srv::SetPayload>::SharedPtr payload_service_;
  void setPayload(const std::shared_ptr<compliant_controllers_msgs::srv::SetPayload::Request> request,
                  std::shared_ptr<compliant_controllers_msgs::srv::SetPayload::Response> response);
  bool addPayloadCompensation(bool pose_ok);

  std::string robot_base_frame_;
  // Cached fixed URDF offsets.
  std::map<std::string, Eigen::Isometry3d> target_frame_transforms_;
  using SetComplianceFrame = compliant_controllers_msgs::srv::SetComplianceFrame;
  static constexpr const char* kVirtualPivot = "__compliance__";
  CartesianImpedanceImpl* impedance_{nullptr};  // Non-owning view of impl_ while configured.
  ComplianceFrame configured_compliance_;
  std::shared_ptr<tf2::BufferCore> static_tf_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr static_tf_subscription_;
  rclcpp::Service<SetComplianceFrame>::SharedPtr compliance_service_;
  void configureComplianceService();
  void setComplianceFrame(const std::shared_ptr<SetComplianceFrame::Request> request,
                          std::shared_ptr<SetComplianceFrame::Response> response);

  std::unique_ptr<tf2_ros::Buffer> command_tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> command_tf_listener_;
  double init_k_pos_{};
  double init_k_ori_{};
  bool max_step_guard_enabled_{true};
  double max_position_command_step_m_{0.01};
  double max_orientation_command_step_rad_{1.0 * std::numbers::pi / 180.0};

  bool robot_gravity_compensation_enabled_{false};
  bool dithering_enabled_{false};
  CartesianErrorBiasedDither error_biased_dither_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> dither_jacobian_;
  Eigen::Matrix<double, 6, 1> dither_wrench_{Eigen::Matrix<double, 6, 1>::Zero()};
  Eigen::VectorXd dither_torque_;

  struct CartesianInput : control::ControlCommand {
    using control::ControlCommand::ControlCommand;
    CommandPivot pivot;
  };
  CartesianInput last_command_;
  bool have_last_command_{false};
  std::mutex command_mutex_;
  size_t debug_tick_{0};
  
  void addFrictionCompensation(double dt);
  void addErrorBiasedDither(const control::ControlCommand& command, double dt);
  void logConfigurationSummary();
  void logActivationSummary();
  void logFirstUpdateSummary();

  // Nullspace desired defaults (kept for initial seed) - dynamically sized
  Eigen::VectorXd q_d_nullspace_;
  Eigen::VectorXd nullspace_stiffness_;
  const double TAU_NULLSPACE_MAX_{5.0};

  realtime_tools::RealtimeBuffer<CartesianInput> rt_cartesian_cmd_buffer_;
  rclcpp::Subscription<compliant_controllers_msgs::msg::CartesianCommand>::SharedPtr cartesian_command_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr position_stiffness_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr orientation_stiffness_sub_;
  void cartesian_command_callback(const compliant_controllers_msgs::msg::CartesianCommand::SharedPtr msg);
  void position_stiffness_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg);
  void orientation_stiffness_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg);

};

} // namespace compliant_controllers
