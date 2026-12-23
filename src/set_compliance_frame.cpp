#include <compliant_controllers/generic_cartesian_controller_wrapper.hpp>
#include <tf2_ros/qos.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace compliant_controllers {
void GenericCartesianControllerWrapper::configureComplianceService() {
  // Keep dynamic /tf out of the spring geometry, including zero-stamped samples.
  static_tf_ = std::make_shared<tf2::BufferCore>();
  static_tf_subscription_ = get_node()->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", tf2_ros::StaticListenerQoS(),
      [buffer = static_tf_](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
        for (const auto& transform : msg->transforms) {
          buffer->setTransform(transform, "tf_static", true);
        }
      });
  compliance_service_ = get_node()->create_service<SetComplianceFrame>(
      "~/set_compliance_frame", std::bind(&GenericCartesianControllerWrapper::setComplianceFrame,
                                          this, std::placeholders::_1, std::placeholders::_2));
}

void GenericCartesianControllerWrapper::setComplianceFrame(
    const std::shared_ptr<SetComplianceFrame::Request> request,
    std::shared_ptr<SetComplianceFrame::Response> response) {
  // Lifecycle transitions also hold this lock. No TF or service work in update().
  std::lock_guard<std::mutex> lifecycle(service_mutex_);
  response->success = false;
  if (!controller_active_ || !cmove_.acceptsTopicCommands()) {
    response->message = "Requires an active Cartesian impedance controller without CMove";
    return;
  }
  CommandPivot pivot;
  try {
    if (!request->reset) {
      const auto& id = request->frame_id;
      if (id.empty() || id.size() >= pivot.name.size() || id.find('\0') != std::string::npos ||
          id == kVirtualPivot) {
        throw std::invalid_argument("Expected a rigid reference frame name (1-255 bytes)");
      }
      const auto& offset = request->offset;
      const auto& t = offset.translation;
      const auto& q = offset.rotation;
      const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
      const Eigen::Vector3d position(t.x, t.y, t.z);
      if (!position.allFinite() || !rotation.coeffs().allFinite() ||
          std::abs(rotation.norm() - 1.0) > 1e-6) {
        throw std::invalid_argument("Expected finite offset and unit quaternion");
      }
      Eigen::Isometry3d parent;
      const auto it = target_frame_transforms_.find(id);
      if (it != target_frame_transforms_.end()) {
        parent = it->second;
      } else {
        if (robot_frames_.count(id)) {
          throw std::invalid_argument("Reference frame is not rigidly attached to control_frame");
        }
        const auto tf = static_tf_->lookupTransform(robot_model_.endEffectorFrame(), id,
                                                     tf2::TimePointZero);
        const auto& p = tf.transform.translation;
        const auto& r = tf.transform.rotation;
        parent.setIdentity();
        parent.translation() << p.x, p.y, p.z;
        parent.linear() = Eigen::Quaterniond(r.w, r.x, r.y, r.z).normalized().toRotationMatrix();
      }
      pivot.frame.enabled = true;
      pivot.frame.T_ES = parent * Eigen::Translation3d(position) * rotation.normalized();
      if (!pivot.frame.T_ES.matrix().allFinite()) {
        throw std::invalid_argument("Invalid resolved compliance transform");
      }
      // The alias is understood by the command callback, not published to TF.
      const std::string name = position.isZero(0.) && rotation.vec().isZero(0.) ? id : kVirtualPivot;
      std::copy(name.begin(), name.end(), pivot.name.begin());
    }
  } catch (const std::exception& error) {
    response->message = error.what();
    return;
  }
  std::lock_guard<std::mutex> lock(command_mutex_);
  last_command_.pivot = pivot;
  rt_cartesian_cmd_buffer_.writeFromNonRT(last_command_);
  response->success = true;
  response->message = request->reset ? "Configured pivot queued" : "Compliance frame queued";
}
}  // namespace compliant_controllers
