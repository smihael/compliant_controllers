#include <compliant_controllers/cmove_action_server.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <utility>

#include <compliant_controllers_msgs/action/c_move.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ros2_control_robot_dynamics/robot_model.hpp>
#include <urdf/model.h>

namespace compliant_controllers {
namespace {

using Action = compliant_controllers_msgs::action::CMove;
using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
using Clock = std::chrono::steady_clock;
using Vector6 = Eigen::Matrix<double, 6, 1>;

constexpr auto kFeedbackMaxAge = std::chrono::milliseconds(250);
constexpr double kMaxDuration = 60.0;
constexpr double kLinearSpeed = 0.1;
constexpr double kAngularSpeed = 0.5;
constexpr double kPositionTolerance = 0.005;
constexpr double kOrientationTolerance = 0.04;

struct Pose {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
};

Pose fromMessage(const geometry_msgs::msg::Pose& msg) {
  return {Eigen::Vector3d(msg.position.x, msg.position.y, msg.position.z),
          Eigen::Quaterniond(msg.orientation.w, msg.orientation.x, msg.orientation.y,
                             msg.orientation.z)};
}

geometry_msgs::msg::PoseStamped toMessage(
    const Pose& pose, const std::string& frame, const rclcpp::Time& stamp) {
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = frame;
  msg.header.stamp = stamp;
  msg.pose.position.x = pose.position.x();
  msg.pose.position.y = pose.position.y();
  msg.pose.position.z = pose.position.z();
  msg.pose.orientation.w = pose.orientation.w();
  msg.pose.orientation.x = pose.orientation.x();
  msg.pose.orientation.y = pose.orientation.y();
  msg.pose.orientation.z = pose.orientation.z();
  return msg;
}

bool near(const Pose& a, const Pose& b, double linear, double angular) {
  return (a.position - b.position).norm() <= linear &&
         a.orientation.angularDistance(b.orientation) <= angular;
}

struct Plan {
  Pose start;
  Pose target;
  Eigen::VectorXd start_joints;
  double duration{};
  std::vector<Eigen::VectorXd> joints;

  Pose pose(double s) const {
    return {start.position + s * (target.position - start.position),
            start.orientation.slerp(s, target.orientation)};
  }
};

enum class Outcome { pending, running, succeeded, canceled, stopped, tracking_error, stale, invalid };
}  // namespace

struct CMoveActionServer::Impl {
  rclcpp_action::Server<Action>::SharedPtr server;
  rclcpp::TimerBase::SharedPtr timer;
  std::mutex mutex;
  std::mutex planner_mutex;
  std::shared_ptr<GoalHandle> goal;
  bool reserved{};
  bool active{};
  bool joint_space{};
  bool joint_planner_available{};
  bool holding{};
  bool hold_on_resume{};
  bool reference_available{};
  bool start_checked{};
  bool cancel_requested{};
  unsigned generation{};
  unsigned reserved_generation{};
  Outcome outcome{Outcome::invalid};

  std::string base_frame;
  std::string control_frame;
  RobotModel ik_model;
  Eigen::VectorXd lower, upper, speed;
  Clock::time_point sample_time{};
  Pose measured;
  Eigen::VectorXd measured_joints;
  double measured_speed{};
  double max_position_error{};
  double max_orientation_error{};

  Plan plan;
  double elapsed{};
  double progress{};
  const char* error_message{};

  // These references are consumed only by update() and apply() on the controller thread.
  Pose reference;
  Vector6 velocity{Vector6::Zero()};
  Eigen::VectorXd joint_reference;
  Eigen::VectorXd joint_velocity;

  const char* prepare(Plan& next, double requested_duration) {
    const double distance = (next.target.position - next.start.position).norm();
    const double angle = next.start.orientation.angularDistance(next.target.orientation);
    double minimum = std::max({0.1, 1.875 * distance / kLinearSpeed, 1.875 * angle / kAngularSpeed});
    if (joint_space) {
      if (!joint_planner_available || (next.start_joints.array() < lower.array()).any() ||
          (next.start_joints.array() > upper.array()).any())
        return "Joint IK requires a valid model, joint limits and a start inside those limits.";

      const int segments = std::clamp(
          static_cast<int>(std::ceil(std::max(distance / 0.003, angle / 0.02))), 1, 300);
      Eigen::VectorXd q = next.start_joints;
      Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian(6, q.size());
      next.joints.reserve(segments + 1);
      next.joints.push_back(q);
      for (int i = 1; i <= segments; ++i) {
        const Pose target = next.pose(static_cast<double>(i) / segments);
        bool converged = false;
        for (int iteration = 0; iteration < 50; ++iteration) {
          Pose actual;
          if (!ik_model.update(q) || !ik_model.getPose(actual.position, actual.orientation))
            return "Forward kinematics failed while planning the joint path.";
          if (near(actual, target, 0.0002, 0.002)) {
            converged = true;
            break;
          }
          if (!ik_model.getJacobian(jacobian) || !jacobian.allFinite())
            return "Jacobian unavailable while planning the joint path.";
          const Eigen::AngleAxisd rotation(target.orientation * actual.orientation.conjugate());
          Vector6 error;
          error << target.position - actual.position, rotation.angle() * rotation.axis();
          Eigen::Matrix<double, 6, 6> normal = jacobian * jacobian.transpose();
          normal.diagonal().array() += 1e-4;
          Eigen::VectorXd step = jacobian.transpose() * normal.ldlt().solve(error);
          if (!step.allFinite())
            return "Joint IK returned an invalid step.";
          q += step * (0.04 / std::max(0.04, step.norm()));
          q = q.cwiseMax(lower).cwiseMin(upper);
        }
        if (!converged)
          return "Cartesian path has no continuous IK solution inside the joint limits.";
        minimum = std::max(minimum,
            1.875 * segments * ((q - next.joints.back()).cwiseAbs().array() / speed.array()).maxCoeff());
        next.joints.push_back(q);
      }
    }
    next.duration = requested_duration == 0. ? minimum : requested_duration;
    if (!std::isfinite(minimum) || next.duration < minimum || next.duration > kMaxDuration)
      return "Requested path and duration exceed the CMove speed or duration limits.";
    return nullptr;
  }

  rclcpp_action::GoalResponse handleGoal(const Action::Goal& request) {
    const Pose target = fromMessage(request.target.pose);
    const auto& frame = request.target.header.frame_id;
    std::lock_guard lock(mutex);
    if (!active || reserved || goal || Clock::now() - sample_time > kFeedbackMaxAge ||
        measured_speed > 0.05 || !target.position.allFinite() || !target.orientation.coeffs().allFinite() ||
        !std::isfinite(target.orientation.norm()) || target.orientation.norm() < 1e-6 ||
        !std::isfinite(request.duration) || request.duration < 0. || request.duration > kMaxDuration ||
        (!frame.empty() && frame != base_frame && frame != control_frame))
      return rclcpp_action::GoalResponse::REJECT;
    reserved = true;
    reserved_generation = generation;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void accept(const std::shared_ptr<GoalHandle>& handle) {
    std::lock_guard planner_lock(planner_mutex);
    Plan next;
    unsigned start_generation;
    {
      std::lock_guard lock(mutex);
      reserved = false;
      goal = handle;
      cancel_requested = false;
      progress = 0.;
      outcome = Outcome::pending;
      if (!active || generation != reserved_generation ||
          Clock::now() - sample_time > kFeedbackMaxAge) {
        outcome = Outcome::stopped;
        return;
      }
      start_generation = generation;
      next.start = measured;
      next.start_joints = measured_joints;
      next.target = fromMessage(handle->get_goal()->target.pose);
      next.target.orientation.normalize();
      if (handle->get_goal()->target.header.frame_id == control_frame) {
        next.target.position = next.start.position + next.start.orientation * next.target.position;
        next.target.orientation = next.start.orientation * next.target.orientation;
      }
    }
    const double distance = (next.target.position - next.start.position).norm();
    const char* error = std::isfinite(distance) && distance <= kLinearSpeed * kMaxDuration / 1.875
        ? prepare(next, handle->get_goal()->duration)
        : "Target is outside the CMove travel limit.";

    std::lock_guard lock(mutex);
    if (outcome != Outcome::pending)
      return;
    if (!active || generation != start_generation) {
      outcome = Outcome::stopped;
    } else if (error) {
      error_message = error;
      outcome = Outcome::invalid;
    } else {
      plan = std::move(next);
      elapsed = 0.;
      start_checked = false;
      outcome = Outcome::running;
    }
  }

  void poll(rclcpp_lifecycle::LifecycleNode& node) {
    std::shared_ptr<GoalHandle> handle;
    Outcome result;
    Pose pose;
    double fraction;
    std::string frame;
    const char* text = nullptr;
    {
      std::lock_guard lock(mutex);
      if (!goal || outcome == Outcome::pending)
        return;
      handle = goal;
      if (outcome == Outcome::running && Clock::now() - sample_time > kFeedbackMaxAge) {
        outcome = Outcome::stale;
        hold_on_resume = start_checked;
      }
      result = outcome;
      pose = measured;
      frame = base_frame;
      fraction = progress;
      if (result != Outcome::running) {
        goal.reset();
        text = error_message;
        error_message = nullptr;
      }
    }
    if (result == Outcome::running) {
      auto feedback = std::make_shared<Action::Feedback>();
      feedback->current_pose = toMessage(pose, frame, node.get_clock()->now());
      feedback->progress = fraction;
      handle->publish_feedback(feedback);
      return;
    }
    auto response = std::make_shared<Action::Result>();
    response->final_pose = toMessage(pose, frame, node.get_clock()->now());
    if (handle->is_canceling()) {
      response->message = "CMove canceled.";
      handle->canceled(response);
    } else if (result == Outcome::succeeded) {
      response->message = "Target reached.";
      handle->succeed(response);
    } else {
      if (text) response->message = text;
      else if (result == Outcome::stopped) response->message = "Controller stopped or moved before CMove could start.";
      else if (result == Outcome::stale) response->message = "Controller feedback unavailable.";
      else response->message = "CMove tracking error or target did not settle.";
      handle->abort(response);
    }
  }

  void holdMeasured() {
    reference = measured;
    velocity.setZero();
    joint_reference = measured_joints;
    joint_velocity.setZero();
    holding = true;
  }

  void advance(double period) {
    if (cancel_requested) {
      holdMeasured();
      outcome = Outcome::canceled;
      return;
    }
    if (!start_checked) {
      start_checked = true;
      if (measured_speed > 0.05 || !near(measured, plan.start, kPositionTolerance, kOrientationTolerance) ||
          (joint_space && (measured_joints - plan.start_joints).cwiseAbs().maxCoeff() > 0.02)) {
        outcome = Outcome::stopped;
        return;
      }
    }
    if (!std::isfinite(period) || period < 0. || period > 0.05) {
      holdMeasured();
      outcome = Outcome::stale;
      return;
    }
    elapsed += period;
    progress = std::min(1., elapsed / plan.duration);
    const double u = progress;
    const double s = std::clamp(u * u * u * (10. + u * (-15. + 6. * u)), 0., 1.);
    const double s_dot = 30. * u * u * (1. - u) * (1. - u) / plan.duration;
    reference = plan.pose(s);
    holding = true;
    velocity.head<3>() = (plan.target.position - plan.start.position) * s_dot;
    const Eigen::AngleAxisd rotation(plan.target.orientation * plan.start.orientation.conjugate());
    velocity.tail<3>() = rotation.axis() * (rotation.angle() * s_dot);
    if (joint_space) {
      const auto segments = plan.joints.size() - 1;
      const double index = s * segments;
      const auto segment = std::min(static_cast<size_t>(index), segments - 1);
      const auto& a = plan.joints[segment];
      const auto& b = plan.joints[segment + 1];
      joint_reference = a + (index - segment) * (b - a);
      joint_velocity = (s_dot * segments) * (b - a);
    }
    if (!near(measured, reference, max_position_error, max_orientation_error) ||
        elapsed > plan.duration + 2.) {
      holdMeasured();
      outcome = Outcome::tracking_error;
    } else if (u == 1. && near(measured, plan.target, kPositionTolerance, kOrientationTolerance) &&
        measured_speed <= 0.05) {
      outcome = Outcome::succeeded;
    }
  }
};

CMoveActionServer::CMoveActionServer() : impl_(std::make_shared<Impl>()) {}
CMoveActionServer::~CMoveActionServer() = default;

void CMoveActionServer::configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node, const std::string& urdf_xml,
    const std::string& control_frame, const std::vector<std::string>& joints, bool joint_space,
    double max_position_error, double max_orientation_error) {
  auto& state = *impl_;
  std::lock_guard planner_lock(state.planner_mutex);
  std::lock_guard lock(state.mutex);
  urdf::Model urdf;
  const bool model_ok = urdf.initString(urdf_xml) && urdf.getRoot();
  state.base_frame = model_ok ? urdf.getRoot()->name : "";
  state.control_frame = control_frame;
  state.joint_space = joint_space;
  state.max_position_error = max_position_error;
  state.max_orientation_error = max_orientation_error;
  state.measured_joints.setZero(joints.size());
  state.joint_reference.setZero(joints.size());
  state.joint_velocity.setZero(joints.size());
  if (joint_space) {
    state.joint_planner_available = model_ok && state.ik_model.init(urdf_xml, control_frame, joints);
    state.lower.resize(joints.size());
    state.upper.resize(joints.size());
    state.speed.resize(joints.size());
    for (size_t i = 0; state.joint_planner_available && i < joints.size(); ++i) {
      const auto joint = urdf.getJoint(joints[i]);
      const auto limits = joint ? joint->limits : nullptr;
      if (!limits || joint->type == urdf::Joint::CONTINUOUS ||
          !std::isfinite(limits->lower) || !std::isfinite(limits->upper) || !std::isfinite(limits->velocity) ||
          limits->lower >= limits->upper || limits->velocity <= 0.) {
        state.joint_planner_available = false;
      } else {
        state.lower(i) = limits->lower;
        state.upper(i) = limits->upper;
        state.speed(i) = std::min(0.5, limits->velocity);
      }
    }
  }
  if (state.server)
    return;
  const auto action_name = std::string(node->get_node_base_interface()->get_fully_qualified_name()) + "/cmove";
  const std::weak_ptr<Impl> weak_state = impl_;
  state.server = rclcpp_action::create_server<Action>(
      node, action_name,
      [weak_state](const rclcpp_action::GoalUUID&, const std::shared_ptr<const Action::Goal>& goal) {
        const auto state = weak_state.lock();
        return state ? state->handleGoal(*goal) : rclcpp_action::GoalResponse::REJECT;
      },
      [weak_state](const std::shared_ptr<GoalHandle>& goal) {
        const auto state = weak_state.lock();
        if (!state)
          return rclcpp_action::CancelResponse::REJECT;
        std::lock_guard lock(state->mutex);
        if (state->goal != goal || (state->outcome != Outcome::pending && state->outcome != Outcome::running))
          return rclcpp_action::CancelResponse::REJECT;
        state->cancel_requested = true;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [weak_state](const std::shared_ptr<GoalHandle>& goal) {
        if (auto state = weak_state.lock()) state->accept(goal);
      });
  const std::weak_ptr<rclcpp_lifecycle::LifecycleNode> weak_node = node;
  state.timer = node->create_wall_timer(std::chrono::milliseconds(50), [weak_state, weak_node] {
    if (auto state = weak_state.lock()) {
      if (auto node = weak_node.lock())
        state->poll(*node);
    }
  });
}

void CMoveActionServer::activate() {
  auto& state = *impl_;
  std::lock_guard lock(state.mutex);
  ++state.generation;
  state.active = true;
  state.holding = state.reference_available = false;
  state.hold_on_resume = false;
  state.sample_time = {};
}

void CMoveActionServer::deactivate() {
  auto& state = *impl_;
  std::lock_guard lock(state.mutex);
  ++state.generation;
  state.active = false;
  if (state.goal && (state.outcome == Outcome::pending || state.outcome == Outcome::running))
    state.outcome = Outcome::stopped;
}

bool CMoveActionServer::acceptsTopicCommands() {
  auto& state = *impl_;
  std::lock_guard lock(state.mutex);
  return !state.reserved && (!state.goal || (state.outcome != Outcome::pending && state.outcome != Outcome::running));
}

void CMoveActionServer::releaseHold() {
  std::lock_guard lock(impl_->mutex);
  impl_->holding = false;
  impl_->hold_on_resume = false;
}

bool CMoveActionServer::update(const control::ControllerState& sample, bool pose_valid, double period) {
  auto& state = *impl_;
  std::unique_lock lock(state.mutex, std::try_to_lock);
  if (!lock)
    return state.reference_available;
  if (!state.active)
    return false;
  if (!pose_valid || !sample.q.allFinite() || !sample.dq.allFinite() ||
      !sample.position.allFinite() || !sample.orientation.coeffs().allFinite()) {
    state.sample_time = {};
    if (state.outcome == Outcome::running) {
      state.velocity.setZero();
      state.joint_velocity.setZero();
      state.outcome = Outcome::stale;
      state.hold_on_resume = state.start_checked;
    }
    return state.reference_available;
  }
  state.sample_time = Clock::now();
  state.measured = {sample.position, sample.orientation};
  state.measured_joints = sample.q;
  state.measured_speed = sample.dq.cwiseAbs().maxCoeff();
  if (state.hold_on_resume) {
    state.hold_on_resume = false;
    state.holdMeasured();
  }
  if (state.outcome == Outcome::running)
    state.advance(period);
  state.reference_available = state.holding;
  return state.reference_available;
}

void CMoveActionServer::apply(control::ControlCommand& command) const {
  const auto& state = *impl_;
  if (state.joint_space) {
    command.joint_position = state.joint_reference;
    command.joint_velocity = state.joint_velocity;
    command.joint_torque_ff.setZero();
  } else {
    command.position = state.reference.position;
    command.orientation = state.reference.orientation;
    command.velocity = state.velocity;
    command.wrench.setZero();
    command.tau_ff.setZero();
  }
}

}  // namespace compliant_controllers
