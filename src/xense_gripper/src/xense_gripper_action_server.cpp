#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "xense_gripper/xense_gripper_action_server.hpp"

namespace xense_gripper {

GripperActionServer::GripperActionServer(const rclcpp::NodeOptions & options)
: Node("xense_gripper_node", options)
{
  this->declare_parameter("default_speed", k_default_speed);
  this->declare_parameter("joint_names", std::vector<std::string>());
  this->declare_parameter("state_publish_rate", k_default_state_publish_rate);
  this->declare_parameter("feedback_publish_rate", k_default_feedback_publish_rate);

  this->default_speed_ = this->get_parameter("default_speed").as_double();
  if (!this->get_parameter("joint_names", this->joint_names_)) {
    RCLCPP_WARN(this->get_logger(), "Parameter 'joint_names' not set");
    this->joint_names_ = {"", ""};
  }

  if (this->joint_names_.size() != 2) {
    RCLCPP_FATAL(
      this->get_logger(),
      "Parameter 'joint_names' needs exactly two arguments, got %ld instead",
      this->joint_names_.size());
    throw std::invalid_argument("Parameter 'joint_names' has wrong number of arguments");
  }

  const double kStatePublishRate =
    static_cast<double>(this->get_parameter("state_publish_rate").as_int());
  const double kFeedbackPublishRate =
    static_cast<double>(this->get_parameter("feedback_publish_rate").as_int());
  this->future_wait_timeout_ = rclcpp::WallRate(kFeedbackPublishRate).period();

  // 这里实际应该初始化 xensesdk 的客户端；目前先使用占位实现。
  this->gripper_ = std::make_unique<XenseGripperClient>();

  const auto kGripperCommandTask = Task::kGripperCommand;

  this->stop_service_ = this->create_service<Trigger>(
    "~/stop",
    [this](std::shared_ptr<Trigger::Request> /*request*/,
           std::shared_ptr<Trigger::Response> response) {
      return stopServiceCallback(std::move(response));
    });

  this->gripper_command_server_ = rclcpp_action::create_server<GripperCommand>(
    this, "~/gripper_action",
    [this, kGripperCommandTask](auto /*uuid*/, auto /*goal*/) {
      return handleGoal(kGripperCommandTask);
    },
    [this, kGripperCommandTask](const auto & /*goal_handle*/) {
      return handleCancel(kGripperCommandTask);
    },
    [this](const auto & goal_handle) {
      return std::thread{[goal_handle, this]() { onExecuteGripperCommand(goal_handle); }}
        .detach();
    });

  this->joint_states_publisher_ =
    this->create_publisher<sensor_msgs::msg::JointState>("~/joint_states", 1);
  this->timer_ = this->create_wall_timer(
    rclcpp::WallRate(kStatePublishRate).period(),
    [this]() { return publishGripperState(); });
}

rclcpp_action::CancelResponse GripperActionServer::handleCancel(Task task)
{
  RCLCPP_INFO(
    this->get_logger(), "Received request to handleCancel %s", getTaskName(task).c_str());
  return rclcpp_action::CancelResponse::ACCEPT;
}

rclcpp_action::GoalResponse GripperActionServer::handleGoal(Task task)
{
  RCLCPP_INFO(this->get_logger(), "Received %s request", getTaskName(task).c_str());
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void GripperActionServer::onExecuteGripperCommand(
  const std::shared_ptr<GoalHandleGripperCommand> & goal_handle)
{
  const auto kGoal = goal_handle->get_goal();
  const double kTargetWidth = 2 * kGoal->command.position;

  std::unique_lock<std::mutex> guard(gripper_state_mutex_);
  constexpr double kSamePositionThreshold = 1e-4;
  auto result = std::make_shared<control_msgs::action::GripperCommand::Result>();
  const double kCurrentWidth = current_width_;
  if (kTargetWidth > max_width_ || kTargetWidth < 0) {
    RCLCPP_ERROR(
      this->get_logger(),
      "XenseGripperServer: Commanding out of range width! max_width = %f command = %f",
      max_width_, kTargetWidth);
    goal_handle->abort(result);
    return;
  }
  if (std::abs(kTargetWidth - kCurrentWidth) < kSamePositionThreshold) {
    result->effort = 0;
    result->position = kCurrentWidth;
    result->reached_goal = true;
    result->stalled = false;
    goal_handle->succeed(result);
    return;
  }
  guard.unlock();

  auto command = [kTargetWidth, kCurrentWidth, this]() {
    // 这里只是示例：target >= current 走 move，否则假定是抓取。
    if (kTargetWidth >= kCurrentWidth) {
      return gripper_->move(kTargetWidth, default_speed_);
    }
    return gripper_->move(kTargetWidth, default_speed_);
  };

  executeCommand<GripperCommand>(goal_handle, Task::kGripperCommand, command);
}

void GripperActionServer::stopServiceCallback(
  const std::shared_ptr<Trigger::Response> & response)
{
  RCLCPP_INFO(this->get_logger(), "Stopping xense gripper...");
  bool ok = gripper_->stop();
  response->success = ok;
  response->message = ok ? "Stopped" : "Failed to stop";
}

void GripperActionServer::publishGripperState()
{
  std::lock_guard<std::mutex> lock(gripper_state_mutex_);
  // 目前没有从 SDK 读状态，这里简单保持 current_width_ 不变，仅发布 JointState。
  sensor_msgs::msg::JointState joint_states;
  joint_states.header.stamp = this->now();
  joint_states.name.push_back(this->joint_names_[0]);
  joint_states.name.push_back(this->joint_names_[1]);
  joint_states.position.push_back(current_width_ / 2.0);
  joint_states.position.push_back(current_width_ / 2.0);
  joint_states.velocity.push_back(0.0);
  joint_states.velocity.push_back(0.0);
  joint_states.effort.push_back(0.0);
  joint_states.effort.push_back(0.0);
  joint_states_publisher_->publish(joint_states);
}

void GripperActionServer::publishGripperCommandFeedback(
  const std::shared_ptr<rclcpp_action::ServerGoalHandle<GripperCommand>> & goal_handle)
{
  auto gripper_feedback = std::make_shared<GripperCommand::Feedback>();
  std::lock_guard<std::mutex> guard(gripper_state_mutex_);
  gripper_feedback->position = current_width_;
  gripper_feedback->effort = 0.;
  goal_handle->publish_feedback(gripper_feedback);
}

}  // namespace xense_gripper

RCLCPP_COMPONENTS_REGISTER_NODE(xense_gripper::GripperActionServer)

