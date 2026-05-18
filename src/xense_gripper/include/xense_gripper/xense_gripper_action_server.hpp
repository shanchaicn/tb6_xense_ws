#pragma once

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/gripper_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace xense_gripper {

template <typename T>
bool resultIsReady(std::future<T> & t, std::chrono::nanoseconds future_wait_timeout) {
  return t.wait_for(future_wait_timeout) == std::future_status::ready;
}

/// 简单的 Xense 夹爪控制 Action Server，接口风格参考 franka_gripper。
class GripperActionServer : public rclcpp::Node {
public:
  using GripperCommand = control_msgs::action::GripperCommand;
  using GoalHandleGripperCommand = rclcpp_action::ServerGoalHandle<GripperCommand>;

  using Trigger = std_srvs::srv::Trigger;

  explicit GripperActionServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  enum class Task { kGripperCommand };

  static std::string getTaskName(Task task) {
    switch (task) {
      case Task::kGripperCommand:
        return {"GripperCommand"};
      default:
        throw std::invalid_argument("getTaskName is not implemented for this case");
    }
  }

  // 一些默认参数
  const double k_default_speed = 0.1;
  const int k_default_state_publish_rate = 30;
  const int k_default_feedback_publish_rate = 10;

  // 这里本应是对 xensesdk 的封装客户端；目前先用占位类型，方便后续替换为真实 SDK。
  struct XenseGripperClient {
    bool homing() { return true; }
    bool stop() { return true; }
    bool move(double /*width*/, double /*speed*/) { return false; }
  };

  std::unique_ptr<XenseGripperClient> gripper_;

  rclcpp_action::Server<GripperCommand>::SharedPtr gripper_command_server_;
  rclcpp::Service<Trigger>::SharedPtr stop_service_;

  std::mutex gripper_state_mutex_;
  double current_width_{0.0};
  double max_width_{0.1};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;

  double default_speed_{k_default_speed};
  std::vector<std::string> joint_names_;
  std::chrono::nanoseconds future_wait_timeout_{0};

  void publishGripperState();

  void stopServiceCallback(const std::shared_ptr<Trigger::Response> & response);

  rclcpp_action::CancelResponse handleCancel(Task task);
  rclcpp_action::GoalResponse handleGoal(Task task);

  void onExecuteGripperCommand(const std::shared_ptr<GoalHandleGripperCommand> & goal_handle);

  template <typename T>
  void executeCommand(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>> & goal_handle, Task task,
    const std::function<bool()> & command_handler)
  {
    const auto kTaskName = getTaskName(task);
    RCLCPP_INFO(this->get_logger(), "Xense gripper %s...", kTaskName.c_str());

    auto command_execution_thread = withResultGenerator<T>(command_handler);

    std::future<std::shared_ptr<typename T::Result>> result_future =
      std::async(std::launch::async, command_execution_thread);

    while (!resultIsReady(result_future, future_wait_timeout_) && rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        gripper_->stop();
        auto result = result_future.get();
        RCLCPP_INFO(get_logger(), "Xense gripper %s canceled", kTaskName.c_str());
        goal_handle->canceled(result);
        return;
      }
      publishGripperCommandFeedback(goal_handle);
    }
    if (rclcpp::ok()) {
      const auto kResult = result_future.get();
      if (kResult->success) {
        RCLCPP_INFO(get_logger(), "Xense gripper %s succeeded", kTaskName.c_str());
        goal_handle->succeed(kResult);
      } else {
        RCLCPP_INFO(get_logger(), "Xense gripper %s failed", kTaskName.c_str());
        goal_handle->abort(kResult);
      }
    }
  }

  template <typename T>
  auto withResultGenerator(const std::function<bool()> & command_handler)
    -> std::function<std::shared_ptr<typename T::Result>()>
  {
    return [command_handler]() {
      auto result = std::make_shared<typename T::Result>();
      try {
        result->success = command_handler();
      } catch (const std::exception & e) {
        result->success = false;
        result->message = e.what();
      }
      return result;
    };
  }

  void publishGripperCommandFeedback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<GripperCommand>> & goal_handle);
};

}  // namespace xense_gripper

