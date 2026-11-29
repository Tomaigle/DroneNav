#pragma once

#include "drone_interfaces/msg/error_code.hpp"
#include <memory>
#include <rclcpp/logging.hpp>
#include <rclcpp_action/server_goal_handle.hpp>

namespace drone_vehicle {
using ErrorCode = drone_interfaces::msg::ErrorCode;
template <typename ActionT>
bool fail_if_error(
    const ErrorCode &err,
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>
        &goal_handle,
    const std::shared_ptr<typename ActionT::Result> &result) {

  if ((err.code == ErrorCode::CODE_OK)) {
    return false;
  }
  if (err.code == ErrorCode::CODE_NOT_SET) {
    RCLCPP_ERROR(rclcpp::get_logger("vehicle"), "Error code was never set");
  }
  result->error = err;
  goal_handle->abort(result);
  return true;
}
} // namespace drone_vehicle
