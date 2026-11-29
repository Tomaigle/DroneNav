#pragma once

#include "drone_interfaces/msg/error_code.hpp"
#include <memory>
#include <rclcpp_action/server_goal_handle.hpp>

namespace drone_vehicle {
template <typename ActionT>
bool fail_if_error(
    const drone_interfaces::msg::ErrorCode &err,
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>
        &goal_handle,
    const std::shared_ptr<typename ActionT::Result> &result) {

  if ((err.code == drone_interfaces::msg::ErrorCode::CODE_OK)) {
    return false;
  }
  result->error = err;
  goal_handle->abort(result);
  return true;
}
} // namespace drone_vehicle
