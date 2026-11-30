#include "drone_vehicle/action_utils.hpp"
#include "drone_vehicle/time_utils.hpp"
#include "drone_vehicle/vehicle_node.hpp"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <rclcpp/logging.hpp>
#include <rclcpp/rate.hpp>
#include <rclcpp_action/server.hpp>
#include <thread>
#include <utility>

namespace drone_vehicle {
constexpr double kOnGroundAlt_m = 0.3;

rclcpp_action::GoalResponse VehicleNode::takeoff_handle_goal(
    const rclcpp_action::GoalUUID & /*uuid*/,
    std::shared_ptr<const TakeOffAction::Goal> goal) {

  RCLCPP_INFO(this->get_logger(), "Received takeoff request to %.2fm",
              goal->alt_relative_m);

  if (!std::isfinite(goal->alt_relative_m)) {
    RCLCPP_WARN(this->get_logger(), "Goal alt isnt finite number");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (goal->alt_relative_m <= 0) {
    RCLCPP_WARN(this->get_logger(), "Target alt must be > 0");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (goal->alt_relative_m <= takeoff_alt_tolerance_m_) {
    RCLCPP_WARN(this->get_logger(),
                "Target alt must be > than takeoff_alt_tolerance_m_");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (goal->alt_relative_m > max_alt_m_) {
    RCLCPP_WARN(this->get_logger(), "Target alt must be <= max alt");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (!link_ok()) {
    RCLCPP_WARN(this->get_logger(), "Link lost");
    return rclcpp_action::GoalResponse::REJECT;
  }

  if (!ready_for_pos_control()) {
    RCLCPP_WARN(this->get_logger(), "Vehicle not ready for positon control");
    return rclcpp_action::GoalResponse::REJECT;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse VehicleNode::takeoff_handle_cancel(
    const std::shared_ptr<GoalHandleTakeoff> /*goal_handle*/) {
  RCLCPP_INFO(this->get_logger(), "Takeoff: received cancel");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void VehicleNode::takeoff_execute(
    const std::shared_ptr<GoalHandleTakeoff> goal_handle, uint64_t my_gen) {

  RCLCPP_INFO(get_logger(), "Executing takeoff");

  const auto goal = goal_handle->get_goal();
  auto result = std::make_shared<TakeOffAction::Result>();
  auto feedback = std::make_shared<TakeOffAction::Feedback>();
  ErrorCode err;

  auto superseded = [&] { return motion_gen_.load() != my_gen; };
  auto abort_preempted = [&] {
    RCLCPP_WARN(get_logger(), "takeoff: preempted by newer goal");
    result->error.code = ErrorCode::CODE_PREEMPTED;
    result->final_alt_m = feedback->current_alt_m;
    goal_handle->abort(result);
  };

  if (superseded()) {
    return abort_preempted();
  }

  const auto start_pose = current_pose();
  if (!start_pose) {
    RCLCPP_WARN(get_logger(), "takeoff: no fresh pose, aborting");
    result->error.code = ErrorCode::CODE_NOT_READY;
    goal_handle->abort(result);
    return;
  }
  const double start_alt = start_pose->position.z;

  set_mode("GUIDED", err);
  if (fail_if_error(err, goal_handle, result)) {
    return;
  }

  if (superseded()) {
    return abort_preempted();
  }
  if (goal_handle->is_canceling()) {
    result->error.code = ErrorCode::CODE_PREEMPTED;
    goal_handle->canceled(result);
    return;
  }

  const bool armed_here = !is_armed();

  arm_disarm(true, err);
  if (fail_if_error(err, goal_handle, result)) {
    return;
  }

  if (superseded()) {
    return abort_preempted();
  }

  if (goal_handle->is_canceling()) {
    ErrorCode disarm_err;
    if (armed_here) {
      arm_disarm(false, disarm_err);
    }
    result->error.code = ErrorCode::CODE_PREEMPTED;
    goal_handle->canceled(result);
    return;
  }

  takeoff(goal->alt_relative_m, err);
  if (err.code != ErrorCode::CODE_OK) {
    ErrorCode disarm_err;
    if (armed_here) {
      arm_disarm(false, disarm_err);
    } else {
      set_mode("LOITER", disarm_err);
    }

    result->error = err;
    goal_handle->abort(result);
    return;
  }

  auto hold_and_abort = [&](uint8_t code, const char *why) {
    ErrorCode stop_err;
    set_mode("LOITER", stop_err);
    RCLCPP_ERROR(get_logger(), "takeoff: %s", why);
    result->error.code = code;
    result->final_alt_m = feedback->current_alt_m;
    goal_handle->abort(result);
  };

  rclcpp::WallRate loop_rate(10);
  auto pose_lost_deadline = deadline_after(pose_lost_timeout_s_);
  const auto takeoff_deadline = deadline_after(takeoff_timeout_s_);

  while (rclcpp::ok()) {
    if (superseded()) {
      return abort_preempted();
    }

    if (goal_handle->is_canceling()) {
      ErrorCode stop_err;
      set_mode("LOITER", stop_err);
      if (stop_err.code != ErrorCode::CODE_OK) {
        RCLCPP_ERROR(get_logger(),
                     "takeoff cancel: LOITER failed, pilot take over");
      }

      const auto pose_now = current_pose();
      if (armed_here and pose_now and
          pose_now->position.z - start_alt < kOnGroundAlt_m) {
        ErrorCode disarm_err;
        arm_disarm(false, disarm_err);
      }
      result->error.code = ErrorCode::CODE_PREEMPTED;
      result->final_alt_m = feedback->current_alt_m;
      goal_handle->canceled(result);
      RCLCPP_INFO(get_logger(), "takeoff: canceled at %.2f m",
                  feedback->current_alt_m);
      return;
    }

    if (!link_ok()) {
      RCLCPP_ERROR(get_logger(), "takeoff: link lost");
      result->error.code = ErrorCode::CODE_LINK_LOST;
      result->final_alt_m = feedback->current_alt_m;
      goal_handle->abort(result);
      return;
    }
    if (current_mode() != "GUIDED" || !is_armed()) {
      RCLCPP_WARN(get_logger(),
                  "takeoff: pilot override / disarmed, stop commanding");
      result->error.code = ErrorCode::CODE_PREEMPTED;
      result->final_alt_m = feedback->current_alt_m;
      goal_handle->abort(result);
      return;
    }

    if (std::chrono::steady_clock::now() > takeoff_deadline) {
      return hold_and_abort(ErrorCode::CODE_TIMEOUT, "timeout");
    }

    const auto pose = current_pose();
    if (pose) {
      pose_lost_deadline = deadline_after(pose_lost_timeout_s_);
      feedback->current_alt_m =
          static_cast<float>(pose->position.z - start_alt);
    } else if (std::chrono::steady_clock::now() > pose_lost_deadline) {
      return hold_and_abort(ErrorCode::CODE_NOT_READY,
                            "pose lost while climbing");
    } else {
      loop_rate.sleep();
      continue;
    }

    if (feedback->current_alt_m >=
        goal->alt_relative_m - takeoff_alt_tolerance_m_) {
      break;
    }

    goal_handle->publish_feedback(feedback);
    loop_rate.sleep();
  }

  if (!rclcpp::ok()) {
    result->error.code = ErrorCode::CODE_PREEMPTED;
    goal_handle->abort(result);
    return;
  }

  result->error.code = ErrorCode::CODE_OK;
  result->final_alt_m = feedback->current_alt_m;
  goal_handle->succeed(result);
  RCLCPP_INFO(get_logger(), "takeoff: reached %.2f m", feedback->current_alt_m);
}

void VehicleNode::takeoff_handle_accepted(
    const std::shared_ptr<GoalHandleTakeoff> goal_handle) {
  const uint64_t my_gen = ++motion_gen_;
  std::thread previous = std::move(exec_thread_);
  exec_thread_ = std::thread{
      [this, goal_handle, my_gen, previous = std::move(previous)]() mutable {
        if (previous.joinable())
          previous.join();
        try {
          takeoff_execute(goal_handle, my_gen);
        } catch (const std::exception &e) {
          RCLCPP_FATAL(get_logger(), "takeoff thread: %s", e.what());
          try {
            auto result = std::make_shared<TakeOffAction::Result>();
            result->error.code = ErrorCode::CODE_NOT_SET;
            goal_handle->abort(result);
          } catch (...) {
          }
        }
      }};
}
} // namespace drone_vehicle
