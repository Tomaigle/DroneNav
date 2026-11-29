#include "drone_interfaces/msg/error_code.hpp"
#include "drone_vehicle/time_utils.hpp"
#include "drone_vehicle/vehicle_node.hpp"
#include "mavros_msgs/srv/command_tol.hpp"

#include <chrono>
#include <future>
#include <memory>
#include <rclcpp/client.hpp>
#include <rclcpp/logging.hpp>
#include <string>
#include <thread>

namespace drone_vehicle {
using drone_interfaces::msg::ErrorCode;

namespace {
void finish(const rclcpp::Logger &logger, ErrorCode &error, uint8_t code,
            const std::string &service, const std::string &why) {
  error.code = code;
  if (code == ErrorCode::CODE_OK) {
    RCLCPP_INFO(logger, "%s: %s", service.c_str(), why.c_str());
  } else {
    RCLCPP_WARN(logger, "%s: %s", service.c_str(), why.c_str());
  }
}

template <typename Pred> bool wait_until(Pred pred, double timeout_s) {
  const auto deadline = deadline_after(timeout_s);
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return pred();
}

template <typename SrvT>
typename SrvT::Response::SharedPtr
call_with_timeout(const typename rclcpp::Client<SrvT>::SharedPtr &client,
                  typename SrvT::Request::SharedPtr request, double timeout_s) {
  auto future = client->async_send_request(request);
  if (future.wait_for(std::chrono::duration<double>(timeout_s)) !=
      std::future_status::ready) {
    client->remove_pending_request(future);
    return nullptr;
  }
  return future.get();
}
} // namespace

void VehicleNode::set_mode(const std::string &mode, ErrorCode &error) {
  const std::string srv = "set_mode " + mode;

  if (mode.empty()) {
    return finish(get_logger(), error, ErrorCode::CODE_REJECTED, srv,
                  "empty mode");
  }
  if (!link_ok()) {
    return finish(get_logger(), error, ErrorCode::CODE_LINK_LOST, srv,
                  "link lost");
  }
  if (current_mode() == mode) {
    return finish(get_logger(), error, ErrorCode::CODE_OK, srv,
                  "already in mode");
  }
  if (!set_mode_client_->service_is_ready()) {
    return finish(get_logger(), error, ErrorCode::CODE_LINK_LOST, srv,
                  "/mavros/set_mode not available");
  }

  auto request = std::make_shared<MavSetMode::Request>();
  request->custom_mode = mode;

  auto response = call_with_timeout<MavSetMode>(set_mode_client_, request,
                                                command_timeout_s_);
  if (!response) {
    return finish(get_logger(), error, ErrorCode::CODE_TIMEOUT, srv,
                  "no response from mavros");
  }
  if (!response->mode_sent) {
    return finish(get_logger(), error, ErrorCode::CODE_REJECTED, srv,
                  "mavros did not send mode");
  }
  if (wait_until([&] { return current_mode() == mode; }, command_timeout_s_)) {
    return finish(get_logger(), error, ErrorCode::CODE_OK, srv,
                  "mode confirmed");
  }
  return finish(get_logger(), error, ErrorCode::CODE_REJECTED, srv,
                "FC did not switch (check MAVProxy console)");
}

void VehicleNode::set_mode_cb(const std::shared_ptr<SetModeSrv::Request> req,
                              std::shared_ptr<SetModeSrv::Response> resp) {
  set_mode(req->mode, resp->error);
}

void VehicleNode::arm_cb(const std::shared_ptr<ArmSrv::Request> /*req*/,
                         std::shared_ptr<ArmSrv::Response> resp) {
  arm_disarm(true, resp->error);
}

void VehicleNode::disarm_cb(const std::shared_ptr<DisarmSrv::Request> /*req*/,
                            std::shared_ptr<DisarmSrv::Response> resp) {
  arm_disarm(false, resp->error);
}

// TODO: arm in a position mode (GUIDED/LOITER) while
// ready_for_position_control is false -> NOT_READY
void VehicleNode::arm_disarm(bool arm, ErrorCode &error) {
  const std::string srv = arm ? "arm" : "disarm";

  if (!link_ok()) {
    return finish(get_logger(), error, ErrorCode::CODE_LINK_LOST, srv,
                  "link lost");
  }
  if (is_armed() == arm) {
    return finish(get_logger(), error, ErrorCode::CODE_OK, srv,
                  arm ? "already armed" : "already disarmed");
  }
  if (!arming_client_->service_is_ready()) {
    return finish(get_logger(), error, ErrorCode::CODE_LINK_LOST, srv,
                  "/mavros/cmd/arming not available");
  }

  auto request = std::make_shared<MavCommandBool::Request>();
  request->value = arm;

  auto response = call_with_timeout<MavCommandBool>(arming_client_, request,
                                                    command_timeout_s_);

  if (!response) {
    return finish(get_logger(), error, ErrorCode::CODE_TIMEOUT, srv,
                  "no response from mavros");
  }
  if (!response->success) {
    return finish(get_logger(), error, ErrorCode::CODE_REJECTED, srv,
                  "FC refused (MAV_RESULT " + std::to_string(response->result) +
                      ", check MAVProxy console)");
  }
  if (wait_until([&] { return is_armed() == arm; }, command_timeout_s_)) {
    return finish(get_logger(), error, ErrorCode::CODE_OK, srv, "confirmed");
  }
  return finish(get_logger(), error, ErrorCode::CODE_REJECTED, srv,
                "state did not change");
}

void VehicleNode::takeoff(double alt, ErrorCode &error) {

  const std::string srv = "takeoff";
  if (!link_ok()) {
    return finish(get_logger(), error, ErrorCode::CODE_LINK_LOST, srv,
                  "link lost");
  }
  if (!takeoff_client_->service_is_ready()) {
    return finish(get_logger(), error, ErrorCode::CODE_LINK_LOST, srv,
                  "/mavros/cmd/takeoff not available");
  }
  auto request = std::make_shared<MavCommandTOL::Request>();
  request->min_pitch = 0.0f;
  request->yaw = 0.0f;
  request->latitude = 0.0f;
  request->longitude = 0.0f;
  request->altitude = alt;

  auto future = takeoff_client_->async_send_request(request);

  if (future.wait_for(std::chrono::duration<double>(command_timeout_s_)) !=
      std::future_status::ready) {
    return finish(get_logger(), error, ErrorCode::CODE_TIMEOUT, srv,
                  "no response from mavros");
  }
  const auto response = future.get();
  if (!response->success) {
    return finish(get_logger(), error, ErrorCode::CODE_REJECTED, srv,
                  "FC refused (MAV_RESULT " + std::to_string(response->result) +
                      ", check MAVProxy console)");
  }
  return finish(get_logger(), error, ErrorCode::CODE_OK, srv, "accepted");
}
} // namespace drone_vehicle
