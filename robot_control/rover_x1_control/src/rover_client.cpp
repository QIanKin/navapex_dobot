#include "rover_x1_control/rover_client.hpp"

#include "robot_client.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <vector>

namespace rover_x1_control {

RoverClient::RoverClient(const std::string& address)
            : client_(std::make_unique<robot::Client>(address))
{
}

RoverClient::~RoverClient() = default;

bool RoverClient::get_state(RobotState& state) const
{
    const auto response = client_->get_state();
    if (!response.success()) {
        return false;
    }
    const auto& body = response.robot_state();
    const RobotState measured{body.vel_body(0), body.vel_body(1), body.omega_body(2)};
    if (!finite_velocity(measured.vx, measured.vy, measured.wz)) {
        return false;
    }
    state = measured;
    return true;
}

bool RoverClient::send_velocity(float vx, float vy, float wz, float duration_s)
{
    if (!finite_velocity(vx, vy, wz) || !std::isfinite(duration_s) || duration_s <= 0.0f) {
        return false;
    }

    // 加锁防止多线程并发调用
    const std::unique_lock<std::mutex> lock(motion_mutex_, std::try_to_lock);
    if (!lock) {
        return false;
    }

    const std::vector<robot::VelocityStep> steps{{vx, vy, wz, duration_s}};
    constexpr int use_current_speed_ratio = -1;
    constexpr bool stand_down_after = false;
    constexpr bool show_progress = false;
    return client_->velocity_sequence(
        steps, "wheel_loco", use_current_speed_ratio, stand_down_after, show_progress);
}

bool RoverClient::prepare_for_navigation()
{
    const std::unique_lock<std::mutex> lock(motion_mutex_, std::try_to_lock);
    if (!lock) {
        return false;
    }

    const auto current = client_->get_state();
    if (!current.success()) {
        return false;
    }

    const auto mode = lowercase_state(current.current_state());
    if (mode == "wheel_loco") {
        return true;
    }
    if (mode != "ready" && mode != "stand_down" && mode != "drift") {
        return false;
    }

    if (!client_->wheel_loco(false)) {
        return false;
    }

    const auto after = client_->get_state();
    return after.success() && lowercase_state(after.current_state()) == "wheel_loco";
}

bool RoverClient::finite_velocity(float vx, float vy, float wz)
{
    return std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz);
}

std::string RoverClient::lowercase_state(std::string state)
{
    std::transform(state.begin(), state.end(), state.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return state;
}

}  // namespace rover_x1_control
