#include "rover_x1_control/rover_client.hpp"
#include "robot_client.h"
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
    if (body.vel_body_size() < 2 || body.omega_body_size() < 3) {
        return false;
    }
    const RobotState measured{body.vel_body(0), body.vel_body(1), body.omega_body(2)};
    if (!finite_velocity(measured.vx, measured.vy, measured.wz)) {
        return false;
    }
    state = measured;
    return true;
}

bool RoverClient::send_velocity(float vx, float vy, float wz, float duration_s)
{
    if (!navigation_prepared_ || !finite_velocity(vx, vy, wz) ||
        !std::isfinite(duration_s) || duration_s <= 0.0f) {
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
    navigation_prepared_ = false;
    if(!client_->is_quad_wheel()){
        return false;
    }
    navigation_prepared_ = client_->wheel_loco(false);
    return navigation_prepared_;
}

bool RoverClient::stop_navigation()
{
    if (!navigation_prepared_) {
        return false;
    }

    int stop_steps = 0;
    RobotState measured;
    while (get_state(measured)) 
    {
        if (std::hypot(measured.vx, measured.vy) <= 0.1 && std::abs(measured.wz) <= 0.1) {
            navigation_prepared_ = false;
            return client_->ready(false);
        }
        if (stop_steps == 20 || !send_velocity(0.0f, 0.0f, 0.0f, 0.1)) {
            break;
        }
        ++stop_steps;
    }
    navigation_prepared_ = false;
    return false;
}

bool RoverClient::finite_velocity(float vx, float vy, float wz)
{
    return std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz);
}

}  // namespace rover_x1_control
