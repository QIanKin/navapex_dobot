#pragma once

#include <memory>
#include <string>

namespace robot {
class Client;
}

namespace rover_x1_control {

struct RobotState {
    float vx = 0.0f;  // m/s
    float vy = 0.0f;  // m/s
    float wz = 0.0f;  // rad/s
};

class RoverClient {
public:
    explicit RoverClient(const std::string& address = "192.168.5.2:50051");
    ~RoverClient();

    bool get_state(RobotState& state) const;
    bool send_velocity(float vx, float vy, float wz, float duration_s);
    bool prepare_for_navigation();  //检查机型并切换到wheel_loco
    bool stop_navigation();         //循环0速直到速度接近0 

private:
    std::unique_ptr<robot::Client> client_;
    bool navigation_prepared_ = false;
    static bool finite_velocity(float vx, float vy, float wz);
};

}  // namespace rover_x1_control
