#include "rover_x1_control/rover_client.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <exception>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <stdexcept>
#include <thread>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace
{
using Clock = std::chrono::steady_clock;
constexpr auto kCommandPeriod = std::chrono::milliseconds(10);
constexpr auto kInputTimeout = std::chrono::milliseconds(150);
constexpr auto kStatePollPeriod = std::chrono::milliseconds(100);
constexpr auto kDisplayPeriod = std::chrono::milliseconds(500);
constexpr float kCommandDurationSeconds = 0.01f;
constexpr float kLinearSpeed = 0.5f;
constexpr float kAngularSpeed = 0.5f;

volatile std::sig_atomic_t stop_requested = 0;

void requestStop(int)
{
    stop_requested = 1;
}

class TerminalMode
{
public:
    TerminalMode()
    {
        if (!isatty(STDIN_FILENO) || tcgetattr(STDIN_FILENO, &original_) != 0)
            throw std::runtime_error("Run this program from an interactive terminal");

        termios raw = original_;
        cfmakeraw(&raw);
        raw.c_lflag |= ISIG;
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0)
            throw std::runtime_error("Could not enable raw terminal input");
        active_ = true;
    }

    ~TerminalMode()
    {
        if (active_)
            tcsetattr(STDIN_FILENO, TCSANOW, &original_);
    }

    TerminalMode(const TerminalMode &) = delete;
    TerminalMode &operator=(const TerminalMode &) = delete;

private:
    termios original_{};
    bool active_ = false;
};

struct Command
{
    float vx = 0.0f;
    float wz = 0.0f;
};

struct StateSnapshot
{
    rover_x1_control::RobotState velocity;
    Clock::time_point received;
    bool valid = false;
};

bool commandForKey(char key, Command &command, bool &quit)
{
    switch (key)
    {
    case 'w':
    case 'W':
        command = {kLinearSpeed, 0.0f};
        return true;
    case 's':
    case 'S':
        command = {-kLinearSpeed, 0.0f};
        return true;
    case 'a':
    case 'A':
        command = {0.0f, kAngularSpeed};
        return true;
    case 'd':
    case 'D':
        command = {0.0f, -kAngularSpeed};
        return true;
    case ' ':
        command = {};
        return true;
    case 'q':
    case 'Q':
        command = {};
        quit = true;
        return true;
    default:
        return false;
    }
}

bool readCommand(Command &command, bool &quit)
{
    std::array<char, 64> input{};
    bool received_command = false;
    for (;;)
    {
        const ssize_t count = read(STDIN_FILENO, input.data(), input.size());
        if (count <= 0)
            break;
        for (ssize_t i = 0; i < count; ++i)
            received_command = commandForKey(
                input[static_cast<std::size_t>(i)], command, quit) || received_command;
    }
    return received_command;
}
} // namespace

int main(int argc, char **argv)
{
    const std::string address = argc > 1 ? argv[1] : "192.168.5.2:50051";
    try
    {
        TerminalMode terminal;
        std::signal(SIGINT, requestStop);
        std::signal(SIGTERM, requestStop);

        rover_x1_control::RoverClient rover(address);
        rover_x1_control::RoverClient state_reader(address);
        std::cerr << "Connecting to Rover X1 at " << address << "\n";
        if (!rover.prepare_for_navigation())
        {
            std::cerr << "Could not switch Rover X1 to wheel_loco mode\n";
            return 1;
        }

        std::cerr << "W/S: 0.5 m/s, A/D: 0.5 rad/s. Space: zero. Q or Ctrl+C: quit.\n"
                  << "Command expires 150 ms after the last key event. "
                  << "Showing command and robot-reported body velocity.\n";

        std::mutex state_mutex;
        StateSnapshot latest_state;
        std::atomic<bool> poll_state{true};
        std::thread state_thread([&] {
            while (poll_state.load())
            {
                rover_x1_control::RobotState measured;
                const bool valid = state_reader.get_state(measured);
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    latest_state.velocity = measured;
                    latest_state.received = Clock::now();
                    latest_state.valid = valid;
                }
                std::this_thread::sleep_for(kStatePollPeriod);
            }
        });

        Command command;
        Clock::time_point last_key_event{};
        Clock::time_point previous_cycle{};
        Clock::time_point display_time = Clock::now();
        double total_period = 0.0;
        double max_period = 0.0;
        int samples = 0;
        bool running = true;

        while (running && !stop_requested)
        {
            const Clock::time_point cycle_start = Clock::now();
            bool quit = false;
            if (readCommand(command, quit))
                last_key_event = cycle_start;
            if (last_key_event == Clock::time_point{} ||
                cycle_start - last_key_event > kInputTimeout)
                command = {};
            if (stop_requested)
                command = {};

            const bool sent = rover.send_velocity(command.vx, 0.0f, command.wz,
                                                  kCommandDurationSeconds);
            if (!sent)
            {
                std::cerr << "\nVelocity RPC failed. Stopping the keyboard loop.\n";
                running = false;
            }

            if (previous_cycle != Clock::time_point{})
            {
                const double period = std::chrono::duration<double>(
                    cycle_start - previous_cycle).count();
                total_period += period;
                max_period = std::max(max_period, period);
                ++samples;
            }
            previous_cycle = cycle_start;

            if (quit)
                running = false;

            const Clock::time_point now = Clock::now();
            if (now - display_time >= kDisplayPeriod)
            {
                StateSnapshot state;
                {
                    std::lock_guard<std::mutex> lock(state_mutex);
                    state = latest_state;
                }
                std::ostringstream status;
                status << std::fixed << std::setprecision(2)
                       << "CMD vx=" << command.vx << " m/s wz=" << command.wz
                       << " rad/s | ";
                if (state.valid)
                {
                    const double age_ms = std::chrono::duration<double, std::milli>(
                        now - state.received).count();
                    status << "ROBOT vx=" << state.velocity.vx << " vy=" << state.velocity.vy
                           << " m/s wz=" << state.velocity.wz << " rad/s"
                           << " age=" << age_ms << " ms";
                }
                else
                    status << "ROBOT velocity unavailable";
                if (samples > 0)
                    status << " | send cycle mean=" << total_period / samples * 1000.0
                           << " ms max=" << max_period * 1000.0 << " ms";
                std::cerr << '\r' << std::left << std::setw(150) << status.str()
                          << std::right << std::flush;
                total_period = 0.0;
                max_period = 0.0;
                samples = 0;
                display_time = now;
            }

            std::this_thread::sleep_until(cycle_start + kCommandPeriod);
        }

        poll_state.store(false);
        if (state_thread.joinable())
            state_thread.join();
        std::cerr << '\n';

        const bool zero_sent = rover.send_velocity(0.0f, 0.0f, 0.0f,
                                                   kCommandDurationSeconds);
        const bool stopped = rover.stop_navigation();
        if (!zero_sent)
            std::cerr << "Final zero-speed command failed\n";
        if (!stopped)
            std::cerr << "Rover did not confirm a stopped state or could not leave wheel_loco mode\n";
        return zero_sent && stopped ? 0 : 1;
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
