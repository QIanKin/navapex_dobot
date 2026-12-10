#include "rover_x1_control/rover_client.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <iostream>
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
constexpr float kCommandDurationSeconds = 0.01f;
constexpr float kLinearSpeed = 0.2f;
constexpr float kAngularSpeed = 0.2f;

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

Command commandForKey(char key, bool &quit)
{
    switch (key)
    {
    case 'w': return {kLinearSpeed, 0.0f};
    case 's': return {-kLinearSpeed, 0.0f};
    case 'a': return {0.0f, kAngularSpeed};
    case 'd': return {0.0f, -kAngularSpeed};
    case ' ':
        return {};
    case 'q':
        quit = true;
        return {};
    default:
        return {};
    }
}

bool readCommand(Command &command, bool &quit)
{
    std::array<char, 64> input{};
    bool received_input = false;
    for (;;)
    {
        const ssize_t count = read(STDIN_FILENO, input.data(), input.size());
        if (count <= 0)
            break;
        received_input = true;
        for (ssize_t i = 0; i < count; ++i)
            command = commandForKey(input[static_cast<std::size_t>(i)], quit);
    }
    if (!received_input)
        command = {};
    return received_input;
}

void reportSendTiming(double total_period, double max_period, int samples)
{
    if (samples == 0)
        return;
    std::cerr << "Send cycle mean " << total_period / samples * 1000.0
              << " ms, max " << max_period * 1000.0 << " ms over " << samples
              << " calls\n";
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
        std::cerr << "Connecting to Rover X1 at " << address << "\n";
        if (!rover.prepare_for_navigation())
        {
            std::cerr << "Could not switch Rover X1 to wheel_loco mode\n";
            return 1;
        }

        std::cerr << "W/S drive at 0.2 m/s, A/D rotate at 0.2 rad/s.\n"
                  << "No key input sends zero speed. Space sends zero. Q or Ctrl+C stops.\n";

        Clock::time_point previous_cycle{};
        Clock::time_point report_start = Clock::now();
        double total_period = 0.0;
        double max_period = 0.0;
        int samples = 0;
        bool running = true;

        while (running && !stop_requested)
        {
            const Clock::time_point cycle_start = Clock::now();
            Command command;
            bool quit = false;
            readCommand(command, quit);
            if (stop_requested)
                command = {};

            const bool sent = rover.send_velocity(command.vx, 0.0f, command.wz,
                                                  kCommandDurationSeconds);
            if (!sent)
            {
                std::cerr << "Velocity RPC failed. Stopping the keyboard loop.\n";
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

            if (std::chrono::duration<double>(Clock::now() - report_start).count() >= 1.0)
            {
                reportSendTiming(total_period, max_period, samples);
                total_period = 0.0;
                max_period = 0.0;
                samples = 0;
                report_start = Clock::now();
            }

            std::this_thread::sleep_until(cycle_start + kCommandPeriod);
        }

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
