#pragma once

#include "optimizer_io.hpp"
#include "params/optimizer_params.hpp"

#include <memory>
#include <string>

namespace navapex::local_planner::traj_opt
{

namespace ddr
{
class DDROptimizer;
}

// ROS-free public entry point. Construct once and pass a fresh map/state input
// to optimize() from whichever communication layer owns those data.
class OptimizerInterface
{
public:
    explicit OptimizerInterface(const std::string &parameter_path = {},
                                const std::string &robot_model_path = {});
    OptimizerInterface(OptimizerParams params, robot_model::RectangleModel robot);
    ~OptimizerInterface();

    OptimizerResult optimize(const OptimizerInput &input);
    const OptimizerParams &params() const noexcept { return params_; }

private:
    OptimizerParams params_;
    std::unique_ptr<ddr::DDROptimizer> optimizer_;
};

} // namespace navapex::local_planner::traj_opt
