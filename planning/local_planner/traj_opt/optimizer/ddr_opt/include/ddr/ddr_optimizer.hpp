#pragma once

#include "../../../../optimizer_io.hpp"
#include "../../../../params/optimizer_params.hpp"

namespace navapex::local_planner::traj_opt::ddr
{

class DDROptimizer
{
public:
    DDROptimizer(OptimizerParams params, robot_model::RectangleModel robot);
    OptimizerResult optimize(const OptimizerInput &input);

private:
    OptimizerParams params_;
    robot_model::RectangleModel robot_;
};

} // namespace navapex::local_planner::traj_opt::ddr
