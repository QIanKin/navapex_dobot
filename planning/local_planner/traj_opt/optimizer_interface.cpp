#include "optimizer_interface.hpp"

#include "optimizer/diff_opt/include/diff/diff_optimizer.hpp"
#include "../robot_model/robot_model.hpp"

#include <filesystem>
#include <stdexcept>
#include <utility>

namespace navapex::local_planner::traj_opt
{
namespace
{
std::filesystem::path defaultConfigPath(const char *file, const char *relative)
{
    return std::filesystem::path(file).parent_path() / relative;
}
} // namespace

OptimizerInterface::OptimizerInterface(const std::string &parameter_path,
                                       const std::string &robot_model_path)
    : params_(OptimizerParams::fromJson(parameter_path.empty() ?
          defaultConfigPath(__FILE__, "config/diff.json").string() : parameter_path))
{
    const std::string model_path = robot_model_path.empty() ?
        defaultConfigPath(__FILE__, "../robot_model/config/robot.json").string() : robot_model_path;
    optimizer_ = std::make_unique<diff::DiffOptimizer>(
        params_, robot_model::RectangleModel::fromJson(model_path));
}

OptimizerInterface::OptimizerInterface(OptimizerParams params, robot_model::RectangleModel robot)
    : params_(std::move(params)),
      optimizer_(std::make_unique<diff::DiffOptimizer>(params_, std::move(robot)))
{
}

OptimizerInterface::~OptimizerInterface() = default;

OptimizerResult OptimizerInterface::optimize(const OptimizerInput &input)
{
    return optimizer_->optimize(input);
}
} // namespace navapex::local_planner::traj_opt
