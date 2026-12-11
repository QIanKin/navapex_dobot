#pragma once

#include "diff_types.hpp"
#include "../../../../params/optimizer_params.hpp"
#include "../../../../utils/poly_traj_utils.hpp"
#include "../../../../../robot_model/robot_model.hpp"

namespace navapex::local_planner::traj_opt::diff
{

class DiffOptimizer
{
public:
    DiffOptimizer(OptimizerParams params, robot_model::RectangleModel robot);

    OptimizerResult optimize(const OptimizerInput &input);
    const OptimizerParams &params() const noexcept { return params_; }

private:
    bool initializePlanning(const OptimizerInput &input);
    bool runOptimization(OptimizerResult &result);
    bool solveLbfgs(Eigen::VectorXd &variables);
    bool checkTrajectory(OptimizerResult &result);
    bool evaluateCost(Eigen::Ref<const Eigen::VectorXd> variables,
                      Eigen::Ref<Eigen::VectorXd> gradient);
    void addJerkCost(Eigen::VectorXd &time_gradient);
    void addPenaltyCosts(Eigen::VectorXd &time_gradient);
    void addSpacingCost(Eigen::VectorXd &time_gradient);
    bool decodeVariables(Eigen::Ref<const Eigen::VectorXd> variables);
    void propagateGradient(Eigen::Ref<const Eigen::VectorXd> variables,
                           Eigen::VectorXd &time_gradient,
                           Eigen::Ref<Eigen::VectorXd> gradient);
    int checkEnd() const;

    static double costFunctionCallback(void *instance, const double *variables,
                                       double *gradient, int size);
    static int progressCallback(void *instance, const double *, const double *, double,
                                double, double, double, int, int iteration, int);

    OptimizerParams params_;
    robot_model::RectangleModel robot_;
    diff::DiffPlanningState state_;
    poly_traj::MinJerkOpt<3> minco_;
};

} // namespace navapex::local_planner::traj_opt::diff
