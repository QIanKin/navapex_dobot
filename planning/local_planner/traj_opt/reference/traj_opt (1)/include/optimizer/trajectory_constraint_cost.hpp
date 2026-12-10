#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace diff_planner
{
// One trajectory-conditioned separating constraint. Parameters are generated
// from the initial trajectory + one observed cloud and held fixed during an
// inner MINCO/L-BFGS solve.
struct TrajectoryObstacleConstraint
{
  Eigen::Vector3d normal = Eigen::Vector3d::UnitX();
  Eigen::Vector3d anchor = Eigen::Vector3d::Zero();
  double margin = 0.0;
  double activation = 1.0;
};

struct TrajectoryConstraintCost
{
  double cost = 0.0;
  Eigen::Vector3d position_gradient = Eigen::Vector3d::Zero();
};

// Cost and position gradient used by Mocha3DOptimizer::obstacleGradCostP.
// Keeping this expression next to the trajectory-conditioned constraint type
// avoids accidentally substituting a different smooth penalty when the learned
// planes are wired into the existing MINCO optimizer.
inline TrajectoryConstraintCost evaluateMochaObstacleConstraint(
    const Eigen::Vector3d &position,
    const TrajectoryObstacleConstraint &constraint,
    double hard_weight, double soft_weight, double soft_clearance,
    double soft_scale = 0.05)
{
  if (!position.allFinite() || !constraint.normal.allFinite() ||
      !constraint.anchor.allFinite() || !std::isfinite(constraint.margin) ||
      constraint.margin < 0.0 || !std::isfinite(constraint.activation) ||
      constraint.activation < 0.0 || constraint.activation > 1.0 ||
      !std::isfinite(hard_weight) || hard_weight < 0.0 ||
      !std::isfinite(soft_weight) || soft_weight < 0.0 ||
      !std::isfinite(soft_clearance) || soft_clearance < 0.0 ||
      !std::isfinite(soft_scale) || soft_scale <= 0.0 ||
      std::abs(constraint.normal.norm() - 1.0) > 1e-5)
    throw std::invalid_argument("invalid MOCHA trajectory obstacle constraint");

  const double projection = constraint.normal.dot(position - constraint.anchor);
  const double hard = constraint.margin - projection;
  const double soft = soft_clearance - projection;
  const double activation = constraint.activation;
  TrajectoryConstraintCost result;
  if (hard > 0.0)
  {
    result.cost += activation * hard_weight * hard * hard * hard;
    result.position_gradient +=
        (-3.0 * activation * hard_weight * hard * hard) * constraint.normal;
  }
  if (soft > 0.0)
  {
    const double scaled = soft / soft_scale;
    const double term = std::hypot(1.0, scaled);
    result.cost += activation * soft_weight * soft_scale * soft_scale * (term - 1.0);
    result.position_gradient +=
        (-activation * soft_weight * soft / term) * constraint.normal;
  }
  return result;
}

// Smooth softplus-square prototype retained for historical finite-difference
// experiments. The original MOCHA optimizer does not use this penalty.
inline TrajectoryConstraintCost evaluateTrajectoryConstraint(
    const Eigen::Vector3d &position,
    const TrajectoryObstacleConstraint &constraint,
    double weight, double temperature)
{
  if (!position.allFinite() || !constraint.normal.allFinite() ||
      !constraint.anchor.allFinite() || !std::isfinite(constraint.margin) ||
      constraint.margin < 0.0 || !std::isfinite(constraint.activation) ||
      constraint.activation < 0.0 || constraint.activation > 1.0 ||
      !std::isfinite(weight) || weight < 0.0 ||
      !std::isfinite(temperature) || temperature <= 0.0 ||
      std::abs(constraint.normal.norm() - 1.0) > 1e-5)
    throw std::invalid_argument("invalid trajectory obstacle constraint");

  const double residual = constraint.normal.dot(position - constraint.anchor) - constraint.margin;
  const double x = -residual / temperature;
  const double softplus = std::max(0.0, x) + std::log1p(std::exp(-std::abs(x)));
  const double sigmoid = x >= 0.0 ? 1.0 / (1.0 + std::exp(-x))
                                   : std::exp(x) / (1.0 + std::exp(x));
  const double scaled_violation = temperature * softplus;
  const double scale = weight * constraint.activation;

  TrajectoryConstraintCost result;
  result.cost = scale * scaled_violation * scaled_violation;
  result.position_gradient = (-2.0 * scale * scaled_violation * sigmoid) * constraint.normal;
  return result;
}
}  // namespace diff_planner
