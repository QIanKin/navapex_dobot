// Adapted from src/diff_planner/traj_opt/src/poly_traj_optimizer.cpp.
// See the repository LICENSE. Only the spatial parameterization is reduced.
#include "optimizer/mocha3d_optimizer.h"
#include "optimizer/trajectory_check_points.hpp"
#include "optimizer/trajectory_constraint_cost.hpp"
#include <cmath>
#include <iomanip>
#include <limits>

using namespace std;

#define VERBOSE_OUTPUT false
#define PRINTF_COND(STR, ...) \
  if (VERBOSE_OUTPUT)         \
  printf(STR, __VA_ARGS__)

namespace diff_planner
{
  void Mocha3DOptimizer::beginTeacherStageRecording(bool enabled)
  {
    teacher_stage_recording_ = enabled;
    teacher_stage_error_ = false;
    teacher_stage_dropped_ = 0;
    teacher_solve_id_ = teacher_inner_id_ = -1;
    teacher_stages_.clear();
    teacher_astar_segments_.clear();
    teacher_open_collision_interval_ = false;
  }

  std::vector<std::size_t> Mocha3DOptimizer::teacherPlaneCounts() const
  {
    std::vector<std::size_t> counts;
    if (teacher_stage_recording_)
    {
      counts.reserve(cps_.direction.size());
      for (const auto &row : cps_.direction)
        counts.push_back(row.size());
    }
    return counts;
  }

  void Mocha3DOptimizer::recordTeacherAStarSegment(
      const std::pair<int, int> &interval, const std::vector<Eigen::Vector3d> &path,
      const std::vector<std::size_t> &before) noexcept
  {
    if (!teacher_stage_recording_)
      return;
    try
    {
      TeacherAStarSegment segment;
      segment.entry_query = interval.first;
      segment.exit_query = interval.second;
      if (segment.entry_query < 0 || segment.entry_query >= segment.exit_query ||
          segment.exit_query >= cps_.cp_size || path.empty() ||
          before.size() != cps_.direction.size())
        throw std::runtime_error("invalid teacher A* interval");
      // The native search starts at the exit and searches toward the entry.
      segment.path.assign(path.rbegin(), path.rend());
      for (const auto &point : segment.path)
        if (!point.allFinite())
          throw std::runtime_error("nonfinite teacher A* path point");
      for (std::size_t query = 0; query < before.size(); ++query)
        for (std::size_t plane = before[query]; plane < cps_.direction[query].size(); ++plane)
          segment.plane_refs.emplace_back(query, plane);
      teacher_astar_segments_.push_back(std::move(segment));
    }
    catch (...)
    {
      teacher_stage_error_ = true;
    }
  }

  void Mocha3DOptimizer::recordTeacherStage(
      const std::string &kind, int result_code,
      const poly_traj::Trajectory &trajectory,
      const ConstraintPoints &before, const ConstraintPoints &after, double source_stamp_sec) noexcept
  {
    if (!teacher_stage_recording_)
      return;
    if (teacher_stages_.size() >= 64)
    {
      ++teacher_stage_dropped_;
      return;
    }
    try
    {
      const int pieces = trajectory.getPieceNum();
      if (pieces < 1 || cps_num_prePiece_ < 1)
        throw std::runtime_error("teacher stage lacks a valid polynomial");
      Eigen::MatrixXd points(3, pieces * cps_num_prePiece_ + 1);
      for (int i = 0; i < pieces; ++i)
      {
        const auto &piece = trajectory.getPiece(i);
        if (!std::isfinite(piece.getDuration()) || piece.getDuration() <= 0.0 ||
            !piece.getCoeffMat().allFinite())
          throw std::runtime_error("teacher stage polynomial is nonfinite");
        for (int j = 0; j < cps_num_prePiece_; ++j)
          points.col(i * cps_num_prePiece_ + j) =
              piece.getPos(piece.getDuration() * j / cps_num_prePiece_);
      }
      const auto &last = trajectory.getPiece(pieces - 1);
      points.col(points.cols() - 1) = last.getPos(last.getDuration());
      TeacherOptimizerStage stage;
      stage.kind = kind;
      stage.solve_id = teacher_solve_id_;
      stage.inner_id = teacher_inner_id_;
      stage.result_code = result_code;
      stage.stamp_sec = ros::Time::now().toSec();
      stage.source_stamp_sec = source_stamp_sec >= 0.0 ? source_stamp_sec : stage.stamp_sec;
      stage.trajectory = trajectory;
      stage.constraints_before = before;
      stage.constraints_after = after;
      if (stage.constraints_before.cp_size == 0)
        stage.constraints_before.resize_cp(points.cols());
      if (stage.constraints_before.cp_size != points.cols() ||
          stage.constraints_after.cp_size != points.cols())
        throw std::runtime_error("teacher stage query count mismatch");
      // Query locations belong to this construction-stage polynomial, not
      // the initial plan or an unrelated final optimizer callback.
      stage.constraints_before.points = points;
      stage.constraints_after.points = points;
      if (kind == "initial_constraint_build" || kind == "fine_constraint_refresh" ||
          kind == "rough_constraint_refresh")
      {
        stage.astar_segments = std::move(teacher_astar_segments_);
        stage.open_collision_interval = teacher_open_collision_interval_;
      }
      teacher_stages_.push_back(std::move(stage));
    }
    catch (...)
    {
      teacher_stage_error_ = true;
    }
  }

  // Build once per planning call, outside all L-BFGS/rebound restarts.
  void Mocha3DOptimizer::initializeNormalPlanes(
      const Eigen::MatrixXd &iniState, const Eigen::MatrixXd &finState,
      const Eigen::MatrixXd &innerPoints, const Eigen::VectorXd &times)
  {
    guide_points_ = innerPoints;
    normal1_.resize(3, innerPoints.cols());
    normal2_.resize(3, innerPoints.cols());
    jerkOpt_.generate(innerPoints, times);
    const poly_traj::Trajectory initial = jerkOpt_.getTraj();
    Eigen::MatrixXd guide(3, innerPoints.cols() + 2);
    guide.col(0) = iniState.col(0);
    guide.middleCols(1, innerPoints.cols()) = innerPoints;
    guide.col(guide.cols() - 1) = finState.col(0);
    for (int k = 0; k < innerPoints.cols(); ++k)
    {
      Eigen::Vector3d tangent = initial.getJuncVel(k + 1);
      if (tangent.squaredNorm() < 1e-12)
        tangent = guide.col(k + 2) - guide.col(k);
      if (tangent.squaredNorm() < 1e-12)
        tangent = guide.col(k + 2) - guide.col(k + 1);
      if (tangent.squaredNorm() < 1e-12)
        tangent = guide.col(k + 1) - guide.col(k);
      // A stationary/repeated guide has no preferred tangent. Choose a finite,
      // deterministic plane; never normalize a zero vector.
      if (tangent.squaredNorm() < 1e-12)
        tangent = Eigen::Vector3d::UnitX();
      tangent.normalize();
      Eigen::Index axis;
      tangent.cwiseAbs().minCoeff(&axis);
      const Eigen::Vector3d reference = Eigen::Vector3d::Unit(axis);
      normal1_.col(k) = tangent.cross(reference).normalized();
      normal2_.col(k) = tangent.cross(normal1_.col(k)).normalized();
    }
  }

  /* main planning API */
  bool Mocha3DOptimizer::optimizeTrajectory(
      const Eigen::MatrixXd &iniState, const Eigen::MatrixXd &finState,
      const Eigen::MatrixXd &initInnerPts, const Eigen::VectorXd &initT,
      double &final_cost, double time_weight_scale)
  {
    final_cost = std::numeric_limits<double>::infinity();
    const auto finite_nonnegative = [](double value) {
      return std::isfinite(value) && value >= 0.0;
    };
    if (!params_initialized_ ||
        !finite_nonnegative(wei_obs_) || !finite_nonnegative(wei_obs_soft_) ||
        !finite_nonnegative(wei_swarm_) || !finite_nonnegative(wei_feas_) ||
        !finite_nonnegative(wei_sqrvar_) || !finite_nonnegative(wei_time_) ||
        !std::isfinite(time_weight_scale) || time_weight_scale <= 0.0 ||
        !finite_nonnegative(obs_clearance_) || !finite_nonnegative(obs_clearance_soft_) ||
        !finite_nonnegative(swarm_clearance_) || !std::isfinite(max_vel_) || max_vel_ <= 0.0 ||
        !std::isfinite(max_acc_) || max_acc_ <= 0.0 ||
        !std::isfinite(max_jer_) || max_jer_ <= 0.0 ||
        !finite_nonnegative(vel_tolerance_) || !finite_nonnegative(acc_tolerance_))
    {
      ROS_ERROR("MOCHA optimizer parameters are unset, nonfinite, or outside their valid ranges");
      return false;
    }
    if (obs_clearance_soft_ < obs_clearance_)
    {
      ROS_ERROR("MOCHA soft obstacle clearance must not be smaller than the hard clearance");
      return false;
    }
    // Diff-Planner's initialization uses at least two pieces. Its MINCO
    // single-piece shortcut does not initialize the adjoint factorization.
    if (initT.size() < 2 || initInnerPts.rows() != 3 ||
        initInnerPts.cols() != initT.size() - 1 ||
        iniState.rows() != 3 || iniState.cols() != 3 ||
        finState.rows() != 3 || finState.cols() != 3 ||
        !iniState.allFinite() || !finState.allFinite() ||
        !initInnerPts.allFinite() || !initT.allFinite() ||
        (initT.array() <= 0.0).any() || (!mapless_mode_ && !grid_map_) || !swarm_trajs_ ||
        cps_num_prePiece_ <= 0 ||
        cps_.cp_size != cps_.points.cols() ||
        cps_.points.rows() != 3 || !cps_.points.allFinite() ||
        cps_.points.cols() != initT.size() * cps_num_prePiece_ + 1 ||
        cps_.base_point.size() != static_cast<size_t>(cps_.points.cols()) ||
        cps_.direction.size() != static_cast<size_t>(cps_.points.cols()))
    {
      ROS_ERROR("Invalid NMC input or missing environment / initial constraint setup");
      return false;
    }

    for (std::size_t i = 0; i < cps_.direction.size(); ++i)
    {
      if (cps_.direction[i].size() != cps_.base_point[i].size())
      {
        ROS_ERROR("MOCHA plane anchor/direction count mismatch at query %zu", i);
        return false;
      }
      for (std::size_t j = 0; j < cps_.direction[i].size(); ++j)
      {
        const Eigen::Vector3d &normal = cps_.direction[i][j];
        const Eigen::Vector3d &anchor = cps_.base_point[i][j];
        if (!normal.allFinite() || !anchor.allFinite() ||
            std::abs(normal.norm() - 1.0) > 1e-5)
        {
          ROS_ERROR("Invalid MOCHA plane at query %zu slot %zu", i, j);
          return false;
        }
      }
    }

    // Preparision 1: Some mise params
    time_weight_scale_ = time_weight_scale;
    ros::Time t0 = ros::Time::now(), t1, t2;
    int restart_nums = 0, rebound_times = 0;
    bool flag_force_return, flag_still_unsafe, flag_success, flag_swarm_too_close;
    multitopology_data_.initial_obstacles_avoided = false;
    wei_swarm_mod_ = wei_swarm_;

    // Preparision 2: Trajectory related params
    t_now_ = ros::Time::now().toSec();
    piece_num_ = initT.size();
    jerkOpt_.reset(iniState, finState, piece_num_);
    initializeNormalPlanes(iniState, finState, initInnerPts, initT);
    if (teacher_stage_recording_)
    {
      ++teacher_solve_id_;
      teacher_inner_id_ = -1;
    }
    const int spatial_dim = 2 * (piece_num_ - 1);
    variable_num_ = spatial_dim + piece_num_;
    // Zero normal displacement exactly reproduces the supplied MINCO knots.
    Eigen::VectorXd x_init = Eigen::VectorXd::Zero(variable_num_);
    Eigen::Map<Eigen::VectorXd> Vt(x_init.data() + spatial_dim, initT.size());
    RealT2VirtualT(initT, Vt);
    min_ellip_dist2_.resize(swarm_trajs_->size());

    // Preparision 3: LBFGS related params
    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
    lbfgs_params.mem_size = 16;
    lbfgs_params.max_iterations = 200;
    lbfgs_params.min_step = 1e-32;
    // lbfgs_params.abs_curv_cond = 0;
    lbfgs_params.past = 3;
    lbfgs_params.delta = 1.0e-2;
    do
    {
      if (teacher_stage_recording_)
      {
        ++teacher_inner_id_;
        Eigen::Map<const Eigen::Matrix<double, 2, Eigen::Dynamic>>
            lambda_start(x_init.data(), 2, piece_num_ - 1);
        Eigen::MatrixXd stage_points = guide_points_;
        for (int k = 0; k < piece_num_ - 1; ++k)
          stage_points.col(k) += normal1_.col(k) * lambda_start(0, k) +
                                 normal2_.col(k) * lambda_start(1, k);
        Eigen::Map<const Eigen::VectorXd> virtual_times(x_init.data() + spatial_dim, piece_num_);
        Eigen::VectorXd stage_times(piece_num_);
        VirtualT2RealT(virtual_times, stage_times);
        poly_traj::MinJerkOpt stage_input;
        stage_input.reset(iniState, finState, piece_num_);
        stage_input.generate(stage_points, stage_times);
        recordTeacherStage("inner_solve_start", 0, stage_input.getTraj(), cps_, cps_);
      }
      /* ---------- prepare ---------- */
      iter_num_ = 0;
      flag_force_return = false;
      force_stop_type_ = DONT_STOP;
      flag_still_unsafe = false;
      flag_success = false;
      flag_swarm_too_close = false;

      /* ---------- optimize ---------- */
      t1 = ros::Time::now();
      int result = lbfgs::LBFGSERR_UNKNOWNERROR;
      try
      {
        result = lbfgs::lbfgs_optimize(
            variable_num_,
            x_init.data(),
            &final_cost,
            Mocha3DOptimizer::costFunctionCallback,
            NULL,
            Mocha3DOptimizer::earlyExitCallback,
            this,
            &lbfgs_params);
      }
      catch (const std::exception &error)
      {
        force_stop_type_ = STOP_FOR_ERROR;
        final_cost = std::numeric_limits<double>::infinity();
        ROS_ERROR("MOCHA objective evaluation aborted: %s", error.what());
      }
      catch (...)
      {
        force_stop_type_ = STOP_FOR_ERROR;
        final_cost = std::numeric_limits<double>::infinity();
        ROS_ERROR("MOCHA objective evaluation aborted by an unknown exception");
      }

      t2 = ros::Time::now();
      if (teacher_stage_recording_)
        recordTeacherStage("inner_lbfgs_return", result, jerkOpt_.getTraj(), cps_, cps_);
      double time_ms = (t2 - t1).toSec() * 1000;
      double total_time_ms = (t2 - t0).toSec() * 1000;

      const bool lbfgs_terminated_normally =
          result == lbfgs::LBFGS_CONVERGENCE ||
          result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
          result == lbfgs::LBFGS_ALREADY_MINIMIZED ||
          result == lbfgs::LBFGS_STOP;
      if (!lbfgs_terminated_normally)
      {
        ROS_WARN_THROTTLE(1.0,
                          "MOCHA L-BFGS returned code=%d (%s), stop_type=%d iter=%d cost=%.6g elapsed=%.1fms",
                          result, lbfgs::lbfgs_strerror(result), static_cast<int>(force_stop_type_),
                          iter_num_, final_cost, time_ms);
      }

      /* ---------- get result and check collision ---------- */
      if (lbfgs_terminated_normally)
      {
        flag_force_return = false;

        /* double check: fine collision check */
        std::vector<std::pair<int, int>> segments_nouse;
        for (size_t i = 0; i < swarm_trajs_->size(); ++i)
        {
          flag_swarm_too_close |= min_ellip_dist2_[i] < pow((swarm_clearance_ + swarm_trajs_->at(i).des_clearance) * 1.25, 2);
        }
        if (!flag_swarm_too_close)
        {
          if (!checkDynamicFeasibility(jerkOpt_))
          {
            // If infeasible, flag for another optimization attempt
            flag_still_unsafe = true;
            restart_nums++;
            ROS_WARN_THROTTLE(1.0, "MOCHA converged but dynamic feasibility failed; retry=%d/3",
                              restart_nums);
            PRINTF_COND("\033[32miter=%d,time(ms)=%5.3f, Dynamic feasibility failed, keep optimizing\n\033[0m", iter_num_, time_ms);
          }
          else if (finelyCheckAndSetConstraintPoints(segments_nouse, jerkOpt_, false) == CHK_RET::OBS_FREE)
          {

            flag_success = true;
            PRINTF_COND("\033[32miter=%d,time(ms)=%5.3f,total_t(ms)=%5.3f,cost=%5.3f\n\033[0m", iter_num_, time_ms, total_time_ms, final_cost);
          }
          else
          {
            // A not-blank return value means collision to obstales
            flag_still_unsafe = true;
            restart_nums++;
            PRINTF_COND("\033[32miter=%d,time(ms)=%5.3f, fine check collided, keep optimizing\n\033[0m", iter_num_, time_ms);
          }
        }
        else
        {
          PRINTF_COND("Swarm clearance not satisfied, keep optimizing. iter=%d,time(ms)=%5.3f, wei_swarm_mod_=%f\n", iter_num_, time_ms, wei_swarm_mod_);
          flag_still_unsafe = true;
          restart_nums++;
          wei_swarm_mod_ *= 2;
        }
      }
      else if (result == lbfgs::LBFGSERR_CANCELED && force_stop_type_ == STOP_FOR_ERROR)
      {
        flag_force_return = false;
        ROS_ERROR("MOCHA solver stopped because an objective evaluation was invalid");
      }
      else if (result == lbfgs::LBFGSERR_CANCELED)
      {
        flag_force_return = true;
        rebound_times++;
        PRINTF_COND("iter=%d, time(ms)=%f, rebound\n", iter_num_, time_ms);
      }
      else
      {
        PRINTF_COND("iter=%d, time(ms)=%f, error\n", iter_num_, time_ms);
        ROS_WARN_COND(VERBOSE_OUTPUT, "Solver error. Return = %d, %s. Skip this planning.", result, lbfgs::lbfgs_strerror(result));
      }

    } while ((flag_still_unsafe && restart_nums < 3) ||
             (flag_force_return && force_stop_type_ == STOP_FOR_REBOUND && rebound_times <= 20));

    if (teacher_stage_recording_)
      recordTeacherStage("optimize_return", flag_success ? 1 : 0, jerkOpt_.getTraj(), cps_, cps_);
    return flag_success;
  }
  bool Mocha3DOptimizer::checkDynamicFeasibility(const poly_traj::MinJerkOpt &pt_data)
  {
    poly_traj::Trajectory traj = pt_data.getTraj();
    Eigen::VectorXd durations = traj.getDurations();
    const double RES = mapless_mode_ ? mapless_sample_step_m_ : grid_map_->getResolution();
    double t_step = min(RES / max_vel_, durations.minCoeff() / max(cps_num_prePiece_, 1) / 1.5);
    double traj_duration = traj.getTotalDuration();

    // Iterate through the trajectory duration with the specified time step
    for (double t = 0.0; t < traj_duration; t += t_step)
    {
      // Check velocity constraint
      Eigen::Vector3d vel = traj.getVel(t);
      if (vel.norm() > max_vel_+ vel_tolerance_)
      {
        ROS_WARN_STREAM("Dynamic feasibility check failed: velocity limit exceeded at t="
                        << t << ", |v|=" << vel.norm() << " > " << max_vel_ + 1.0);
        return false; // Violation found
      }

      // Check acceleration constraint
      Eigen::Vector3d acc = traj.getAcc(t);
      if (acc.norm() > max_acc_ + acc_tolerance_)
      {
        ROS_WARN_STREAM("Dynamic feasibility check failed: acceleration limit exceeded at t="
                        << t << ", |a|=" << acc.norm() << " > " << max_acc_ + 1.0);
        return false; // Violation found
      }
    }

    // Check the very last point
    Eigen::Vector3d vel_end = traj.getVel(traj_duration);
    if (vel_end.norm() > max_vel_ + vel_tolerance_)
    {
      ROS_WARN_STREAM("Dynamic feasibility check failed: velocity limit exceeded at the end of trajectory.");
      return false;
    }
    Eigen::Vector3d acc_end = traj.getAcc(traj_duration);
    if (acc_end.norm() > max_acc_ + acc_tolerance_)
    {
      ROS_WARN_STREAM("Dynamic feasibility check failed: acceleration limit exceeded at the end of trajectory.");
      return false;
    }

    return true; // Trajectory is feasible
  }
  bool Mocha3DOptimizer::computePointsToCheck(
      poly_traj::Trajectory &traj,
      int id_cps_end, PtsChk_t &pts_check)
  {
    pts_check.clear();
    if ((!mapless_mode_ && !grid_map_) || cps_num_prePiece_ <= 0 || id_cps_end <= 0 ||
        !std::isfinite(max_vel_) || max_vel_ <= 0.0)
    {
      ROS_ERROR("Invalid trajectory-check configuration");
      return false;
    }
    const Eigen::VectorXd durations = traj.getDurations();
    const double resolution = mapless_mode_ ? mapless_sample_step_m_ : grid_map_->getResolution();
    if (durations.size() <= 0 || !durations.allFinite() ||
        (durations.array() <= 0.0).any() || !std::isfinite(resolution) || resolution <= 0.0 ||
        static_cast<long long>(id_cps_end) >
            static_cast<long long>(cps_num_prePiece_) * durations.size())
    {
      ROS_ERROR("Invalid trajectory-check dimensions, durations, or map resolution");
      return false;
    }
    pts_check.resize(id_cps_end);
    const double RES = resolution, RES_2 = RES / 2;
    Eigen::VectorXd t_seg_start(durations.size() + 1);
    t_seg_start(0) = 0;
    for (int i = 0; i < durations.size(); ++i)
      t_seg_start(i + 1) = t_seg_start(i) + durations(i);
    const double DURATION = durations.sum();
    if (!std::isfinite(DURATION))
    {
      ROS_ERROR("Invalid total trajectory duration");
      return false;
    }
    double t = 0.0, t_step = min(RES / max_vel_, durations.minCoeff() / max(cps_num_prePiece_, 1) / 1.5);
    if (!std::isfinite(t_step) || t_step <= 0.0)
    {
      ROS_ERROR("Invalid trajectory-check time step");
      pts_check.clear();
      return false;
    }
    Eigen::Vector3d pt_last = traj.getPos(0.0);
    if (!pt_last.allFinite())
    {
      ROS_ERROR("Trajectory has a nonfinite starting position");
      pts_check.clear();
      return false;
    }
    // pts_check[0].push_back(pt_last);
    int id_cps_curr = 0, id_piece_curr = 0;

    while (true)
    {
      if (t > DURATION)
      {
        if (touch_goal_ && hasCompleteFiniteCheckPointGroups(
                               pts_check, static_cast<std::size_t>(id_cps_end), DURATION))
        {
          return true;
        }
        else
        {
          ROS_ERROR("Incomplete trajectory-check groups at duration boundary. touch_goal_=%d, expected=%d, actual=%d",
                    touch_goal_, id_cps_end, static_cast<int>(pts_check.size()));
          pts_check.clear();
          return false;
        }
      }

      if (id_piece_curr < 0 || id_piece_curr >= durations.size() ||
          id_cps_curr < 0 || id_cps_curr >= id_cps_end)
      {
        ROS_ERROR("Trajectory-check interval index is outside its configured range");
        pts_check.clear();
        return false;
      }
      const double next_t_stp = t_seg_start(id_piece_curr) + durations(id_piece_curr) / cps_num_prePiece_ * ((id_cps_curr + 1) - cps_num_prePiece_ * id_piece_curr);
      if (!std::isfinite(next_t_stp))
      {
        ROS_ERROR("Nonfinite trajectory-check boundary time");
        pts_check.clear();
        return false;
      }
      if (t >= next_t_stp)
      {
        if (id_cps_curr + 1 >= cps_num_prePiece_ * (id_piece_curr + 1))
        {
          ++id_piece_curr;
        }
        if (++id_cps_curr >= id_cps_end)
        {
          break;
        }
      }

      Eigen::Vector3d pt = traj.getPos(t);
      if (!pt.allFinite())
      {
        ROS_ERROR("Trajectory has a nonfinite sampled position at t=%.9f", t);
        pts_check.clear();
        return false;
      }
      if (t < 1e-5 || pts_check[id_cps_curr].size() == 0 || (pt - pt_last).cwiseAbs().maxCoeff() > RES_2)
      {
        pts_check[id_cps_curr].emplace_back(std::pair<double, Eigen::Vector3d>(t, pt));
        pt_last = pt;
      }

      const double next_t = t + t_step;
      if (!std::isfinite(next_t) || next_t <= t)
      {
        ROS_ERROR("Trajectory-check time failed to advance");
        pts_check.clear();
        return false;
      }
      t = next_t;
    }

    if (!hasCompleteFiniteCheckPointGroups(
            pts_check, static_cast<std::size_t>(id_cps_end), DURATION))
    {
      ROS_ERROR("Trajectory-check sampling ended with missing or invalid interval groups");
      pts_check.clear();
      return false;
    }
    return true;
  }

  /* check collision and set {p,v} pairs to constrain points */
  Mocha3DOptimizer::CHK_RET Mocha3DOptimizer::finelyCheckAndSetConstraintPoints(
      std::vector<std::pair<int, int>> &segments,
      const poly_traj::MinJerkOpt &pt_data,
      const bool flag_first_init /*= true*/)
  {
    if (!teacher_stage_recording_)
      return finelyCheckAndSetConstraintPointsImpl(segments, pt_data, flag_first_init);
    teacher_astar_segments_.clear();
    teacher_open_collision_interval_ = false;
    ConstraintPoints before;
    const double source_stamp_sec = ros::Time::now().toSec();
    if (!flag_first_init)
      before = cps_;
    const auto result = finelyCheckAndSetConstraintPointsImpl(segments, pt_data, flag_first_init);
    recordTeacherStage(flag_first_init ? "initial_constraint_build" : "fine_constraint_refresh",
                       static_cast<int>(result), pt_data.getTraj(), before, cps_, source_stamp_sec);
    return result;
  }

  Mocha3DOptimizer::CHK_RET Mocha3DOptimizer::finelyCheckAndSetConstraintPointsImpl(
      std::vector<std::pair<int, int>> &segments,
      const poly_traj::MinJerkOpt &pt_data, const bool flag_first_init)
  {

    // In mapless operation the manager installs fixed learned planes before
    // optimization and independently checks the resulting trajectory against
    // the current sensor snapshot. Never synthesize a free-space result for
    // the initial path, and never run GridMap/A* rebound here.
    if (mapless_mode_)
    {
      if (flag_first_init || cps_.cp_size <= 0 || cps_.points.rows() != 3 ||
          cps_.points.cols() != cps_.cp_size || !cps_.points.allFinite())
        return CHK_RET::ERR;
      segments.clear();
      return CHK_RET::OBS_FREE;
    }

    Eigen::MatrixXd init_points = pt_data.getInitConstraintPoints(cps_num_prePiece_);
    poly_traj::Trajectory traj = pt_data.getTraj();

    if (flag_first_init)
    {
      cps_.resize_cp(init_points.cols());
      cps_.points = init_points;
    }

    /*** Segment the initial trajectory according to obstacles ***/
    vector<std::pair<int, int>> segment_ids;
    constexpr int ENOUGH_INTERVAL = 2;
    int in_id = -1, out_id = -1;
    int same_occ_state_times = ENOUGH_INTERVAL + 1;
    bool occ, last_occ = false;
    bool flag_got_start = false, flag_got_end = false, flag_got_end_maybe = false;
    int i_end = ConstraintPoints::two_thirds_id(init_points, touch_goal_); // only check closed 2/3 points.

    PtsChk_t pts_check;
    if (!computePointsToCheck(traj, i_end, pts_check))
    {
      return CHK_RET::ERR;
    }

    for (int i = 0; i < i_end; ++i)
    {
      for (size_t j = 0; j < pts_check[i].size(); ++j)
      {
        occ = grid_map_->getInflateOccupancy(pts_check[i][j].second);

        if (occ && !last_occ)
        {
          if (same_occ_state_times > ENOUGH_INTERVAL || i == 0)
          {
            in_id = i;
            flag_got_start = true;
          }
          same_occ_state_times = 0;
          flag_got_end_maybe = false; // terminate in advance
        }
        else if (!occ && last_occ)
        {
          out_id = i + 1;
          flag_got_end_maybe = true;
          same_occ_state_times = 0;
        }
        else
        {
          ++same_occ_state_times;
        }

        if (flag_got_end_maybe && (same_occ_state_times > ENOUGH_INTERVAL || (i == i_end - 1)))
        {
          flag_got_end_maybe = false;
          flag_got_end = true;
        }

        last_occ = occ;

        if (flag_got_start && flag_got_end)
        {
          flag_got_start = false;
          flag_got_end = false;
          if (in_id < 0 || out_id < 0)
          {
            ROS_ERROR("Should not happen! in_id=%d, out_id=%d", in_id, out_id);
            return CHK_RET::ERR;
          }
          segment_ids.push_back(std::pair<int, int>(in_id, out_id));
        }
      }
    }

    if (teacher_stage_recording_)
      teacher_open_collision_interval_ = flag_got_start;

    /* Collision free and return in advance */
    if (segment_ids.size() == 0)
    {
      return CHK_RET::OBS_FREE;
    }

    /*** a star search ***/
    vector<vector<Eigen::Vector3d>> a_star_pathes;
    for (size_t i = 0; i < segment_ids.size(); ++i)
    {
      // Search from back to head
      Eigen::Vector3d in(init_points.col(segment_ids[i].second)), out(init_points.col(segment_ids[i].first));
      ASTAR_RET ret = a_star_->AstarSearch(grid_map_->getResolution(), in, out);
      if (ret == ASTAR_RET::SUCCESS)
      {
        a_star_pathes.push_back(a_star_->getPath());
      }
      else if (ret == ASTAR_RET::SEARCH_ERR && i + 1 < segment_ids.size()) // connect the next segment
      {
        segment_ids[i].second = segment_ids[i + 1].second;
        segment_ids.erase(segment_ids.begin() + i + 1);
        --i;
        ROS_WARN("A corner case 2, I have never exeam it.");
      }
      else
      {
        ROS_WARN_COND(VERBOSE_OUTPUT, "A-star error, force return!");
        ROS_WARN("finelyCheck A-star error, force return!");
        return CHK_RET::ERR;
      }
    }

    /*** calculate bounds ***/
    int id_low_bound, id_up_bound;
    vector<std::pair<int, int>> bounds(segment_ids.size());
    for (size_t i = 0; i < segment_ids.size(); i++)
    {

      if (i == 0) // first segment
      {
        id_low_bound = 1;
        if (segment_ids.size() > 1)
        {
          id_up_bound = (int)(((segment_ids[0].second + segment_ids[1].first) - 1.0f) / 2); // id_up_bound : -1.0f fix()
        }
        else
        {
          id_up_bound = init_points.cols() - 2;
        }
      }
      else if (i == segment_ids.size() - 1) // last segment, i != 0 here
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = init_points.cols() - 2;
      }
      else
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = (int)(((segment_ids[i].second + segment_ids[i + 1].first) - 1.0f) / 2);  // id_up_bound : -1.0f fix()
      }

      bounds[i] = std::pair<int, int>(id_low_bound, id_up_bound);
    }

    /*** Adjust segment length ***/
    vector<std::pair<int, int>> adjusted_segment_ids(segment_ids.size());
    constexpr double MINIMUM_PERCENT = 0.0; // Each segment is guaranteed to have sufficient points to generate sufficient force
    int minimum_points = round(init_points.cols() * MINIMUM_PERCENT), num_points;
    for (size_t i = 0; i < segment_ids.size(); i++)
    {
      /*** Adjust segment length ***/
      num_points = segment_ids[i].second - segment_ids[i].first + 1;
      if (num_points < minimum_points)
      {
        double add_points_each_side = (int)(((minimum_points - num_points) + 1.0f) / 2);

        adjusted_segment_ids[i].first = segment_ids[i].first - add_points_each_side >= bounds[i].first
                                            ? segment_ids[i].first - add_points_each_side
                                            : bounds[i].first;

        adjusted_segment_ids[i].second = segment_ids[i].second + add_points_each_side <= bounds[i].second
                                             ? segment_ids[i].second + add_points_each_side
                                             : bounds[i].second;
      }
      else
      {
        adjusted_segment_ids[i].first = segment_ids[i].first;
        adjusted_segment_ids[i].second = segment_ids[i].second;
      }
    }

    for (size_t i = 1; i < adjusted_segment_ids.size(); i++) // Avoid overlap
    {
      if (adjusted_segment_ids[i - 1].second >= adjusted_segment_ids[i].first)
      {
        double middle = (double)(adjusted_segment_ids[i - 1].second + adjusted_segment_ids[i].first) / 2.0;
        adjusted_segment_ids[i - 1].second = static_cast<int>(middle - 0.1);
        adjusted_segment_ids[i].first = static_cast<int>(middle + 1.1);
      }
    }

    // Used for return
    vector<std::pair<int, int>> final_segment_ids;

    /*** Assign data to each segment ***/
    for (size_t i = 0; i < segment_ids.size(); i++)
    {
      const auto teacher_counts = teacherPlaneCounts();
      // step 1
      for (int j = adjusted_segment_ids[i].first; j <= adjusted_segment_ids[i].second; ++j)
        cps_.flag_temp[j] = false;

      // step 2
      int got_intersection_id = -1;
      for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j)
      {
        Eigen::Vector3d ctrl_pts_law(init_points.col(j + 1) - init_points.col(j - 1)), intersection_point;
        int Astar_id = a_star_pathes[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
        double val = (a_star_pathes[i][Astar_id] - init_points.col(j)).dot(ctrl_pts_law), init_val = val;
        while (true)
        {

          last_Astar_id = Astar_id;

          if (val >= 0)
          {
            ++Astar_id; // Previous Astar search from back to head
            if (Astar_id >= (int)a_star_pathes[i].size())
            {
              break;
            }
          }
          else
          {
            --Astar_id;
            if (Astar_id < 0)
            {
              break;
            }
          }

          val = (a_star_pathes[i][Astar_id] - init_points.col(j)).dot(ctrl_pts_law);

          if (val * init_val <= 0 && (abs(val) > 0 || abs(init_val) > 0)) // val = init_val = 0.0 is not allowed
          {
            intersection_point =
                a_star_pathes[i][Astar_id] +
                ((a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id]) *
                 (ctrl_pts_law.dot(init_points.col(j) - a_star_pathes[i][Astar_id]) / ctrl_pts_law.dot(a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id])) // = t
                );

            got_intersection_id = j;
            break;
          }
        }

        if (got_intersection_id >= 0)
        {
          double length = (intersection_point - init_points.col(j)).norm();
          if (length > 1e-5)
          {
            cps_.flag_temp[j] = true;
            for (double a = length; a >= 0.0; a -= grid_map_->getResolution())
            {
              bool occ = grid_map_->getInflateOccupancy((a / length) * intersection_point + (1 - a / length) * init_points.col(j));

              if (occ || a < grid_map_->getResolution())
              {
                if (occ)
                  a += grid_map_->getResolution();
                cps_.base_point[j].push_back((a / length) * intersection_point + (1 - a / length) * init_points.col(j));
                cps_.direction[j].push_back((intersection_point - init_points.col(j)).normalized());
                break;
              }
            }
          }
          else
          {
            got_intersection_id = -1;
          }
        }
      }

      /* Corner case: the segment length is too short. Here the control points may outside the A* path, leading to opposite gradient direction. So I have to take special care of it */
      if (segment_ids[i].second - segment_ids[i].first == 1)
      {
        Eigen::Vector3d ctrl_pts_law(init_points.col(segment_ids[i].second) - init_points.col(segment_ids[i].first)), intersection_point;
        Eigen::Vector3d middle_point = (init_points.col(segment_ids[i].second) + init_points.col(segment_ids[i].first)) / 2;
        int Astar_id = a_star_pathes[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
        double val = (a_star_pathes[i][Astar_id] - middle_point).dot(ctrl_pts_law), init_val = val;
        while (true)
        {

          last_Astar_id = Astar_id;

          if (val >= 0)
          {
            ++Astar_id; // Previous Astar search from back to head
            if (Astar_id >= (int)a_star_pathes[i].size())
            {
              break;
            }
          }
          else
          {
            --Astar_id;
            if (Astar_id < 0)
            {
              break;
            }
          }

          val = (a_star_pathes[i][Astar_id] - middle_point).dot(ctrl_pts_law);

          if (val * init_val <= 0 && (abs(val) > 0 || abs(init_val) > 0)) // val = init_val = 0.0 is not allowed
          {
            intersection_point =
                a_star_pathes[i][Astar_id] +
                ((a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id]) *
                 (ctrl_pts_law.dot(middle_point - a_star_pathes[i][Astar_id]) / ctrl_pts_law.dot(a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id])) // = t
                );

            if ((intersection_point - middle_point).norm() > 0.01) // 1cm.
            {
              cps_.flag_temp[segment_ids[i].first] = true;
              cps_.base_point[segment_ids[i].first].push_back(init_points.col(segment_ids[i].first));
              cps_.direction[segment_ids[i].first].push_back((intersection_point - middle_point).normalized());

              got_intersection_id = segment_ids[i].first;
            }
            break;
          }
        }
      }

      //step 3
      if (got_intersection_id >= 0)
      {
        for (int j = got_intersection_id + 1; j <= adjusted_segment_ids[i].second; ++j)
          if (!cps_.flag_temp[j])
          {
            cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
            cps_.direction[j].push_back(cps_.direction[j - 1].back());
          }

        for (int j = got_intersection_id - 1; j >= adjusted_segment_ids[i].first; --j)
          if (!cps_.flag_temp[j])
          {
            cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
            cps_.direction[j].push_back(cps_.direction[j + 1].back());
          }

        final_segment_ids.push_back(adjusted_segment_ids[i]);
      }
      else
      {
        // Just ignore, it does not matter ^_^.
        // ROS_ERROR("Failed to generate direction! segment_id=%d", i);
      }
      recordTeacherAStarSegment(segment_ids[i], a_star_pathes[i], teacher_counts);
    }

    segments = final_segment_ids;
    return CHK_RET::FINISH;
  }

  bool Mocha3DOptimizer::roughlyCheckConstraintPoints(void)
  {
    if (!teacher_stage_recording_)
      return roughlyCheckConstraintPointsImpl();
    teacher_astar_segments_.clear();
    teacher_open_collision_interval_ = false;
    const ConstraintPoints before = cps_;
    const double source_stamp_sec = ros::Time::now().toSec();
    const auto result = roughlyCheckConstraintPointsImpl();
    if (result || force_stop_type_ == STOP_FOR_ERROR)
      recordTeacherStage("rough_constraint_refresh", result ? 1 : 0,
                         jerkOpt_.getTraj(), before, cps_, source_stamp_sec);
    return result;
  }

  bool Mocha3DOptimizer::roughlyCheckConstraintPointsImpl(void)
  {
    if (mapless_mode_)
      return false;

    // int end_idx = cps_.cp_size - 1;

    /*** Check and segment the initial trajectory according to obstacles ***/
    int in_id, out_id;
    vector<std::pair<int, int>> segment_ids;
    bool flag_new_obs_valid = false;
    int i_end = ConstraintPoints::two_thirds_id(cps_.points, touch_goal_); // only check closed 2/3 points.
    for (int i = 1; i <= i_end; ++i)
    {

      bool occ = grid_map_->getInflateOccupancy(cps_.points.col(i));

      /*** check if the new collision will be valid ***/
      if (occ)
      {
        for (size_t k = 0; k < cps_.direction[i].size(); ++k)
        {
          if ((cps_.points.col(i) - cps_.base_point[i][k]).dot(cps_.direction[i][k]) < 1 * grid_map_->getResolution()) // current point is outside all the collision_points.
          {
            occ = false;
            break;
          }
        }
      }

      if (occ)
      {
        flag_new_obs_valid = true;

        int j;
        for (j = i - 1; j >= 0; --j)
        {
          occ = grid_map_->getInflateOccupancy(cps_.points.col(j));
          if (!occ)
          {
            in_id = j;
            break;
          }
        }
        if (j < 0) // fail to get the obs free point
        {
          ROS_ERROR("The drone is in obstacle. It means a crash in real-world.");
          in_id = 0;
        }

        for (j = i + 1; j < cps_.cp_size; ++j)
        {
          occ = grid_map_->getInflateOccupancy(cps_.points.col(j));

          if (!occ)
          {
            out_id = j;
            break;
          }
        }
        if (j >= cps_.cp_size) // fail to get the obs free point
        {
          if (teacher_stage_recording_)
            teacher_open_collision_interval_ = true;
          ROS_WARN("Local target in collision, skip this planning.");

          force_stop_type_ = STOP_FOR_ERROR;
          return false;
        }

        i = j + 1;

        segment_ids.push_back(std::pair<int, int>(in_id, out_id));
      }
    }

    if (flag_new_obs_valid)
    {
      vector<vector<Eigen::Vector3d>> a_star_pathes;
      for (size_t i = 0; i < segment_ids.size(); ++i)
      {
        /*** a star search ***/
        Eigen::Vector3d in(cps_.points.col(segment_ids[i].second)), out(cps_.points.col(segment_ids[i].first));
        ASTAR_RET ret = a_star_->AstarSearch(/*(in-out).norm()/10+0.05*/ grid_map_->getResolution(), in, out);
        if (ret == ASTAR_RET::SUCCESS)
        {
          a_star_pathes.push_back(a_star_->getPath());
        }
        else if (ret == ASTAR_RET::SEARCH_ERR && i + 1 < segment_ids.size()) // connect the next segment
        {
          segment_ids[i].second = segment_ids[i + 1].second;
          segment_ids.erase(segment_ids.begin() + i + 1);
          --i;
          ROS_WARN("A corner case 2, I have never exeam it.");
        }
        else
        {
          ROS_ERROR_COND(VERBOSE_OUTPUT, "A-star error");
          segment_ids.erase(segment_ids.begin() + i);
          --i;
        }
      }

      for (size_t i = 1; i < segment_ids.size(); i++) // Avoid overlap
      {
        if (segment_ids[i - 1].second >= segment_ids[i].first)
        {
          double middle = (double)(segment_ids[i - 1].second + segment_ids[i].first) / 2.0;
          segment_ids[i - 1].second = static_cast<int>(middle - 0.1);
          segment_ids[i].first = static_cast<int>(middle + 1.1);
        }
      }

      /*** Assign parameters to each segment ***/
      for (size_t i = 0; i < segment_ids.size(); ++i)
      {
        const auto teacher_counts = teacherPlaneCounts();
        // step 1
        for (int j = segment_ids[i].first; j <= segment_ids[i].second; ++j)
          cps_.flag_temp[j] = false;

        // step 2
        int got_intersection_id = -1;
        for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j)
        {
          Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)), intersection_point;
          int Astar_id = a_star_pathes[i].size() / 2, last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
          double val = (a_star_pathes[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law), init_val = val;
          while (true)
          {

            last_Astar_id = Astar_id;

            if (val >= 0)
            {
              ++Astar_id; // Previous Astar search from back to head
              if (Astar_id >= (int)a_star_pathes[i].size())
              {
                break;
              }
            }
            else
            {
              --Astar_id;
              if (Astar_id < 0)
              {
                break;
              }
            }

            val = (a_star_pathes[i][Astar_id] - cps_.points.col(j)).dot(ctrl_pts_law);

            if (val * init_val <= 0 && (abs(val) > 0 || abs(init_val) > 0)) // val = init_val = 0.0 is not allowed
            {
              intersection_point =
                  a_star_pathes[i][Astar_id] +
                  ((a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id]) *
                   (ctrl_pts_law.dot(cps_.points.col(j) - a_star_pathes[i][Astar_id]) / ctrl_pts_law.dot(a_star_pathes[i][Astar_id] - a_star_pathes[i][last_Astar_id])) // = t
                  );

              got_intersection_id = j;
              break;
            }
          }

          if (got_intersection_id >= 0)
          {
            double length = (intersection_point - cps_.points.col(j)).norm();
            if (length > 1e-5)
            {
              cps_.flag_temp[j] = true;
              for (double a = length; a >= 0.0; a -= grid_map_->getResolution())
              {
                bool occ = grid_map_->getInflateOccupancy((a / length) * intersection_point + (1 - a / length) * cps_.points.col(j));

                if (occ || a < grid_map_->getResolution())
                {
                  if (occ)
                    a += grid_map_->getResolution();
                  cps_.base_point[j].push_back((a / length) * intersection_point + (1 - a / length) * cps_.points.col(j));
                  cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
                  break;
                }
              }
            }
            else
            {
              got_intersection_id = -1;
            }
          }
        }

        //step 3
        if (got_intersection_id >= 0)
        {
          for (int j = got_intersection_id + 1; j <= segment_ids[i].second; ++j)
            if (!cps_.flag_temp[j])
            {
              cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
              cps_.direction[j].push_back(cps_.direction[j - 1].back());
            }

          for (int j = got_intersection_id - 1; j >= segment_ids[i].first; --j)
            if (!cps_.flag_temp[j])
            {
              cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
              cps_.direction[j].push_back(cps_.direction[j + 1].back());
            }
        }
        else
          ROS_WARN_COND(VERBOSE_OUTPUT, "Failed to generate direction. It doesn't matter.");
        recordTeacherAStarSegment(segment_ids[i], a_star_pathes[i], teacher_counts);
      }

      force_stop_type_ = STOP_FOR_REBOUND;
      return true;
    }

    return false;
  }

  bool Mocha3DOptimizer::allowRebound(void) //zxzxzx
  {
    if (mapless_mode_)
      return false;
    // criterion 1
    if (iter_num_ < 3)
      return false;

    // criterion 2
    double min_product = 1;
    for (int i = 3; i <= cps_.points.cols() - 4; ++i) // ignore head and tail
    {
      double product = ((cps_.points.col(i) - cps_.points.col(i - 1)).normalized()).dot((cps_.points.col(i + 1) - cps_.points.col(i)).normalized());
      if (product < min_product)
      {
        min_product = product;
      }
    }
    if (min_product < 0.87) // 30 degree
      return false;

    // criterion 3
    if (multitopology_data_.use_multitopology_trajs)
    {
      if (!multitopology_data_.initial_obstacles_avoided)
      {
        bool avoided = true;
        for (int i = 1; i < cps_.points.cols() - 1; ++i)
        {
          if (cps_.base_point[i].size() > 0)
          {
            // Only adopts "0" since finelyCheckAndSetConstraintPoints() after one optimization can add more base_points.
            if ((cps_.points.col(i) - cps_.base_point[i][0]).dot(cps_.direction[i][0]) < 0)
            {
              avoided = false;
              break;
            }
          }
        }

        multitopology_data_.initial_obstacles_avoided = avoided;
      }

      if (!multitopology_data_.initial_obstacles_avoided)
      {
        return false;
      }
    }

    // all the criterion passed
    return true;
  }

  /* multi-topo support */
  std::vector<ConstraintPoints> Mocha3DOptimizer::distinctiveTrajs(vector<std::pair<int, int>> segments)
  {
    if (segments.size() == 0) // will be invoked again later.
    {
      std::vector<ConstraintPoints> oneSeg;
      oneSeg.push_back(cps_);
      return oneSeg;
    }

    constexpr int MAX_TRAJS = 8;
    constexpr int VARIS = 2;
    int seg_upbound = std::min((int)segments.size(), static_cast<int>(floor(log(MAX_TRAJS) / log(VARIS))));
    std::vector<ConstraintPoints> control_pts_buf;
    control_pts_buf.reserve(MAX_TRAJS);
    const double RESOLUTION = grid_map_->getResolution();
    const double CTRL_PT_DIST = (cps_.points.col(0) - cps_.points.col(cps_.cp_size - 1)).norm() / (cps_.cp_size - 1);

    // Step 1. Find the opposite vectors and base points for every segment.
    std::vector<std::pair<ConstraintPoints, ConstraintPoints>> RichInfoSegs;
    for (int i = 0; i < seg_upbound; i++)
    {
      std::pair<ConstraintPoints, ConstraintPoints> RichInfoOneSeg;
      ConstraintPoints RichInfoOneSeg_temp;
      cps_.segment(RichInfoOneSeg_temp, segments[i].first, segments[i].second);
      RichInfoOneSeg.first = RichInfoOneSeg_temp;
      RichInfoOneSeg.second = RichInfoOneSeg_temp;
      RichInfoSegs.push_back(RichInfoOneSeg);
    }

    for (int i = 0; i < seg_upbound; i++)
    {

      // 1.1 Find the start occupied point id and the last occupied point id
      if (RichInfoSegs[i].first.cp_size > 1)
      {
        int occ_start_id = -1, occ_end_id = -1;
        Eigen::Vector3d occ_start_pt, occ_end_pt;
        for (int j = 0; j < RichInfoSegs[i].first.cp_size - 1; j++)
        {
          double step_size = RESOLUTION / (RichInfoSegs[i].first.points.col(j) - RichInfoSegs[i].first.points.col(j + 1)).norm() / 2;
          for (double a = 1; a > 0; a -= step_size)
          {
            Eigen::Vector3d pt(a * RichInfoSegs[i].first.points.col(j) + (1 - a) * RichInfoSegs[i].first.points.col(j + 1));
            if (grid_map_->getInflateOccupancy(pt))
            {
              occ_start_id = j;
              occ_start_pt = pt;
              goto exit_multi_loop1;
            }
          }
        }
      exit_multi_loop1:;
        for (int j = RichInfoSegs[i].first.cp_size - 1; j >= 1; j--)
        {
          ;
          double step_size = RESOLUTION / (RichInfoSegs[i].first.points.col(j) - RichInfoSegs[i].first.points.col(j - 1)).norm();
          for (double a = 1; a > 0; a -= step_size)
          {
            Eigen::Vector3d pt(a * RichInfoSegs[i].first.points.col(j) + (1 - a) * RichInfoSegs[i].first.points.col(j - 1));
            if (grid_map_->getInflateOccupancy(pt))
            {
              occ_end_id = j;
              occ_end_pt = pt;
              goto exit_multi_loop2;
            }
          }
        }
      exit_multi_loop2:;

        // double check
        if (occ_start_id == -1 || occ_end_id == -1)
        {
          // It means that the first or the last control points of one segment are in obstacles, which is not allowed.
          // ROS_WARN("What? occ_start_id=%d, occ_end_id=%d", occ_start_id, occ_end_id);

          segments.erase(segments.begin() + i);
          RichInfoSegs.erase(RichInfoSegs.begin() + i);
          seg_upbound--;
          i--;

          continue;
        }

        // 1.2 Reverse the vector and find new base points from occ_start_id to occ_end_id.
        for (int j = occ_start_id; j <= occ_end_id; j++)
        {
          Eigen::Vector3d base_pt_reverse, base_vec_reverse;
          if (RichInfoSegs[i].first.base_point[j].size() != 1)
          {
            cout << "RichInfoSegs[" << i << "].first.base_point[" << j << "].size()=" << RichInfoSegs[i].first.base_point[j].size() << endl;
            ROS_ERROR("Wrong number of base_points!!! Should not be happen!.");

            cout << setprecision(5);
            cout << "cps_" << endl;
            cout << " clearance=" << obs_clearance_ << " cps.size=" << cps_.cp_size << endl;
            for (int temp_i = 0; temp_i < cps_.cp_size; temp_i++)
            {
              if (cps_.base_point[temp_i].size() > 1 && cps_.base_point[temp_i].size() < 1000)
              {
                ROS_ERROR("Should not happen!!!");
                cout << "######" << cps_.points.col(temp_i).transpose() << endl;
                for (size_t temp_j = 0; temp_j < cps_.base_point[temp_i].size(); temp_j++)
                  cout << "      " << cps_.base_point[temp_i][temp_j].transpose() << " @ " << cps_.direction[temp_i][temp_j].transpose() << endl;
              }
            }

            std::vector<ConstraintPoints> blank;
            return blank;
          }

          base_vec_reverse = -RichInfoSegs[i].first.direction[j][0];

          // The start and the end case must get taken special care of.
          if (j == occ_start_id)
          {
            base_pt_reverse = occ_start_pt;
          }
          else if (j == occ_end_id)
          {
            base_pt_reverse = occ_end_pt;
          }
          else
          {
            base_pt_reverse = RichInfoSegs[i].first.points.col(j) + base_vec_reverse * (RichInfoSegs[i].first.base_point[j][0] - RichInfoSegs[i].first.points.col(j)).norm();
          }

          if (grid_map_->getInflateOccupancy(base_pt_reverse)) // Search outward.
          {
            double l_upbound = 5 * CTRL_PT_DIST; // "5" is the threshold.
            double l = RESOLUTION;
            for (; l <= l_upbound; l += RESOLUTION)
            {
              Eigen::Vector3d base_pt_temp = base_pt_reverse + l * base_vec_reverse;
              if (!grid_map_->getInflateOccupancy(base_pt_temp))
              {
                RichInfoSegs[i].second.base_point[j][0] = base_pt_temp;
                RichInfoSegs[i].second.direction[j][0] = base_vec_reverse;
                break;
              }
            }
            if (l > l_upbound)
            {
              ROS_WARN_COND(VERBOSE_OUTPUT, "Can't find the new base points at the opposite within the threshold. i=%d, j=%d", i, j);

              segments.erase(segments.begin() + i);
              RichInfoSegs.erase(RichInfoSegs.begin() + i);
              seg_upbound--;
              i--;

              goto exit_multi_loop3; // break "for (int j = 0; j < RichInfoSegs[i].first.size; j++)"
            }
          }
          else if ((base_pt_reverse - RichInfoSegs[i].first.points.col(j)).norm() >= RESOLUTION) // Unnecessary to search.
          {
            RichInfoSegs[i].second.base_point[j][0] = base_pt_reverse;
            RichInfoSegs[i].second.direction[j][0] = base_vec_reverse;
          }
          else
          {
            ROS_WARN_COND(VERBOSE_OUTPUT, "base_point and control point are too close!");
            if (VERBOSE_OUTPUT)
              cout << "base_point=" << RichInfoSegs[i].first.base_point[j][0].transpose() << " control point=" << RichInfoSegs[i].first.points.col(j).transpose() << endl;

            segments.erase(segments.begin() + i);
            RichInfoSegs.erase(RichInfoSegs.begin() + i);
            seg_upbound--;
            i--;

            goto exit_multi_loop3; // break "for (int j = 0; j < RichInfoSegs[i].first.size; j++)"
          }
        }

        // 1.3 Assign the base points to control points within [0, occ_start_id) and (occ_end_id, RichInfoSegs[i].first.size()-1].
        if (RichInfoSegs[i].second.cp_size)
        {
          for (int j = occ_start_id - 1; j >= 0; j--)
          {
            RichInfoSegs[i].second.base_point[j][0] = RichInfoSegs[i].second.base_point[occ_start_id][0];
            RichInfoSegs[i].second.direction[j][0] = RichInfoSegs[i].second.direction[occ_start_id][0];
          }
          for (int j = occ_end_id + 1; j < RichInfoSegs[i].second.cp_size; j++)
          {
            RichInfoSegs[i].second.base_point[j][0] = RichInfoSegs[i].second.base_point[occ_end_id][0];
            RichInfoSegs[i].second.direction[j][0] = RichInfoSegs[i].second.direction[occ_end_id][0];
          }
        }

      exit_multi_loop3:;
      }
      else
      {
        Eigen::Vector3d base_vec_reverse = -RichInfoSegs[i].first.direction[0][0];
        Eigen::Vector3d base_pt_reverse = RichInfoSegs[i].first.points.col(0) + base_vec_reverse * (RichInfoSegs[i].first.base_point[0][0] - RichInfoSegs[i].first.points.col(0)).norm();

        if (grid_map_->getInflateOccupancy(base_pt_reverse)) // Search outward.
        {
          double l_upbound = 5 * CTRL_PT_DIST; // "5" is the threshold.
          double l = RESOLUTION;
          for (; l <= l_upbound; l += RESOLUTION)
          {
            Eigen::Vector3d base_pt_temp = base_pt_reverse + l * base_vec_reverse;
            if (!grid_map_->getInflateOccupancy(base_pt_temp))
            {
              RichInfoSegs[i].second.base_point[0][0] = base_pt_temp;
              RichInfoSegs[i].second.direction[0][0] = base_vec_reverse;
              break;
            }
          }
          if (l > l_upbound)
          {
            ROS_WARN_COND(VERBOSE_OUTPUT, "Can't find the new base points at the opposite within the threshold, 2. i=%d", i);

            segments.erase(segments.begin() + i);
            RichInfoSegs.erase(RichInfoSegs.begin() + i);
            seg_upbound--;
            i--;
          }
        }
        else if ((base_pt_reverse - RichInfoSegs[i].first.points.col(0)).norm() >= RESOLUTION) // Unnecessary to search.
        {
          RichInfoSegs[i].second.base_point[0][0] = base_pt_reverse;
          RichInfoSegs[i].second.direction[0][0] = base_vec_reverse;
        }
        else
        {
          ROS_WARN_COND(VERBOSE_OUTPUT, "base_point and control point are too close!, 2");
          if (VERBOSE_OUTPUT)
            cout << "base_point=" << RichInfoSegs[i].first.base_point[0][0].transpose() << " control point=" << RichInfoSegs[i].first.points.col(0).transpose() << endl;

          segments.erase(segments.begin() + i);
          RichInfoSegs.erase(RichInfoSegs.begin() + i);
          seg_upbound--;
          i--;
        }
      }
    }

    // Step 2. Assemble each segment to make up the new control point sequence.
    if (seg_upbound == 0) // After the erase operation above, segment legth will decrease to 0 again.
    {
      std::vector<ConstraintPoints> oneSeg;
      oneSeg.push_back(cps_);
      return oneSeg;
    }

    std::vector<int> selection(seg_upbound);
    std::fill(selection.begin(), selection.end(), 0);
    selection[0] = -1; // init
    int max_traj_nums = static_cast<int>(pow(VARIS, seg_upbound));
    for (int i = 0; i < max_traj_nums; i++)
    {
      // 2.1 Calculate the selection table.
      int digit_id = 0;
      selection[digit_id]++;
      while (digit_id < seg_upbound && selection[digit_id] >= VARIS)
      {
        selection[digit_id] = 0;
        digit_id++;
        if (digit_id >= seg_upbound)
        {
          ROS_ERROR("Should not happen!!! digit_id=%d, seg_upbound=%d", digit_id, seg_upbound);
        }
        selection[digit_id]++;
      }

      // 2.2 Assign params according to the selection table.
      ConstraintPoints cpsOneSample;
      cpsOneSample.resize_cp(cps_.cp_size);
      int cp_id = 0, seg_id = 0, cp_of_seg_id = 0;
      while (/*seg_id < RichInfoSegs.size() ||*/ cp_id < cps_.cp_size)
      {

        if (seg_id >= seg_upbound || cp_id < segments[seg_id].first || cp_id > segments[seg_id].second)
        {
          cpsOneSample.points.col(cp_id) = cps_.points.col(cp_id);
          cpsOneSample.base_point[cp_id] = cps_.base_point[cp_id];
          cpsOneSample.direction[cp_id] = cps_.direction[cp_id];
        }
        else if (cp_id >= segments[seg_id].first && cp_id <= segments[seg_id].second)
        {
          if (!selection[seg_id]) // zx-todo
          {
            cpsOneSample.points.col(cp_id) = RichInfoSegs[seg_id].first.points.col(cp_of_seg_id);
            cpsOneSample.base_point[cp_id] = RichInfoSegs[seg_id].first.base_point[cp_of_seg_id];
            cpsOneSample.direction[cp_id] = RichInfoSegs[seg_id].first.direction[cp_of_seg_id];
            cp_of_seg_id++;
          }
          else
          {
            if (RichInfoSegs[seg_id].second.cp_size)
            {
              cpsOneSample.points.col(cp_id) = RichInfoSegs[seg_id].second.points.col(cp_of_seg_id);
              cpsOneSample.base_point[cp_id] = RichInfoSegs[seg_id].second.base_point[cp_of_seg_id];
              cpsOneSample.direction[cp_id] = RichInfoSegs[seg_id].second.direction[cp_of_seg_id];
              cp_of_seg_id++;
            }
            else
            {
              // Abandon this trajectory.
              goto abandon_this_trajectory;
            }
          }

          if (cp_id == segments[seg_id].second)
          {
            cp_of_seg_id = 0;
            seg_id++;
          }
        }
        else
        {
          ROS_ERROR("Shold not happen!!!!, cp_id=%d, seg_id=%d, segments.front().first=%d, segments.back().second=%d, segments[seg_id].first=%d, segments[seg_id].second=%d",
                    cp_id, seg_id, segments.front().first, segments.back().second, segments[seg_id].first, segments[seg_id].second);
        }

        cp_id++;
      }

      control_pts_buf.push_back(cpsOneSample);

    abandon_this_trajectory:;
    }

    return control_pts_buf;
  }

  /* callbacks by the L-BFGS optimizer */
  double Mocha3DOptimizer::costFunctionCallback(void *func_data, const double *x, double *grad, const int n)
  {
    Mocha3DOptimizer *opt = reinterpret_cast<Mocha3DOptimizer *>(func_data);

    fill(opt->min_ellip_dist2_.begin(), opt->min_ellip_dist2_.end(), std::numeric_limits<double>::max());

    const int knots = opt->piece_num_ - 1;
    const int spatial_dim = 2 * knots;
    Eigen::Map<const Eigen::Matrix<double, 2, Eigen::Dynamic>> lambda(x, 2, knots);
    Eigen::MatrixXd P = opt->guide_points_;
    for (int k = 0; k < knots; ++k)
      P.col(k) += opt->normal1_.col(k) * lambda(0, k) + opt->normal2_.col(k) * lambda(1, k);
    Eigen::Map<const Eigen::VectorXd> t(x + spatial_dim, opt->piece_num_);
    Eigen::MatrixXd gradP(3, knots);
    Eigen::Map<Eigen::Matrix<double, 2, Eigen::Dynamic>> gradLambda(grad, 2, knots);
    Eigen::Map<Eigen::VectorXd> gradt(grad + spatial_dim, opt->piece_num_);
    Eigen::VectorXd T(opt->piece_num_);

    Eigen::VectorXd gradT(opt->piece_num_);
    double smoo_cost = 0, time_cost = 0;
    Eigen::VectorXd obs_swarm_feas_qvar_costs(4);

    opt->VirtualT2RealT(t, T); // Unbounded virtual time to real time

    opt->jerkOpt_.generate(P, T); // Generate trajectory from {P,T}

    opt->initAndGetSmoothnessGradCost2PT(gradT, smoo_cost); // Smoothness cost

    opt->addPVAJGradCost2CT(gradT, obs_swarm_feas_qvar_costs, opt->cps_num_prePiece_); // Time int cost

    if (opt->allowRebound())
    {
      opt->roughlyCheckConstraintPoints(); // Trajectory rebound
    }

    opt->jerkOpt_.getGrad2TP(gradT, gradP); // MINCO adjoint: coefficients -> knots and times
    // Fixed guide/bases: dJ/dlambda = N^T dJ/dP, with no extra dP/dT term.
    for (int k = 0; k < knots; ++k)
    {
      gradLambda(0, k) = opt->normal1_.col(k).dot(gradP.col(k));
      gradLambda(1, k) = opt->normal2_.col(k).dot(gradP.col(k));
    }

    opt->VirtualTGradCost(T, t, gradT, gradt, time_cost); // Real time back to virtual time

    opt->iter_num_ += 1;
    return smoo_cost + obs_swarm_feas_qvar_costs.sum() + time_cost;
  }

  int Mocha3DOptimizer::earlyExitCallback(void *func_data, const double *x, const double *g, const double fx, const double xnorm, const double gnorm, const double step, int n, int k, int ls)
  {
    Mocha3DOptimizer *opt = reinterpret_cast<Mocha3DOptimizer *>(func_data);

    return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
  }

  /* mappings between real world time and unconstrained virtual time */
  template <typename EIGENVEC>
  void Mocha3DOptimizer::RealT2VirtualT(const Eigen::VectorXd &RT, EIGENVEC &VT)
  {
    for (int i = 0; i < RT.size(); ++i)
    {
      VT(i) = RT(i) > 1.0 ? (sqrt(2.0 * RT(i) - 1.0) - 1.0)
                          : (1.0 - sqrt(2.0 / RT(i) - 1.0));
    }
  }

  template <typename EIGENVEC>
  void Mocha3DOptimizer::VirtualT2RealT(const EIGENVEC &VT, Eigen::VectorXd &RT)
  {
    for (int i = 0; i < VT.size(); ++i)
    {
      RT(i) = VT(i) > 0.0 ? ((0.5 * VT(i) + 1.0) * VT(i) + 1.0)
                          : 1.0 / ((0.5 * VT(i) - 1.0) * VT(i) + 1.0);
    }
  }

  template <typename EIGENVEC, typename EIGENVECGD>
  void Mocha3DOptimizer::VirtualTGradCost(
      const Eigen::VectorXd &RT, const EIGENVEC &VT,
      const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
      double &costT)
  {
    for (int i = 0; i < VT.size(); ++i)
    {
      double gdVT2Rt;
      if (VT(i) > 0)
      {
        gdVT2Rt = VT(i) + 1.0;
      }
      else
      {
        double denSqrt = (0.5 * VT(i) - 1.0) * VT(i) + 1.0;
        gdVT2Rt = (1.0 - VT(i)) / (denSqrt * denSqrt);
      }

      gdVT(i) = (gdRT(i) + wei_time_ * time_weight_scale_) * gdVT2Rt;
    }

    costT = RT.sum() * wei_time_ * time_weight_scale_;
  }

  /* gradient and cost evaluation functions */
  template <typename EIGENVEC>
  void Mocha3DOptimizer::initAndGetSmoothnessGradCost2PT(EIGENVEC &gdT, double &cost)
  {
    jerkOpt_.initGradCost(gdT, cost);
  }

  template <typename EIGENVEC>
  void Mocha3DOptimizer::addPVAJGradCost2CT(EIGENVEC &gdT, Eigen::VectorXd &costs, const int &K)
  {
    //
    int N = gdT.size();
    Eigen::Vector3d pos, vel, acc, jer, sna;
    Eigen::Vector3d gradp, gradv, grada, gradj;
    double costp, costv, costa, costj;
    Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;
    double s1, s2, s3, s4, s5;
    double step, alpha;
    Eigen::Matrix<double, 6, 3> gradViolaPc, gradViolaVc, gradViolaAc, gradViolaJc;
    double gradViolaPt, gradViolaVt, gradViolaAt, gradViolaJt;
    double omg;
    int i_dp = 0;
    costs.setZero();
    // Eigen::MatrixXd constraint_pts(3, N * K + 1);

    // printf("A\n");

    const double center_ceiling = mapless_ceiling_m_ > 0.0
        ? std::min(mapless_route_ceiling_m_, mapless_ceiling_m_ - mapless_ceiling_body_radius_)
        : mapless_route_ceiling_m_;
    // int innerLoop;
    double t = 0;
    for (int i = 0; i < N; ++i)
    {

      const Eigen::Matrix<double, 6, 3> &c = jerkOpt_.get_b().block<6, 3>(i * 6, 0);
      step = jerkOpt_.get_T1()(i) / K;
      s1 = 0.0;
      // innerLoop = K;

      for (int j = 0; j <= K; ++j)
      {
        s2 = s1 * s1;
        s3 = s2 * s1;
        s4 = s2 * s2;
        s5 = s4 * s1;
        beta0 << 1.0, s1, s2, s3, s4, s5;
        beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
        beta2 << 0.0, 0.0, 2.0, 6.0 * s1, 12.0 * s2, 20.0 * s3;
        beta3 << 0.0, 0.0, 0.0, 6.0, 24.0 * s1, 60.0 * s2;
        beta4 << 0.0, 0.0, 0.0, 0.0, 24.0, 120.0 * s1;
        alpha = 1.0 / K * j;
        pos = c.transpose() * beta0;
        vel = c.transpose() * beta1;
        acc = c.transpose() * beta2;
        jer = c.transpose() * beta3;
        sna = c.transpose() * beta4;

        omg = (j == 0 || j == K) ? 0.5 : 1.0;

        cps_.points.col(i_dp) = pos;

        // collision
        if (obstacleGradCostP(i_dp, pos, gradp, costp))
        {
          gradViolaPc = beta0 * gradp.transpose();
          gradViolaPt = alpha * gradp.transpose() * vel;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaPc;
          gdT(i) += omg * (costp / K + step * gradViolaPt);
          costs(0) += omg * step * costp;
        }

        // Start penalizing altitude before the independent admission bound.
        if (mapless_mode_)
        {
          const auto add_altitude_penalty = [&](double violation, double sign) {
            if (violation <= 0.0)
              return;
            const double squared = violation * violation;
            const double cost = wei_obs_ * squared * violation;
            const double gradient_z = sign * 3.0 * wei_obs_ * squared;
            jerkOpt_.get_gdC().block<6, 1>(i * 6, 2) += omg * step * gradient_z * beta0;
            gdT(i) += omg * (cost / K + step * alpha * gradient_z * vel.z());
            costs(0) += omg * step * cost;
          };
          if (std::isfinite(center_ceiling))
            add_altitude_penalty(pos.z() + 0.05 - center_ceiling, 1.0);
          if (std::isfinite(mapless_center_floor_))
            add_altitude_penalty(mapless_center_floor_ + 0.05 - pos.z(), -1.0);
        }

        // swarm
        double gradt, grad_prev_t;
        if (swarmGradCostP(i_dp, t + step * j, pos, vel, gradp, gradt, grad_prev_t, costp))
        {
          gradViolaPc = beta0 * gradp.transpose();
          gradViolaPt = alpha * gradt;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaPc;
          gdT(i) += omg * (costp / K + step * gradViolaPt);
          if (i > 0)
          {
            gdT.head(i).array() += omg * step * grad_prev_t;
          }
          costs(1) += omg * step * costp;
        }

        // feasibility
        if (feasibilityGradCostV(vel, gradv, costv))
        {
          gradViolaVc = beta1 * gradv.transpose();
          gradViolaVt = alpha * gradv.transpose() * acc;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaVc;
          gdT(i) += omg * (costv / K + step * gradViolaVt);
          costs(2) += omg * step * costv;
        }

        if (feasibilityGradCostA(acc, grada, costa))
        {
          gradViolaAc = beta2 * grada.transpose();
          gradViolaAt = alpha * grada.transpose() * jer;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaAc;
          gdT(i) += omg * (costa / K + step * gradViolaAt);
          costs(2) += omg * step * costa;
        }

        if (feasibilityGradCostJ(jer, gradj, costj))
        {
          gradViolaJc = beta3 * gradj.transpose();
          gradViolaJt = alpha * gradj.transpose() * sna;
          jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * step * gradViolaJc;
          gdT(i) += omg * (costj / K + step * gradViolaJt);
          costs(2) += omg * step * costj;
        }

        // printf("L\n");

        s1 += step;
        if (j != K || (j == K && i == N - 1))
        {
          ++i_dp;
        }
      }

      t += jerkOpt_.get_T1()(i);
    }

    // quratic variance
    Eigen::MatrixXd gdp;
    double var;
    // lengthVarianceWithGradCost2p(cps_.points, K, gdp, var);
    distanceSqrVarianceWithGradCost2p(cps_.points, gdp, var);

    i_dp = 0;
    for (int i = 0; i < N; ++i)
    {
      step = jerkOpt_.get_T1()(i) / K;
      s1 = 0.0;

      for (int j = 0; j <= K; ++j)
      {
        s2 = s1 * s1;
        s3 = s2 * s1;
        s4 = s2 * s2;
        s5 = s4 * s1;
        beta0 << 1.0, s1, s2, s3, s4, s5;
        beta1 << 0.0, 1.0, 2.0 * s1, 3.0 * s2, 4.0 * s3, 5.0 * s4;
        alpha = 1.0 / K * j;
        vel = jerkOpt_.get_b().block<6, 3>(i * 6, 0).transpose() * beta1;

        omg = (j == 0 || j == K) ? 0.5 : 1.0;

        gradViolaPc = beta0 * gdp.col(i_dp).transpose();
        gradViolaPt = alpha * gdp.col(i_dp).transpose() * vel;
        jerkOpt_.get_gdC().block<6, 3>(i * 6, 0) += omg * gradViolaPc;
        gdT(i) += omg * (gradViolaPt);

        s1 += step;
        if (j != K || (j == K && i == N - 1))
        {
          ++i_dp;
        }
      }
    }

    costs(3) += var;
  }

  bool Mocha3DOptimizer::obstacleGradCostP(const int i_dp,
                                            const Eigen::Vector3d &p,
                                            Eigen::Vector3d &gradp,
                                            double &costp)
  {
    // The first query is the fixed trajectory start and intentionally has no
    // obstacle term in the upstream MOCHA contract.
    if (i_dp == 0)
      return false;
    if (i_dp < 0 || i_dp >= cps_.points.cols() ||
        i_dp >= static_cast<int>(cps_.direction.size()) ||
        i_dp >= static_cast<int>(cps_.base_point.size()))
    {
      force_stop_type_ = STOP_FOR_ERROR;
      ROS_ERROR("MOCHA obstacle query index %d is outside the configured plane set", i_dp);
      return false;
    }
    // The upstream map-based planner only applies its obstacle objective to
    // the first 2/3 of the local trajectory. In mapless mode, however, the
    // independent point-cloud gate certifies the full candidate horizon. Keep
    // the optimizer horizon consistent with that gate so a witness in the
    // latter third can actually shape the trajectory before activation.
    if (!mapless_mode_ && i_dp > ConstraintPoints::two_thirds_id(cps_.points, touch_goal_))
      return false;

    gradp.setZero();
    costp = 0;
    if (!p.allFinite())
    {
      force_stop_type_ = STOP_FOR_ERROR;
      ROS_ERROR("MOCHA obstacle cost received a nonfinite trajectory sample");
      return false;
    }

    // Obstacle cost. The shared evaluator is also used by the offline
    // Python/C++/MINCO gradient probe. Constraint planes remain fixed during
    // this optimizer call; only the trajectory position is differentiated.
    bool ret = false;
    for (size_t j = 0; j < cps_.direction[i_dp].size(); ++j)
    {
      try
      {
        const Eigen::Vector3d &normal = cps_.direction[i_dp][j];
        const Eigen::Vector3d &anchor = cps_.base_point[i_dp][j];
        const double projection = normal.dot(p - anchor);
        TrajectoryObstacleConstraint constraint;
        constraint.normal = normal;
        constraint.anchor = anchor;
        constraint.margin = obs_clearance_;
        constraint.activation = 1.0;
        const TrajectoryConstraintCost term = evaluateMochaObstacleConstraint(
            p, constraint, wei_obs_, wei_obs_soft_, obs_clearance_soft_);
        if (!std::isfinite(projection) || !std::isfinite(term.cost) ||
            !term.position_gradient.allFinite())
        {
          throw std::runtime_error("nonfinite MOCHA plane evaluation");
        }
        ret = ret || (obs_clearance_ - projection > 0.0) ||
              (obs_clearance_soft_ - projection > 0.0);
        costp += term.cost;
        gradp += term.position_gradient;
      }
      catch (const std::exception &error)
      {
        force_stop_type_ = STOP_FOR_ERROR;
        gradp.setZero();
        costp = 0.0;
        ROS_ERROR("Rejecting invalid MOCHA obstacle term at query %d plane %zu: %s",
                  i_dp, j, error.what());
        return false;
      }
    }

    return ret;
  }

  bool Mocha3DOptimizer::swarmGradCostP(const int i_dp,
                                         const double t,
                                         const Eigen::Vector3d &p,
                                         const Eigen::Vector3d &v,
                                         Eigen::Vector3d &gradp,
                                         double &gradt,
                                         double &grad_prev_t,
                                         double &costp)
  {
    if (i_dp <= 0 || i_dp > ConstraintPoints::two_thirds_id(cps_.points, touch_goal_)) // only apply to first 2/3
      return false;

    bool ret = false;

    gradp.setZero();
    gradt = 0;
    grad_prev_t = 0;
    costp = 0;

    constexpr double a = 2.0, b = 1.0, inv_a2 = 1 / a / a, inv_b2 = 1 / b / b;

    for (size_t id = 0; id < swarm_trajs_->size(); id++)
    {
      if ((swarm_trajs_->at(id).drone_id < 0) || swarm_trajs_->at(id).drone_id == drone_id_)
      {
        continue;
      }

      double traj_i_satrt_time = swarm_trajs_->at(id).start_time;
      double pt_time = (t_now_ - traj_i_satrt_time) + t; // never assign a high-precision golbal time to a double directly!
      const double CLEARANCE = (swarm_clearance_ + swarm_trajs_->at(id).des_clearance) * 1.5; // 1.5 is to compensate slight constraint violation
      const double CLEARANCE2 = CLEARANCE * CLEARANCE;

      Eigen::Vector3d swarm_p, swarm_v;
      if (pt_time < swarm_trajs_->at(id).duration)
      {
        swarm_p = swarm_trajs_->at(id).traj.getPos(pt_time);
        swarm_v = swarm_trajs_->at(id).traj.getVel(pt_time);
      }
      else
      {
        double exceed_time = pt_time - swarm_trajs_->at(id).duration;
        swarm_v = swarm_trajs_->at(id).traj.getVel(swarm_trajs_->at(id).duration);
        swarm_p = swarm_trajs_->at(id).traj.getPos(swarm_trajs_->at(id).duration) +
                  exceed_time * swarm_v;
      }
      Eigen::Vector3d dist_vec = p - swarm_p;
      double ellip_dist2 = dist_vec(2) * dist_vec(2) * inv_a2 + (dist_vec(0) * dist_vec(0) + dist_vec(1) * dist_vec(1)) * inv_b2;
      double dist2_err = CLEARANCE2 - ellip_dist2;
      double dist2_err2 = dist2_err * dist2_err;
      double dist2_err3 = dist2_err2 * dist2_err;

      if (dist2_err3 > 0)
      {
        ret = true;

        costp += wei_swarm_mod_ * dist2_err3;

        Eigen::Vector3d dJ_dP = wei_swarm_mod_ * 3 * dist2_err2 * (-2) * Eigen::Vector3d(inv_b2 * dist_vec(0), inv_b2 * dist_vec(1), inv_a2 * dist_vec(2));
        gradp += dJ_dP;
        gradt += dJ_dP.dot(v - swarm_v);
        grad_prev_t += dJ_dP.dot(-swarm_v);
      }

      if (min_ellip_dist2_[id] > ellip_dist2)
      {
        min_ellip_dist2_[id] = ellip_dist2;
      }
    }

    return ret;
  }

  bool Mocha3DOptimizer::feasibilityGradCostV(const Eigen::Vector3d &v,
                                               Eigen::Vector3d &gradv,
                                               double &costv)
  {
    double vpen = v.squaredNorm() - max_vel_ * max_vel_;
    if (vpen > 0)
    {
      gradv = wei_feas_ * 6 * vpen * vpen * v;
      costv = wei_feas_ * vpen * vpen * vpen;
      return true;
    }
    return false;
  }

  bool Mocha3DOptimizer::feasibilityGradCostA(const Eigen::Vector3d &a,
                                               Eigen::Vector3d &grada,
                                               double &costa)
  {
    double apen = a.squaredNorm() - max_acc_ * max_acc_;
    if (apen > 0)
    {
      grada = wei_feas_ * 6 * apen * apen * a;
      costa = wei_feas_ * apen * apen * apen;
      return true;
    }
    return false;
  }

  bool Mocha3DOptimizer::feasibilityGradCostJ(const Eigen::Vector3d &j,
                                               Eigen::Vector3d &gradj,
                                               double &costj)
  {
    double jpen = j.squaredNorm() - max_jer_ * max_jer_;
    if (jpen > 0)
    {
      gradj = wei_feas_ * 6 * jpen * jpen * j;
      costj = wei_feas_ * jpen * jpen * jpen;
      return true;
    }
    return false;
  }

  void Mocha3DOptimizer::distanceSqrVarianceWithGradCost2p(const Eigen::MatrixXd &ps,
                                                            Eigen::MatrixXd &gdp,
                                                            double &var)
  {
    int N = ps.cols() - 1;
    Eigen::MatrixXd dps = ps.rightCols(N) - ps.leftCols(N);
    Eigen::VectorXd dsqrs = dps.colwise().squaredNorm().transpose();
    // double dsqrsum = dsqrs.sum();
    double dquarsum = dsqrs.squaredNorm();
    // double dsqrmean = dsqrsum / N;
    double dquarmean = dquarsum / N;
    var = wei_sqrvar_ * (dquarmean);
    gdp.resize(3, N + 1);
    gdp.setZero();
    for (int i = 0; i <= N; i++)
    {
      if (i != 0)
      {
        gdp.col(i) += wei_sqrvar_ * (4.0 * (dsqrs(i - 1)) / N * dps.col(i - 1));
      }
      if (i != N)
      {
        gdp.col(i) += wei_sqrvar_ * (-4.0 * (dsqrs(i)) / N * dps.col(i));
      }
    }
    return;
  }

  void Mocha3DOptimizer::lengthVarianceWithGradCost2p(const Eigen::MatrixXd &ps,
                                                       const int n,
                                                       Eigen::MatrixXd &gdp,
                                                       double &var)
  {
    int N = ps.cols() - 1;
    int M = N / n;
    Eigen::MatrixXd dps = ps.rightCols(N) - ps.leftCols(N);
    Eigen::VectorXd ds = dps.colwise().norm().transpose();
    Eigen::VectorXd ls(M), lsqrs(M);
    for (int i = 0; i < M; i++)
    {
      ls(i) = ds.segment(i * n, n).sum();
      lsqrs(i) = ls(i) * ls(i);
    }
    double lm = ls.mean();
    double lsqrm = lsqrs.mean();
    var = wei_sqrvar_ * (lsqrm - lm * lm) + 250.0 * M * lm;
    Eigen::VectorXd gdls = wei_sqrvar_ * 2.0 / M * (ls.array() - lm) + 250.0;
    Eigen::MatrixXd gdds = dps.colwise().normalized();
    gdp.resize(3, N + 1);
    gdp.setZero();
    for (int i = 0; i < M; i++)
    {
      gdp.block(0, i * n, 3, n) -= gdls(i) * gdds.block(0, i * n, 3, n);
      gdp.block(0, i * n + 1, 3, n) += gdls(i) * gdds.block(0, i * n, 3, n);
    }
    return;
  }

  /* helper functions */
  void Mocha3DOptimizer::setParam(ros::NodeHandle &nh)
  {
    nh.param("mapless/ceiling_m", mapless_ceiling_m_, -1.0);
    double bx,by,bz;
    nh.param("mapless/body_x_m",bx,0.644);
    nh.param("mapless/body_y_m",by,0.644);
    nh.param("mapless/body_z_m",bz,0.160);
    double ground_z, clearance;
    mapless_center_floor_ = -std::numeric_limits<double>::infinity();
    if (nh.hasParam("mapless/ground_z_m"))
    {
      if (!nh.getParam("mapless/ground_z_m", ground_z) || !std::isfinite(ground_z))
        throw std::invalid_argument("invalid mapless ground height");
      nh.param("mapless/clearance_m", clearance, 0.1);
      mapless_center_floor_ = ground_z + 0.5 * bz + clearance;
    }
    mapless_ceiling_body_radius_=0.5*std::sqrt(bx*bx+by*by+bz*bz);
    if (!std::isfinite(mapless_ceiling_m_) || (mapless_ceiling_m_!=-1.0 && mapless_ceiling_m_<=mapless_ceiling_body_radius_))
      throw std::invalid_argument("invalid mapless whole-body ceiling");
    nh.param("optimization/constraint_points_perPiece", cps_num_prePiece_, -1);
    nh.param("optimization/weight_obstacle", wei_obs_, -1.0);
    nh.param("optimization/weight_obstacle_soft", wei_obs_soft_, -1.0);
    nh.param("optimization/weight_swarm", wei_swarm_, -1.0);
    nh.param("optimization/weight_feasibility", wei_feas_, -1.0);
    nh.param("optimization/weight_sqrvariance", wei_sqrvar_, -1.0);
    nh.param("optimization/weight_time", wei_time_, -1.0);
    nh.param("optimization/obstacle_clearance", obs_clearance_, -1.0);
    nh.param("optimization/obstacle_clearance_soft", obs_clearance_soft_, -1.0);
    nh.param("optimization/swarm_clearance", swarm_clearance_, -1.0);
    nh.param("optimization/max_vel", max_vel_, -1.0);
    nh.param("optimization/vel_tolerance", vel_tolerance_, -1.0);
    nh.param("optimization/max_acc", max_acc_, -1.0);
    nh.param("optimization/acc_tolerance", acc_tolerance_, -1.0);
    nh.param("optimization/max_jer", max_jer_, -1.0);
    params_initialized_ = true;
  }

  void Mocha3DOptimizer::setEnvironment(const GridMap::Ptr &map)
  {
    grid_map_ = map;
    a_star_.reset();
    if (!mapless_mode_ && grid_map_)
    {
      a_star_.reset(new AStar);
      a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));
    }
  }

  void Mocha3DOptimizer::setMaplessMode(const bool enabled, const double sample_step_m)
  {
    if (!std::isfinite(sample_step_m) || sample_step_m <= 0.0)
      throw std::invalid_argument("mapless trajectory sample step must be finite and positive");
    mapless_mode_ = enabled;
    mapless_sample_step_m_ = sample_step_m;
    if (enabled)
    {
      grid_map_.reset();
      a_star_.reset();
    }
  }

  void Mocha3DOptimizer::setControlPoints(const Eigen::MatrixXd &points)
  {
    cps_.points = points;
  }

  void Mocha3DOptimizer::setSwarmTrajs(SwarmTrajData *swarm_trajs_ptr) { swarm_trajs_ = swarm_trajs_ptr; }

  void Mocha3DOptimizer::setDroneId(const int drone_id) { drone_id_ = drone_id; }

  void Mocha3DOptimizer::setIfTouchGoal(const bool touch_goal) { touch_goal_ = touch_goal; }

  void Mocha3DOptimizer::setConstraintPoints(ConstraintPoints cps) { cps_ = cps; }

  void Mocha3DOptimizer::setUseMultitopologyTrajs(bool use_multitopology_trajs) { multitopology_data_.use_multitopology_trajs = use_multitopology_trajs; }

} // namespace diff_planner
