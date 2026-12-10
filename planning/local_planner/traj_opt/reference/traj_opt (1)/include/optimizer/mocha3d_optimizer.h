#pragma once

// Reuse Diff-Planner's ConstraintPoints, MINCO, trajectory, map and solver types.
// The original optimizer implementation is not called or modified.
#include <limits>
#include <memory>
#include <string>
#include <optimizer/poly_traj_optimizer.h>

namespace diff_planner
{
  struct TeacherAStarSegment
  {
    int entry_query{0}, exit_query{0};
    std::vector<Eigen::Vector3d> path;
    std::vector<std::pair<int, std::size_t>> plane_refs;
  };

  // Optional privileged-teacher diagnostics. These snapshots never change
  // optimization variables, constraints, or state transitions.
  struct TeacherOptimizerStage
  {
    std::string kind;
    int solve_id{-1}, inner_id{-1}, result_code{0};
    double stamp_sec{0.0}, source_stamp_sec{0.0};
    poly_traj::Trajectory trajectory;
    ConstraintPoints constraints_before, constraints_after;
    std::vector<TeacherAStarSegment> astar_segments;
    bool open_collision_interval{false};
  };

  class Mocha3DOptimizer
  {

  private:
    friend struct Mocha3DChecks;
    Eigen::MatrixXd guide_points_;
    Eigen::Matrix<double, 3, Eigen::Dynamic> normal1_, normal2_;
    void initializeNormalPlanes(const Eigen::MatrixXd &iniState,
                                const Eigen::MatrixXd &finState,
                                const Eigen::MatrixXd &innerPoints,
                                const Eigen::VectorXd &times);

    GridMap::Ptr grid_map_;
    AStar::Ptr a_star_;
    bool mapless_mode_{false};
    double mapless_sample_step_m_{0.05};
    poly_traj::MinJerkOpt jerkOpt_;
    SwarmTrajData *swarm_trajs_{NULL}; // Can not use shared_ptr and no need to free
    ConstraintPoints cps_;
    // PtsChk_t pts_check_;

    int drone_id_{-1};
    int cps_num_prePiece_{0}; // number of distinctive constraint points each piece
    int variable_num_;       // optimization variables
    int piece_num_;          // poly traj piece numbers
    int iter_num_;           // iteration of the solver
    std::vector<double> min_ellip_dist2_; // min trajectory distance in swarm
    bool touch_goal_{false};
    struct MultitopologyData_t
    {
      bool use_multitopology_trajs{false}; 
      bool initial_obstacles_avoided{false}; 
    }multitopology_data_;

    enum FORCE_STOP_OPTIMIZE_TYPE
    {
      DONT_STOP,
      STOP_FOR_REBOUND,
      STOP_FOR_ERROR
    } force_stop_type_;

    /* optimization parameters */
    double wei_obs_, wei_obs_soft_;                               // obstacle weight
    double wei_swarm_, wei_swarm_mod_;                            // swarm weight
    double wei_feas_;                                             // feasibility weight
    double wei_sqrvar_;                                           // squared variance weight
    double wei_time_;                                             // time weight
    double time_weight_scale_{1.0};
    double obs_clearance_, obs_clearance_soft_, swarm_clearance_; // safe distance
    double max_vel_, max_acc_, max_jer_, vel_tolerance_, acc_tolerance_;                          // dynamic limits
    bool params_initialized_{false};
    double mapless_ceiling_m_{-1.0}, mapless_ceiling_body_radius_{0.462351};
    double mapless_center_floor_{-std::numeric_limits<double>::infinity()};
    double mapless_route_ceiling_m_{std::numeric_limits<double>::infinity()};

    double t_now_;
    bool teacher_stage_recording_{false}, teacher_stage_error_{false};
    std::size_t teacher_stage_dropped_{0};
    int teacher_solve_id_{-1}, teacher_inner_id_{-1};
    std::vector<TeacherOptimizerStage> teacher_stages_;
    std::vector<TeacherAStarSegment> teacher_astar_segments_;
    bool teacher_open_collision_interval_{false};
    std::vector<std::size_t> teacherPlaneCounts() const;
    void recordTeacherAStarSegment(const std::pair<int, int> &interval,
                                   const std::vector<Eigen::Vector3d> &path,
                                   const std::vector<std::size_t> &before) noexcept;
    void recordTeacherStage(const std::string &kind, int result_code,
                            const poly_traj::Trajectory &trajectory,
                            const ConstraintPoints &before, const ConstraintPoints &after,
                            double source_stamp_sec = -1.0) noexcept;

  public:
    Mocha3DOptimizer() {}
    ~Mocha3DOptimizer() {}

    using CHK_RET = PolyTrajOptimizer::CHK_RET;

    /* set variables */
    void setParam(ros::NodeHandle &nh);
    void setEnvironment(const GridMap::Ptr &map);
    void setMaplessMode(bool enabled, double sample_step_m = 0.05);
    void setMaplessRouteCeiling(double center_z_max) { mapless_route_ceiling_m_ = center_z_max; }
    void setControlPoints(const Eigen::MatrixXd &points);
    void setSwarmTrajs(SwarmTrajData *swarm_trajs_ptr);
    void setDroneId(const int drone_id);
    void setIfTouchGoal(const bool touch_goal);
    void setConstraintPoints(ConstraintPoints cps);
    void setUseMultitopologyTrajs(bool use_multitopology_trajs);
    void beginTeacherStageRecording(bool enabled);
    const std::vector<TeacherOptimizerStage> &getTeacherStages() const { return teacher_stages_; }
    bool teacherStageError() const { return teacher_stage_error_; }
    std::size_t teacherStagesDropped() const { return teacher_stage_dropped_; }

    /* helper functions */
    inline const ConstraintPoints &getControlPoints(void) { return cps_; }
    inline const poly_traj::MinJerkOpt &getMinJerkOpt(void) { return jerkOpt_; }
    inline int get_cps_num_prePiece_(void) { return cps_num_prePiece_; }
    inline double get_swarm_clearance_(void) { return swarm_clearance_; }

    /* main planning API */
    bool optimizeTrajectory(const Eigen::MatrixXd &iniState, const Eigen::MatrixXd &finState,
                            const Eigen::MatrixXd &initInnerPts, const Eigen::VectorXd &initT,
                            double &final_cost, double time_weight_scale = 1.0);

    bool computePointsToCheck(poly_traj::Trajectory &traj, int id_end, PtsChk_t &pts_check);

    bool checkDynamicFeasibility(const poly_traj::MinJerkOpt &pt_data);

    /* check collision and set {p,v} pairs to constraint points */
    CHK_RET finelyCheckAndSetConstraintPoints(std::vector<std::pair<int, int>> &segments,
                                              const poly_traj::MinJerkOpt &pt_data,
                                              const bool flag_first_init /*= true*/);

    bool roughlyCheckConstraintPoints(void);

    bool allowRebound(void);

    /* multi-topo support */
    std::vector<ConstraintPoints> distinctiveTrajs(vector<std::pair<int, int>> segments);

  private:
    CHK_RET finelyCheckAndSetConstraintPointsImpl(std::vector<std::pair<int, int>> &segments,
                                                 const poly_traj::MinJerkOpt &pt_data, bool first);
    bool roughlyCheckConstraintPointsImpl();
    /* callbacks by the L-BFGS optimizer */
    static double costFunctionCallback(void *func_data, const double *x, double *grad, const int n);

    static int earlyExitCallback(void *func_data, const double *x, const double *g,
                                 const double fx, const double xnorm, const double gnorm,
                                 const double step, int n, int k, int ls);

    /* mappings between real world time and unconstrained virtual time */
    template <typename EIGENVEC>
    void RealT2VirtualT(const Eigen::VectorXd &RT, EIGENVEC &VT);

    template <typename EIGENVEC>
    void VirtualT2RealT(const EIGENVEC &VT, Eigen::VectorXd &RT);

    template <typename EIGENVEC, typename EIGENVECGD>
    void VirtualTGradCost(const Eigen::VectorXd &RT, const EIGENVEC &VT,
                          const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
                          double &costT);

    /* gradient and cost evaluation functions */
    template <typename EIGENVEC>
    void initAndGetSmoothnessGradCost2PT(EIGENVEC &gdT, double &cost);

    template <typename EIGENVEC>
    void addPVAJGradCost2CT(EIGENVEC &gdT, Eigen::VectorXd &costs, const int &K);

    bool obstacleGradCostP(const int i_dp,
                           const Eigen::Vector3d &p,
                           Eigen::Vector3d &gradp,
                           double &costp);

    bool swarmGradCostP(const int i_dp,
                        const double t,
                        const Eigen::Vector3d &p,
                        const Eigen::Vector3d &v,
                        Eigen::Vector3d &gradp,
                        double &gradt,
                        double &grad_prev_t,
                        double &costp);

    bool feasibilityGradCostV(const Eigen::Vector3d &v,
                              Eigen::Vector3d &gradv,
                              double &costv);

    bool feasibilityGradCostA(const Eigen::Vector3d &a,
                              Eigen::Vector3d &grada,
                              double &costa);

    bool feasibilityGradCostJ(const Eigen::Vector3d &j,
                              Eigen::Vector3d &gradj,
                              double &costj);

    void distanceSqrVarianceWithGradCost2p(const Eigen::MatrixXd &ps,
                                           Eigen::MatrixXd &gdp,
                                           double &var);

    void lengthVarianceWithGradCost2p(const Eigen::MatrixXd &ps,
                                      const int n,
                                      Eigen::MatrixXd &gdp,
                                      double &var);

  public:
    typedef std::unique_ptr<Mocha3DOptimizer> Ptr;
  };

} // namespace diff_planner
