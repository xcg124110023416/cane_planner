#ifndef _MPC_CONTROLLER_H_
#define _MPC_CONTROLLER_H_

#include <Eigen/Eigen>
#include <limits>
#include <random>
#include <vector>

#include <ros/ros.h>

#include <path_searching/lfpc.h>
#include <path_searching/convex_corridor.h>
#include <path_searching/timed_pedestrian_collision.h>
#include <plan_env/collision_detection.h>

namespace cane_planner
{

class MpcController
{
public:
    struct Config
    {
        // Horizon
        int horizon_steps = 6;       // N: lookahead steps

        int num_samples = 256;
        int mpc_iters = 2;
        double temperature = 0.4;
        double sigma_api = 0.35;
        int random_seed = 0; // reproducible runs; does not reseed every cycle

        // Control bounds
        double max_al = 0.4;
        double min_al = 0.05;
        double max_aw = 0.15;
        bool horizon_turn_limit_enable = true;
        double max_turn_deg = 45.0; // mpc/first_step_turn_limit_deg applies to every predicted step
        bool dual_center_sampling_enable = false;

        // Cost weights
        double w_steer = 0.5;
        double w_goal = 10.0;
        double w_dapi = 0.0;    // steering rate penalty: |api[n] - api[n-1]|
        bool margin_cost_enable = false;
        double d_corridor_comfort = .25;
        double w_corridor_margin = 6.;
        bool passing_mode_enable = false;
        double passing_interact_dist = 2.8;
        double passing_min_winding = .30;
        double passing_min_distance_change = .10;

        // Local arrival suppresses distance cost; it never truncates safety checks.
        double goal_arrival_threshold = 0.3;

        // Warm-start nominal
        double nominal_al = 0.25;
        double nominal_aw = 0.1; // LFPC bias; ~0.536 m steady lateral foot spacing at launch timing

        bool timed_collision_enable = true;
        bool timed_rollout_reject = false;
        double timed_corridor_violation_weight = 6.;
        double timed_goal_balance_weight = 1.;
        double timed_robot_radius = 0.25;
        bool unified_corridor_penalty_enable = false;
        double unified_corridor_penalty_weight = 3.0;
        double unified_corridor_penalty_eps = 0.02;
        HumanCaneFootprint::Config footprint;

    };

    struct DebugMetrics
    {
        double plan_time_ms = 0.0;
        double valid_sample_ratio = 0.0;
        double best_total_cost = std::numeric_limits<double>::infinity();
        double min_dynamic_clearance = std::numeric_limits<double>::infinity();
        double min_cpa_time = std::numeric_limits<double>::infinity();
        double best_min_dynamic_clearance = std::numeric_limits<double>::infinity();
        double best_min_cpa_time = std::numeric_limits<double>::infinity();
        int dynamic_reject_count = 0;
        int timed_collision_checks = 0;
        bool timed_collision_active = false;
        bool timed_execution_checked = false;
        bool timed_execution_safe = false;
        int static_reject_count = 0;
        int corridor_reject_count = 0;
        int convex_corridor_reject_count = 0;
        int convex_corridor_segments = 0;
        double max_convex_corridor_violation = 0.0;
        double candidate_inside_corridor_ratio = 1.0;
        int valid_trajectory_count = 0;
        int corridor_feasible_trajectory_count = 0;
        bool corridor_evaluated = false;
        int num_samples = 0;
        bool plan_valid = false;
        bool weighted_checked = false;
        bool weighted_fallback = false;
        double executed_total_cost = std::numeric_limits<double>::infinity();
        double min_sat_gap = std::numeric_limits<double>::infinity();
    };

    using ControlSequence = std::vector<double>;
    struct PassingIteration {
        int positive = 0, negative = 0, selected_mode = 0, weighted_samples = 0;
        double effective_samples = 0.;
    };
    struct OptimizationEvidence {
        int horizon=0, samples_per_iteration=0, iterations=0;
        int evaluated=0, valid=0, feasible=0, weighted_checks=0, weighted_rejects=0, selected_steps=0;
        bool reroll_valid=false, selected_terminal=false;
        double effective_samples=0.;
        std::vector<double> best_verified_costs;
        std::vector<double> weighted_costs;
        std::vector<PassingIteration> passing_iterations;
        int output_passing_mode = 0;
        double raw_first_step_mean_rad = std::numeric_limits<double>::quiet_NaN();
        double clamped_first_step_mean_rad = std::numeric_limits<double>::quiet_NaN();
        bool used_warm_start = false;
        ControlSequence initial_mean;
        bool dual_center_used = false;
        ControlSequence secondary_initial_mean;
        int dual_a_valid = 0, dual_b_valid = 0;
        double dual_a_best_cost = std::numeric_limits<double>::infinity();
        double dual_b_best_cost = std::numeric_limits<double>::infinity();
        bool dual_center_a_feasible = false, dual_center_b_feasible = false;
        bool dual_opposite_dirs = false;
        bool dual_iter0_weighted_rejected = false;
        std::vector<int> iteration_valid_counts;
        std::vector<int> iteration_feasible_counts;
        std::vector<double> iteration_effective_samples;
        std::vector<double> iteration_feasible_weight_sums;
        std::vector<double> iteration_max_weights;
        std::vector<double> iteration_weighted_first_step_rad;
        std::vector<int> iteration_weighted_accepted;
        double selected_first_step_rad = std::numeric_limits<double>::quiet_NaN();
    };
    const OptimizationEvidence& optimizationEvidence() const { return optimization_evidence_; }
    const ControlSequence& getBestControls() const { return best_controls_; }
    struct Footstep {
        Eigen::Vector2d position;
        double yaw;
        char side;
    };
    // Support placements from the final verified replay, with physical target-foot sides.
    const std::vector<Footstep>& getBestFootsteps() const { return best_footsteps_; }

    MpcController();
    ~MpcController();

    void setParam(ros::NodeHandle &nh);
    void init();
    void reset();
    void resetWarmStart(const char* reason = "UNSPECIFIED");
    bool hasWarmStart() const { return warm_start_.size() == size_t(cfg_.horizon_steps); }
    bool dualCenterSamplingEnabled() const { return cfg_.dual_center_sampling_enable; }
    // Seed a missing proposal from current geometry; preserve a retained sequence.
    // plan() fully revalidates this proposal and never assumes it is safe.
    bool seedReference(const LFPC& base,const std::vector<Eigen::Vector2d>& reference);
    // Compute a secondary reference-seeded center for dual-center iteration-0 sampling
    // without overwriting warm_start_. Cleared automatically after plan().
    bool setSecondaryReferenceSeed(const LFPC& base, const std::vector<Eigen::Vector2d>& reference);
    void clearSecondaryReferenceSeed() { secondary_center_.clear(); }
    void setCollision(const CollisionDetection::Ptr &col);
    void setConvexCorridor(const std::vector<ConvexCorridor::Segment> &segments);
    void setTimedCorridor(const ConvexCorridor::TimeLayers& corridor);
    void setTimedGoalSection(const ConvexCorridor::TimeLayers& corridor,
                             double lookahead, const Eigen::Vector2d& final_goal, double final_radius,
                             bool point_only = false);
    bool hasTimedGoalSection() const { return !goal_intervals_.empty(); }
    bool hasTimedGoalPoint() const { return goal_point_only_; }
    struct TimedViolationStats {
        int steps = 0;
        int violated_steps = 0;
        double penalty_sum = 0.;
        double max_step_penalty = 0.;
        double first_step_penalty = 0.;
    };
    const TimedViolationStats& timedViolationStats() const { return last_timed_violation_; }
    int validTimedGoalSectionLayers() const {
        int count = 0;
        for (const auto& iv : goal_intervals_)
            if (std::isfinite(iv.lo) && std::isfinite(iv.hi) && iv.lo <= iv.hi) ++count;
        return count;
    }
    void clearConvexCorridor();
    bool setTimedPedestrians(const std::vector<TimedPedestrianCollision::Obstacle>& obstacles,
                             double observation_age);
    void clearTimedPedestrians();
    // Walking revalidates the support interval. STOP recovery also needs the
    // overlap witness. Strict callers reject overlaps in the checked interval.
    enum class AdmissionMode { Walking, StopRecovery, Strict };
    bool revalidateTimedPath(double observation_age, AdmissionMode mode = AdmissionMode::Strict);
    // Final admission only. Timed plans must contain the footprint centroid
    // throughout the first two support phases (or the shorter terminal plan).
    bool nextStepsFitTimeLayers() const;
    const TimedPedestrianCollision& timedCollision() const { return timed_collision_; }
    double timedObservationAge() const { return timed_observation_age_; }
    const std::vector<double>& getBestTimes() const { return best_times_; }
    const std::vector<double>& getBestYaws() const { return best_yaws_; }
    const HumanCaneFootprint::Config& footprintConfig() const { return cfg_.footprint; }
    int horizonSteps() const { return cfg_.horizon_steps; }
    bool timedCollisionEnabled() const { return cfg_.timed_collision_enable; }
    HumanCaneFootprint::Polygon robotFootprintAt(const Eigen::Vector2d&,double yaw) const;
    struct CollisionWitness {
        bool valid = false;
        Eigen::Vector2d com = Eigen::Vector2d::Zero();
        double future_time = 0., observation_age = 0.;
        double yaw = 0.;
    };
    const CollisionWitness& collisionWitness() const { return collision_witness_; }

    // One LFPC command, with spatial and optional time-synchronized hard checks.
    Eigen::Vector3d plan(const LFPC::Ptr &lfpc_base,
                         const Eigen::Vector3d &goal_pos,
                         const Eigen::Vector2d* final_goal = nullptr, double final_radius = 0.);

    // Return the best predicted CoM path from last plan (for visualization)
    std::vector<Eigen::Vector3d> getBestPath() const { return best_path_; }

    double lastPlanTimeMs() const { return last_plan_time_ms_; }

    bool lastPlanValid() const { return last_plan_valid_; }

    DebugMetrics getDebugMetrics() const { return last_debug_metrics_; }

    typedef shared_ptr<MpcController> Ptr;

private:
    friend class StaticMpcTestAccess;
    friend class MppiReplayAccess;
    Config cfg_;
    CollisionDetection::Ptr collision_;
    bool has_convex_corridor_ = false;
    std::vector<ConvexCorridor::Segment> convex_corridor_segments_;
    bool timed_corridor_active_ = false;
    struct CorridorWindow {
        double start, end;
        std::vector<ConvexCorridor::Segment> regions;
        std::vector<ConvexCorridor::BoundaryEdge> boundary;
    };
    std::vector<CorridorWindow> corridor_windows_;
    std::vector<ConvexCorridor::BoundaryEdge> corridor_boundary_;
    std::vector<ConvexCorridor::Segment> spatial_union_regions_;
    std::vector<ConvexCorridor::BoundaryEdge> spatial_union_boundary_;
    struct GoalInterval {
        double start, end, lo, hi;
    };
    std::vector<GoalInterval> goal_intervals_;
    bool goal_point_only_ = false;
    Eigen::Vector2d goal_section_center_ = Eigen::Vector2d::Zero();
    Eigen::Vector2d goal_section_forward_ = Eigen::Vector2d::Zero();

    struct Rollout {
        bool valid=false, spatial_feasible=false, terminal=false;
        int steps=0;
        int timed_violation_steps=0;
        size_t first_step_samples=0, admission_samples=0;
        double cost=std::numeric_limits<double>::infinity();
        double timed_penalty_sum=0.;
        double unified_penalty_sum=0.;
        double max_step_timed_penalty=0.;
        double first_step_timed_penalty=0.;
        double diag_steer_cost=0., diag_dapi_cost=0., diag_goal_dist_cost=0., diag_goal_bal_cost=0., diag_timed_cost=0.;
        int diag_reject_code=0; // 0=none, 1=foot_corridor, 2=com_corridor, 3=other
        std::vector<Eigen::Vector3d> path;
        std::vector<double> times;
        std::vector<double> yaws;
    };
    TimedViolationStats last_timed_violation_;
    OptimizationEvidence optimization_evidence_;
    ros::Publisher optimization_pub_;
    void publishOptimizationEvidence();
    ControlSequence warm_start_, secondary_center_, best_controls_;
    std::mt19937 rng_{0};
    std::normal_distribution<double> normal_dist_{0.,1.};
    std::uniform_real_distribution<double> uniform_dist_{0.,1.};
    bool buildReferenceSeed(const LFPC& base, const std::vector<Eigen::Vector2d>& reference,
                            ControlSequence& proposal) const;
    bool horizonTurnLimitActive() const;
    double maxTurnRad() const;
    double boundTurn(double angle) const;
    std::vector<ControlSequence> sampleSequences(const ControlSequence& mean,
                                                const ControlSequence& incumbent);
    std::vector<ControlSequence> sampleDualCenterSequences(const ControlSequence& mean_a,
                                                           const ControlSequence& mean_b,
                                                           size_t& split_a);
    std::vector<double> computeWeights(const std::vector<double>& costs) const;
    ControlSequence weightedUpdate(const std::vector<ControlSequence>& samples,
                                   const std::vector<double>& weights) const;
    const TimedPedestrianCollision::Obstacle* selectFocalPedestrian(
        const LFPC& base, const ControlSequence& proposal) const;
    int passingMode(const Rollout&, const TimedPedestrianCollision::Obstacle&) const;
    PassingIteration selectPassingGroup(const std::vector<double>& costs,
                                        const std::vector<int>& modes) const;
    Rollout rolloutSequence(const LFPC& base, const ControlSequence& controls,
                            const Eigen::Vector3d& goal, const Eigen::Vector2d* final_goal,
                            double final_radius, std::vector<Footstep>* footsteps = nullptr,
                            bool allow_spatial_violation = false);
    bool advance(LFPC& state, double action, std::vector<Eigen::Vector3d>& path,
                 double& elapsed, double& step_timed_penalty,
                 std::vector<double>* times = nullptr, std::vector<double>* yaws = nullptr,
                 std::vector<Footstep>* footsteps = nullptr, double* clearance = nullptr,
                 bool allow_spatial_violation = false, bool* step_spatial_feasible = nullptr,
                 double* step_unified_penalty = nullptr);
    bool corridorFree(const Eigen::Vector2d& position, double time, double* violation = nullptr) const;
    bool timeCoveredByCorridor(double time) const;
    double spatialUnionDistance(const Eigen::Vector2d& position, bool* inside = nullptr) const;
    double unifiedTipViolation(const Eigen::Vector2d& position, double time) const;
    enum class TimedPoint { Com, Foot, CaneTip };
    double timedCorridorPenalty(const Eigen::Vector2d& position, double time,
                                TimedPoint point = TimedPoint::Com) const;
    struct GoalSectionScore {
        double distance = 0.;
        double imbalance = 0.;
    };
    GoalSectionScore goalSectionScore(const Eigen::Vector2d& start, const Rollout& rollout) const;
    void prepareCorridorBoundary();
    HumanCaneFootprint::Polygon relativeFootprint(double yaw) const;
    HumanCaneFootprint::Polygon footprint_local_;
    bool timedFree(const Eigen::Vector2d& com, double future_time, double age,double yaw = 0.,
                   bool count_rejection = true);
    TimedPedestrianCollision timed_collision_;
    bool timed_input_valid_ = true;
    double timed_observation_age_ = 0.;
    Eigen::Vector2d timed_root_ = Eigen::Vector2d::Zero();
    double timed_root_yaw_ = 0.;
    CollisionWitness collision_witness_;
    double distanceToGoal(LFPC&,const Eigen::Vector3d&) const;
    // Best path from last plan
    std::vector<Eigen::Vector3d> best_path_;
    std::vector<double> best_times_;
    size_t first_step_samples_=0, admission_samples_=0;
    std::vector<double> best_yaws_;
    std::vector<Footstep> best_footsteps_;

    // Timing
    double last_plan_time_ms_;
    bool last_plan_valid_ = false;
    DebugMetrics last_debug_metrics_;

    // Bounded diagnostic output; never used by planning or sampling.
    ros::Publisher sample_vis_pub_;
    bool sample_vis_enable_ = true;
    int sample_vis_count_ = 20;
    void publishSampleTrajectories(
        const std::vector<std::vector<Eigen::Vector3d>> &paths,
        const Eigen::VectorXd &costs);


};

} // namespace cane_planner

#endif // _MPC_CONTROLLER_H_
