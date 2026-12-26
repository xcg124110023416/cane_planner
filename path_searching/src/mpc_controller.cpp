#include <path_searching/mpc_controller.h>
#include <cmath>
#include <cstdlib>
#include <algorithm>
#include <iomanip>
#include <sstream>
#include <visualization_msgs/MarkerArray.h>
#include <chrono>
#include <std_msgs/Float64MultiArray.h>
#include <Eigen/Geometry>

namespace cane_planner
{
namespace {
bool loopDiagEnabled()
{
    static const bool enabled = (std::getenv("CANE_MPPI_LOOP_DIAG") != nullptr &&
                                 std::string(std::getenv("CANE_MPPI_LOOP_DIAG")) == "1");
    return enabled;
}

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;

double shortestTurn(double angle)
{
    // Keep a steering cue on the shortest arc and avoid sweeping full revolutions.
    if (std::isfinite(angle) && std::abs(angle) > kPi)
        return std::remainder(angle, 2. * kPi);
    return angle;
}

double normalCdf(double z)
{
    constexpr double kInvSqrt2 = 0.70710678118654752440;
    return 0.5 * std::erfc(-z * kInvSqrt2);
}

// Acklam's rational approximation to the standard normal inverse CDF (error < 1.15e-9).
double inverseNormalCdf(double p)
{
    p = std::max(1e-12, std::min(1.0 - 1e-12, p));
    static constexpr double a[] = {
        -3.969683028665376e+01,  2.209460984245205e+02,
        -2.759285104469687e+02,  1.383577518672690e+02,
        -3.066479806614716e+01,  2.506628277459239e+00
    };
    static constexpr double b[] = {
        -5.447609879822406e+01,  1.615858368580409e+02,
        -1.556989798598866e+02,  6.680131188771972e+01,
        -1.328068155288572e+01
    };
    static constexpr double c[] = {
        -7.784894002430293e-03, -3.223964580411365e-01,
        -2.400758277161838e+00, -2.549732539343734e+00,
         4.374664141464968e+00,  2.938163982698783e+00
    };
    static constexpr double d[] = {
         7.784695709041462e-03,  3.224671290700398e-01,
         2.445134137142996e+00,  3.754408661907416e+00
    };
    constexpr double p_low = 0.02425;
    constexpr double p_high = 1.0 - p_low;
    if (p < p_low) {
        const double q = std::sqrt(-2.0 * std::log(p));
        return (((((c[0]*q+c[1])*q+c[2])*q+c[3])*q+c[4])*q+c[5]) /
               ((((d[0]*q+d[1])*q+d[2])*q+d[3])*q+1.0);
    }
    if (p <= p_high) {
        const double q = p - 0.5;
        const double r = q * q;
        return (((((a[0]*r+a[1])*r+a[2])*r+a[3])*r+a[4])*r+a[5])*q /
               (((((b[0]*r+b[1])*r+b[2])*r+b[3])*r+b[4])*r+1.0);
    }
    const double q = std::sqrt(-2.0 * std::log(1.0 - p));
    return -(((((c[0]*q+c[1])*q+c[2])*q+c[3])*q+c[4])*q+c[5]) /
            ((((d[0]*q+d[1])*q+d[2])*q+d[3])*q+1.0);
}

// Antithetic pair from TruncatedNormal(mean, sigma^2, [-limit, +limit]) via inverse CDF.
// Covers the full [-limit, +limit] support at any mean without boundary pile-up or range collapse.
std::pair<double, double> sampleTruncatedNormalPair(
    double mean, double sigma, double limit,
    std::mt19937& rng, std::uniform_real_distribution<double>& unif)
{
    const double clamped_mean = std::max(-limit, std::min(limit, mean));
    if (!(sigma > 1e-12) || !(limit > 0.0)) return {clamped_mean, clamped_mean};
    const double cdf_lo = normalCdf((-limit - clamped_mean) / sigma);
    const double cdf_hi = normalCdf((limit - clamped_mean) / sigma);
    const double span = cdf_hi - cdf_lo;
    if (!(span > 1e-12)) return {clamped_mean, clamped_mean};
    const double u = unif(rng);
    const double p1 = cdf_lo + u * span;
    const double p2 = cdf_lo + (1.0 - u) * span;
    const double x1 = std::max(-limit, std::min(limit, clamped_mean + sigma * inverseNormalCdf(p1)));
    const double x2 = std::max(-limit, std::min(limit, clamped_mean + sigma * inverseNormalCdf(p2)));
    return {x1, x2};
}
}

bool MpcController::horizonTurnLimitActive() const
{
    return cfg_.horizon_turn_limit_enable &&
           std::isfinite(cfg_.max_turn_deg) && cfg_.max_turn_deg > 0.;
}

double MpcController::maxTurnRad() const
{
    return cfg_.max_turn_deg * kDeg2Rad;
}

double MpcController::boundTurn(double angle) const
{
    const double wrapped = shortestTurn(angle);
    if (!horizonTurnLimitActive() || !std::isfinite(wrapped)) return wrapped;
    const double limit = maxTurnRad();
    return std::max(-limit, std::min(limit, wrapped));
}

MpcController::MpcController() : last_plan_time_ms_(0.0) {}
MpcController::~MpcController() = default;

void MpcController::setParam(ros::NodeHandle &nh)
{
    nh.param("mpc/sample_vis_enable", sample_vis_enable_, true);
    nh.param("mpc/sample_vis_count", sample_vis_count_, 20);
    sample_vis_count_ = std::max(0, std::min(sample_vis_count_, 50));
    sample_vis_pub_ = nh.advertise<visualization_msgs::MarkerArray>(
        "/mpc/sample_trajectories", 1);
    publishSampleTrajectories({}, Eigen::VectorXd());

    nh.param("mpc/horizon_steps", cfg_.horizon_steps, 6);
    nh.param("mpc/num_samples", cfg_.num_samples, 256);
    nh.param("mpc/mpc_iters", cfg_.mpc_iters, 2);
    nh.param("mpc/temperature", cfg_.temperature, 0.4);
    nh.param("mpc/sigma_api", cfg_.sigma_api, 0.35);
    nh.param("mpc/random_seed", cfg_.random_seed, 0);
    rng_.seed(cfg_.random_seed); normal_dist_.reset(); uniform_dist_.reset();
    optimization_pub_=nh.advertise<std_msgs::Float64MultiArray>("/mpc/optimization_evidence",1);

    nh.param("mpc/max_al", cfg_.max_al, 0.4);
    nh.param("mpc/min_al", cfg_.min_al, 0.05);
    nh.param("mpc/max_aw", cfg_.max_aw, 0.15);
    nh.param("mpc/horizon_turn_limit_enable", cfg_.horizon_turn_limit_enable, true);
    nh.param("mpc/dual_center_sampling_enable", cfg_.dual_center_sampling_enable, false);
    nh.param("mpc/first_step_turn_limit_deg", cfg_.max_turn_deg, 45.0);
    if (!std::isfinite(cfg_.max_turn_deg) || cfg_.max_turn_deg < 0.0) {
        ROS_WARN("[MPC] Invalid mpc/first_step_turn_limit_deg in MpcController; using 45.0 deg.");
        cfg_.max_turn_deg = 45.0;
    }



    nh.param("mpc/w_steer", cfg_.w_steer, 0.5);
    nh.param("mpc/w_goal", cfg_.w_goal, 10.0);
    nh.param("mpc/w_dapi", cfg_.w_dapi, 0.0);
    nh.param("mpc/goal_arrival_threshold", cfg_.goal_arrival_threshold, 0.3);
    nh.param("mpc/margin_cost_enable", cfg_.margin_cost_enable, false);
    nh.param("mpc/d_corridor_comfort", cfg_.d_corridor_comfort, .25);
    nh.param("mpc/w_corridor_margin", cfg_.w_corridor_margin, 6.);
    nh.param("mpc/passing_mode_enable", cfg_.passing_mode_enable, false);
    nh.param("mpc/passing_interact_dist", cfg_.passing_interact_dist, 2.8);
    nh.param("mpc/passing_min_winding", cfg_.passing_min_winding, .30);
    nh.param("mpc/passing_min_distance_change", cfg_.passing_min_distance_change, .10);

    nh.param("mpc/nominal_al", cfg_.nominal_al, 0.25);
    nh.param("mpc/nominal_aw", cfg_.nominal_aw, 0.1);
    nh.param("mpc/timed_collision_enable", cfg_.timed_collision_enable, true);
    nh.param("mpc/timed_rollout_reject", cfg_.timed_rollout_reject, false);
    nh.param("mpc/timed_corridor_violation_weight", cfg_.timed_corridor_violation_weight, 6.);
    nh.param("mpc/timed_goal_balance_weight", cfg_.timed_goal_balance_weight, 1.);
    if (!std::isfinite(cfg_.timed_goal_balance_weight) || cfg_.timed_goal_balance_weight<0.) {
        ROS_WARN("[MPC] Invalid timed goal balance weight; using 1.0");
        cfg_.timed_goal_balance_weight=1.;
    }
    nh.param("mpc/timed_robot_radius", cfg_.timed_robot_radius, 0.25);
    nh.param("mpc/unified_corridor_penalty_enable", cfg_.unified_corridor_penalty_enable, false);
    nh.param("mpc/unified_corridor_penalty_weight", cfg_.unified_corridor_penalty_weight, 3.0);
    nh.param("mpc/unified_corridor_penalty_eps", cfg_.unified_corridor_penalty_eps, 0.02);
    if (!std::isfinite(cfg_.unified_corridor_penalty_weight) || cfg_.unified_corridor_penalty_weight < 0.0) {
        ROS_WARN("[MPC] Invalid mpc/unified_corridor_penalty_weight; using 3.0.");
        cfg_.unified_corridor_penalty_weight = 3.0;
    }
    if (!std::isfinite(cfg_.unified_corridor_penalty_eps) || cfg_.unified_corridor_penalty_eps <= 0.0) {
        ROS_WARN("[MPC] Invalid mpc/unified_corridor_penalty_eps; using 0.02.");
        cfg_.unified_corridor_penalty_eps = 0.02;
    }
    nh.param("human_cane/enabled",cfg_.footprint.enabled,true);
    nh.param("human_cane/body_radius",cfg_.footprint.body_radius,.25);
    nh.param("human_cane/cane_length",cfg_.footprint.cane_length,.65);
    nh.param("human_cane/front_radius",cfg_.footprint.front_radius,.12);
    nh.param("human_cane/margin",cfg_.footprint.margin,.03);
    footprint_local_=HumanCaneFootprint::relative(cfg_.footprint,0.);

}

void MpcController::init()
{
    reset();
}

void MpcController::reset()
{
    resetWarmStart("INIT"); optimization_evidence_=OptimizationEvidence();
    best_path_.clear(); best_times_.clear(); best_yaws_.clear(); best_controls_.clear(); best_footsteps_.clear();
    clearTimedPedestrians();
    last_plan_valid_ = false;
    last_plan_time_ms_ = 0.0;
    last_debug_metrics_ = DebugMetrics();
    publishSampleTrajectories({}, Eigen::VectorXd());
    publishOptimizationEvidence();
}

void MpcController::resetWarmStart(const char* reason)
{
    const bool had_warm = !warm_start_.empty();
    warm_start_.clear();
    secondary_center_.clear();
    if (optimization_pub_ && had_warm) {
        ROS_INFO("[MPC warm_start] cleared reason=%s", reason ? reason : "UNSPECIFIED");
    }
}

bool MpcController::buildReferenceSeed(const LFPC& base, const std::vector<Eigen::Vector2d>& reference,
                                       ControlSequence& proposal) const
{
    proposal.clear();
    if(reference.size()<2 || cfg_.horizon_steps<1 || cfg_.horizon_steps>32)return false;
    for(const auto& p:reference)if(!p.allFinite())return false;
    LFPC state;state.copyState(base);size_t index=0;
    const bool diag = loopDiagEnabled();
    std::ostringstream diag_oss;
    if (diag) {
        diag_oss << std::fixed << std::setprecision(3) << "[LOOP_DIAG_SEED] [";
    }
    for(int i=0;i<cfg_.horizon_steps;++i) {
        const Eigen::Vector2d position=state.getCOMPos().head<2>();
        const double cur_yaw = state.getNextIterState()(2);
        double nearest=std::numeric_limits<double>::infinity();
        Eigen::Vector2d best_proj = reference[index];
        // Advance the copied model's projection too. Reusing segment zero after
        // passing its endpoint would steer the remaining proposal backwards.
        for(size_t j=index;j+1<reference.size();++j) {
            const Eigen::Vector2d edge=reference[j+1]-reference[j];
            if(edge.squaredNorm()<1e-18)continue;
            const auto projection=(reference[j]+std::max(0.,std::min(1.,
                (position-reference[j]).dot(edge)/edge.squaredNorm()))*edge).eval();
            const double distance=(position-projection).squaredNorm();
            if(distance<nearest) {nearest=distance;index=j;best_proj=projection;}
        }
        const auto ahead=ConvexCorridor::referencePath(reference,index,position,
            std::max(.5,2.*cfg_.nominal_al));
        if(ahead.empty())return false;
        const Eigen::Vector2d d=ahead.back()-state.getCOMPos().head<2>();
        const double ref_yaw=std::atan2(d.y(),d.x());
        const double error=ref_yaw-cur_yaw;
        const double wrapped=std::atan2(std::sin(error),std::cos(error));
        const double action=boundTurn(wrapped);
        if(!std::isfinite(action))return false;
        if (diag) {
            if (i > 0) diag_oss << ",";
            diag_oss << "{\"k\":" << i
                     << ",\"pos\":[" << position.x() << "," << position.y() << "]"
                     << ",\"yaw\":" << (cur_yaw * 180.0 / kPi)
                     << ",\"seg\":" << index
                     << ",\"proj\":[" << best_proj.x() << "," << best_proj.y() << "]"
                     << ",\"look\":[" << ahead.back().x() << "," << ahead.back().y() << "]"
                     << ",\"ref_yaw\":" << (ref_yaw * 180.0 / kPi)
                     << ",\"err_raw\":" << (wrapped * 180.0 / kPi)
                     << ",\"act\":" << (action * 180.0 / kPi) << "}";
        }
        proposal.push_back(action);
        state.SetCtrlParams(Eigen::Vector3d(cfg_.nominal_al,cfg_.nominal_aw,action));
        state.updateOneStep();state.prepareNextStep();
        if(!state.getCOMPos().allFinite())return false;
    }
    if (diag) {
        diag_oss << "]";
        ROS_INFO("%s", diag_oss.str().c_str());
    }
    return proposal.size() == size_t(cfg_.horizon_steps);
}

bool MpcController::seedReference(const LFPC& base,const std::vector<Eigen::Vector2d>& reference)
{
    if(!warm_start_.empty())return true;
    resetWarmStart();
    ControlSequence proposal;
    if(!buildReferenceSeed(base,reference,proposal))return false;
    warm_start_=std::move(proposal);return true;
}

bool MpcController::setSecondaryReferenceSeed(const LFPC& base,const std::vector<Eigen::Vector2d>& reference)
{
    secondary_center_.clear();
    if(!cfg_.dual_center_sampling_enable || warm_start_.size()!=size_t(cfg_.horizon_steps))return false;
    ControlSequence proposal;
    if(!buildReferenceSeed(base,reference,proposal))return false;
    secondary_center_=std::move(proposal);
    return true;
}

void MpcController::publishSampleTrajectories(
    const std::vector<std::vector<Eigen::Vector3d>> &paths,
    const Eigen::VectorXd &costs)
{
    if (!sample_vis_pub_)
        return;

    visualization_msgs::MarkerArray msg;
    visualization_msgs::Marker marker;
    marker.header.frame_id = "world";
    marker.header.stamp = ros::Time::now();
    // This dedicated topic owns its markers. Clear old IDs even if disabled,
    // reset, or publishing fewer samples than on the previous frame.
    marker.action = visualization_msgs::Marker::DELETEALL;
    msg.markers.push_back(marker);
    const int available = std::min(static_cast<int>(paths.size()),
                                   static_cast<int>(costs.size()));
    const int count = sample_vis_enable_ ? std::min(sample_vis_count_, available) : 0;
    marker.ns = "mpc_sample_trajectories";
    marker.action = visualization_msgs::Marker::ADD;
    marker.type = visualization_msgs::Marker::LINE_STRIP;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.015;
    marker.color.a = 0.65;
    marker.lifetime = ros::Duration(0.5);
    for (int i = 0; i < count; ++i)
    {
        // Uniform original indices, not top-cost ranking and no RNG draws.
        const int k = count > 1 ? static_cast<int>(
            static_cast<size_t>(i) * (available - 1) / (count - 1)) : 0;
        marker.id = k;
        const bool finite_cost = std::isfinite(costs(k));
        marker.color.r = finite_cost ? 0.0 : 1.0;
        marker.color.g = finite_cost ? 0.7 : 0.4;
        marker.color.b = finite_cost ? 1.0 : 0.0;
        marker.points.clear();
        // Copy only real computed CoM points. Rejected/early-arrival paths
        // may be shorter than the configured horizon; never extend them.
        for (const auto &pt : paths[k])
        {
            geometry_msgs::Point p;
            p.x = pt.x();
            p.y = pt.y();
            p.z = pt.z();
            marker.points.push_back(p);
        }
        if (marker.points.size() >= 2)
            msg.markers.push_back(marker);
    }
    sample_vis_pub_.publish(msg);
}

void MpcController::setCollision(const CollisionDetection::Ptr &col)
{
    collision_ = col;
}

void MpcController::setConvexCorridor(const std::vector<ConvexCorridor::Segment> &segments)
{
    timed_corridor_active_ = false;
    corridor_windows_.clear();
    goal_intervals_.clear();
    convex_corridor_segments_ = segments;
    has_convex_corridor_ = !segments.empty() && std::all_of(
        segments.begin(), segments.end(), [](const ConvexCorridor::Segment &segment) {
            if (!segment.static_feasible || segment.halfspaces.size() < 3 ||
                !segment.center.allFinite())
                return false;
            return std::all_of(segment.halfspaces.begin(), segment.halfspaces.end(),
                [](const ConvexCorridor::Halfspace &h) {
                    return h.normal.allFinite() && h.normal.norm() > 1e-9 &&
                           std::isfinite(h.offset);
                });
        });
}

void MpcController::setTimedCorridor(const ConvexCorridor::TimeLayers& corridor)
{
    timed_corridor_active_ = true;
    corridor_windows_.clear();
    goal_intervals_.clear();
    goal_point_only_ = false;
    for (const auto& layer : corridor.layers) {
        CorridorWindow window{layer.start, layer.end, {}, {}};
        for (const auto& region : layer.regions) {
            if (region.static_feasible && region.halfspaces.size() >= 3 && region.center.allFinite())
                window.regions.push_back(region);
        }
        window.boundary = ConvexCorridor::unionBoundary(window.regions);
        corridor_windows_.push_back(std::move(window));
    }
}

void MpcController::setTimedGoalSection(const ConvexCorridor::TimeLayers& corridor,
                                        double lookahead, const Eigen::Vector2d& final_goal, double final_radius,
                                        bool point_only)
{
    goal_intervals_.clear();
    goal_point_only_ = false;
    if (!timed_corridor_active_ || corridor.reference.size()<2 || !(lookahead>0.)) return;
    const auto& reference=corridor.reference;
    size_t edge_idx=0;
    double remaining=lookahead;
    for (;edge_idx+2<reference.size();++edge_idx) {
        const double length=(reference[edge_idx+1]-reference[edge_idx]).norm();
        if (remaining<=length) break;
        remaining-=length;
    }
    const Eigen::Vector2d edge=reference[edge_idx+1]-reference[edge_idx];
    const double length=edge.norm();
    if (!(length>1e-6)) return;
    goal_section_forward_=edge/length;
    goal_section_center_=reference[edge_idx]+std::min(remaining,length)*goal_section_forward_;
    if ((goal_section_center_-final_goal).norm()<=final_radius ||
        (goal_section_center_-reference.front()).dot(goal_section_forward_)<=1e-6) return;
    if (point_only) {
        goal_point_only_ = true;
        return;
    }
    const Eigen::Vector2d lateral(-goal_section_forward_.y(),goal_section_forward_.x());
    const double inf=std::numeric_limits<double>::infinity();
    bool usable=false;
    for (const auto& layer:corridor.layers) {
        GoalInterval interval{layer.start,layer.end,inf,-inf};
        bool found_downstream=false;
        double down_lo=inf, down_hi=-inf;
        for (const auto& region:layer.regions) {
            if (!region.static_feasible || region.halfspaces.size()<3 || !region.center.allFinite()) continue;
            double lo=-inf,hi=inf;
            bool intersects=true;
            for (const auto& face:region.halfspaces) {
                const double slope=face.normal.dot(lateral);
                const double slack=face.offset-face.normal.dot(goal_section_center_);
                if (slope>1e-9) hi=std::min(hi,slack/slope);
                else if (slope<-1e-9) lo=std::max(lo,slack/slope);
                else if (slack<-1e-6) { intersects=false; break; }
            }
            if (intersects && std::isfinite(lo) && std::isfinite(hi) && lo<=hi+1e-9) {
                const double a=std::min(lo,hi), b=std::max(lo,hi);
                // Pick the downstream-most region whose slice contains p_look (u = 0)
                // instead of merging upstream wide-area regions into a corner union.
                if (a<=1e-6 && b>=-1e-6) {
                    down_lo=a;
                    down_hi=b;
                    found_downstream=true;
                }
            }
        }
        if (found_downstream) {
            interval.lo=down_lo;
            interval.hi=down_hi;
            usable=true;
        }
        goal_intervals_.push_back(interval);
    }
    if (!usable) goal_intervals_.clear();
}

void MpcController::clearConvexCorridor()
{
    has_convex_corridor_ = false;
    convex_corridor_segments_.clear();
    timed_corridor_active_ = false;
    corridor_windows_.clear();
    corridor_boundary_.clear();
    spatial_union_regions_.clear();
    spatial_union_boundary_.clear();
    goal_intervals_.clear();
    goal_point_only_ = false;
}

// =========================================================================
// Main API
// =========================================================================

void MpcController::publishOptimizationEvidence()
{
    if(!optimization_pub_) return;
    const auto& e=optimization_evidence_;
    const auto finite=[](double x){return std::isfinite(x)?x:-1.;};
    std_msgs::Float64MultiArray msg;
    msg.data={1.,double(e.horizon),double(e.samples_per_iteration),double(e.iterations),
        double(e.evaluated),double(e.valid),double(e.weighted_checks),double(e.weighted_rejects),
        e.effective_samples,double(e.selected_steps),e.selected_terminal?1.:0.,e.reroll_valid?1.:0.,
        finite(last_debug_metrics_.best_total_cost),finite(last_debug_metrics_.executed_total_cost)};
    for(double cost:e.best_verified_costs)msg.data.push_back(finite(cost));
    for(double cost:e.weighted_costs)msg.data.push_back(finite(cost));
    std_msgs::MultiArrayDimension d;
    d.label="lfpc_mppi_v1;0=version,1=horizon,2=samples_per_iter,3=iters,4=sampled,5=valid,6=weighted_checks,7=weighted_rejects,8=ESS,9=selected_steps,10=terminal,11=reroll_valid,12=best_verified_cost,13=executed_cost;then[iter_best_costs],[iter_weighted_costs];-1=unavailable";
    if (cfg_.margin_cost_enable) {
        msg.data.push_back(finite(last_debug_metrics_.min_sat_gap));
        msg.data.push_back(std::isfinite(last_debug_metrics_.min_sat_gap) ? timed_observation_age_ : -1.);
        d.label += ";tail[min_sat_gap_m,sat_gap_observation_age_s]";
    }
    if (cfg_.passing_mode_enable) {
        msg.data.push_back(e.output_passing_mode);
        for (const auto& iteration : e.passing_iterations) {
            msg.data.insert(msg.data.end(), {double(iteration.positive), double(iteration.negative),
                double(iteration.selected_mode), double(iteration.weighted_samples), iteration.effective_samples});
        }
        d.label += ";passing[output_mode,then per iteration(positive,negative,selected_mode,weighted_samples,ESS)]";
    }
    d.size=d.stride=msg.data.size();msg.layout.dim.push_back(d);
    optimization_pub_.publish(msg);
}

double MpcController::distanceToGoal(LFPC& state,const Eigen::Vector3d& goal) const
{return (state.getCOMPos().head<2>()-goal.head<2>()).norm();}

bool MpcController::setTimedPedestrians(
    const std::vector<TimedPedestrianCollision::Obstacle>& obstacles, double age)
{
    clearTimedPedestrians();
    if (!cfg_.timed_collision_enable || obstacles.empty()) return true;
    timed_observation_age_ = age;
    timed_input_valid_ = (cfg_.footprint.enabled?timed_collision_.bind(obstacles,HumanCaneFootprint::relative(cfg_.footprint,0.)):
                         timed_collision_.bind(obstacles, cfg_.timed_robot_radius)) &&
                         std::isfinite(age) && age >= 0.;
    return timed_input_valid_;
}

void MpcController::clearTimedPedestrians()
{
    timed_collision_.clear(); timed_input_valid_ = true; timed_observation_age_ = 0.;
    collision_witness_ = CollisionWitness();
}

bool MpcController::timedFree(const Eigen::Vector2d& com, double time, double age,double yaw,
                              bool count_rejection)
{
    if (timed_collision_.empty() && timed_input_valid_) return true;
    ++last_debug_metrics_.timed_collision_checks;
    if (timed_input_valid_ && timed_collision_.intersects(com, age+time,cfg_.footprint.enabled?yaw:0.) == false) return true;
    if(count_rejection)++last_debug_metrics_.dynamic_reject_count;
    // Keep one bounded witness, not every rejected rollout sample.
    if (!collision_witness_.valid) collision_witness_ = {true, com, time, age,yaw};
    return false;
}

bool MpcController::revalidateTimedPath(double age, AdmissionMode mode)
{
    if (!last_plan_valid_) return false;
    if (timed_collision_.empty() && timed_input_valid_) return true;
    const bool reject_overlap = mode == AdmissionMode::Strict;
    const bool check_overlap = mode != AdmissionMode::Walking || cfg_.timed_rollout_reject;
    last_debug_metrics_.timed_execution_checked = check_overlap;
    const size_t checked_samples = cfg_.timed_rollout_reject ? best_path_.size() : first_step_samples_;
    const bool valid = timed_input_valid_ && std::isfinite(age) && age >= 0. &&
                       best_path_.size() == best_times_.size() && best_path_.size()==best_yaws_.size() &&
                       checked_samples > 0 && checked_samples <= best_path_.size();
    // The execution-epoch witness takes precedence over an older search witness.
    collision_witness_ = CollisionWitness();
    bool safe = check_overlap && valid && timedFree(timed_root_,0.,age,timed_root_yaw_,reject_overlap);
    for (size_t i=0; safe && i<checked_samples; ++i)
        safe = timedFree(best_path_[i].head<2>(), best_times_[i], age,best_yaws_[i],reject_overlap);
    last_debug_metrics_.timed_execution_safe = safe;
    const bool admitted = valid && (safe || !reject_overlap);
    if (admitted) timed_observation_age_ = age;
    else {
        last_plan_valid_ = last_debug_metrics_.plan_valid = false;
        best_path_.clear(); best_times_.clear(); best_yaws_.clear(); best_controls_.clear(); best_footsteps_.clear();
    }
    return admitted;
}

double MpcController::timedCorridorYieldDuration(double delay) const
{
    if (!last_plan_valid_ || !timed_corridor_active_ || !cfg_.footprint.enabled ||
        corridor_windows_.size()<2 || first_step_samples_==0 || !std::isfinite(delay) || delay<0.) return 0.;
    constexpr double epsilon=1e-9;
    const auto& windows=corridor_windows_;
    const auto fits=[](const CorridorWindow& window, const Eigen::Vector2d& position,
                       const HumanCaneFootprint::Polygon& footprint) {
        return ConvexCorridor::containsFootprintInUnion(window.regions,window.boundary,position,footprint);
    };

    // Find where the selected trajectory first loses time-layer containment.
    size_t blocked_sample=0,blocked_window=0;
    for (;blocked_sample<best_times_.size();++blocked_sample) {
        const double time=delay+best_times_[blocked_sample];
        if(time>windows.back().end+epsilon)return 0.;
        const auto shape=relativeFootprint(best_yaws_[blocked_sample]);
        const auto position=best_path_[blocked_sample].head<2>();
        for (blocked_window=0;blocked_window<windows.size();++blocked_window) {
            const auto& window=windows[blocked_window];
            if(time>=window.start-epsilon && time<=window.end+epsilon && !fits(window,position,shape))break;
        }
        if(blocked_window<windows.size())break;
    }
    if(blocked_sample==best_times_.size())return 0.;

    const auto blocked_position=best_path_[blocked_sample].head<2>();
    const auto blocked_shape=relativeFootprint(best_yaws_[blocked_sample]);
    // A position missing from every layer can be outside the spatial coverage.
    // Waiting is for a time-dependent constriction, which has evidence of access in another layer.
    if(std::none_of(windows.begin(),windows.end(),[&](const CorridorWindow& window) {
        return fits(window,blocked_position,blocked_shape);
    })) return 0.;
    size_t clear_window=blocked_window+1;
    while(clear_window<windows.size() && !fits(windows[clear_window],blocked_position,blocked_shape))++clear_window;

    const auto can_hold=[&](const Eigen::Vector2d& position,double yaw,double time,double reserve) {
        const auto shape=relativeFootprint(yaw);
        for(size_t i=0;i<clear_window;++i) {
            const auto& window=windows[i];
            if(window.end+epsilon<time)continue;
            if(!fits(window,position,shape) || (reserve>0. &&
               ConvexCorridor::footprintClearance(window.boundary,position,shape,reserve)<reserve-epsilon))return false;
        }
        return true;
    };
    if(!can_hold(timed_root_,timed_root_yaw_,delay,0.))return 0.;

    // Keep the next step if its certified prefix reaches a later place to wait.
    const double step_time=best_times_[first_step_samples_-1];
    // The next admission can only happen after one support phase. Leave room
    // for the pedestrian boundary to move while walking to a waiting pose.
    double reserve=0.;
    for(const auto& obstacle:timed_collision_.obstacles())
        reserve=std::max(reserve,step_time*obstacle.velocity.norm());
    double step_end=step_time;
    for(size_t i=0;i<blocked_sample;++i) {
        if(std::abs(best_times_[i]-step_end)>epsilon)continue;
        if(can_hold(best_path_[i].head<2>(),best_yaws_[i],delay+step_end,reserve))return 0.;
        step_end+=step_time;
    }
    return windows[clear_window-1].end-delay;
}

HumanCaneFootprint::Polygon MpcController::robotFootprintAt(const Eigen::Vector2d& p,double yaw) const {
    if(cfg_.footprint.enabled) {auto shape=relativeFootprint(yaw);for(auto& v:shape)v+=p;return shape;}
    TimedPedestrianCollision checker;if(!checker.bind({},cfg_.timed_robot_radius))return {};
    auto shape=checker.robotFootprint();for(auto& v:shape)v+=p;return shape;
}
HumanCaneFootprint::Polygon MpcController::relativeFootprint(double yaw) const {
    const auto& local=footprint_local_;
    if(local.empty())return HumanCaneFootprint::relative(cfg_.footprint,yaw);
    const Eigen::Rotation2Dd rotation(yaw);HumanCaneFootprint::Polygon shape;shape.reserve(local.size());
    for(const auto& v:local)shape.push_back(rotation*v);
    return shape;
}
bool MpcController::corridorFree(const Eigen::Vector2d& p, double time, double* violation) const
{
    if (violation) *violation = std::numeric_limits<double>::infinity();
    if (!p.allFinite() || !std::isfinite(time)) return false;
    const auto in_union = [&](const std::vector<ConvexCorridor::Segment>& regions) {
        for (const auto& region : regions)
            if (ConvexCorridor::contains(region, p, 1e-6)) return true;
        if (violation)
            for (const auto& region : regions) *violation = std::min(*violation, ConvexCorridor::violation(region, p));
        return false;
    };
    if (!timed_corridor_active_) return in_union(convex_corridor_segments_);
    bool matched = false;
    for (const auto& window : corridor_windows_) {
        // At a shared time boundary the pose must fit both adjacent windows.
        if (!(time >= window.start - 1e-9 && time <= window.end + 1e-9)) continue;
        matched = true;
        if (!in_union(window.regions)) return false;
    }
    return matched;
}

double MpcController::timedCorridorPenalty(const Eigen::Vector2d& p, double time,
                                           TimedPoint point) const
{
    const bool require_spatial_union = point != TimedPoint::CaneTip;
    const double infinity = std::numeric_limits<double>::infinity();
    if (!p.allFinite() || !std::isfinite(time) || time < 0.) return require_spatial_union ? infinity : 0.;
    const auto contains = [&](const CorridorWindow& window) {
        return std::any_of(window.regions.begin(),window.regions.end(),[&](const ConvexCorridor::Segment& region) {
            return ConvexCorridor::contains(region,p,1e-6);
        });
    };
    bool matched = false;
    double distance_squared = 0.;
    for (const auto& window : corridor_windows_) {
        if (!(time >= window.start - 1e-9 && time <= window.end + 1e-9)) continue;
        matched = true;
        // COM and foot require time coverage and spatial containment only.
        if (require_spatial_union)
            return std::any_of(corridor_windows_.begin(),corridor_windows_.end(),contains) ? 0. : infinity;
        if (contains(window)) continue;
        // Treat an empty prediction layer like a one-metre violation.
        const double outside = window.boundary.empty() ? 1. :
            ConvexCorridor::squaredDistanceToBoundary(window.boundary,p);
        distance_squared = std::max(distance_squared,outside);
    }
    if (!matched) return require_spatial_union ? infinity : 0.;
    return std::sqrt(distance_squared) / (1. + time);
}

MpcController::GoalSectionScore MpcController::goalSectionScore(
    const Eigen::Vector2d& start, const Rollout& rollout) const
{
    const Eigen::Vector2d lateral(-goal_section_forward_.y(),goal_section_forward_.x());
    const auto score_at=[&](const Eigen::Vector2d& point,double time) {
        const double offset=lateral.dot(point-goal_section_center_);
        GoalSectionScore score;
        if (goal_point_only_) {
            score.distance=std::abs(offset);
            return score;
        }
        for (const auto& interval:goal_intervals_) {
            if (time<interval.start-1e-9 || time>interval.end+1e-9) continue;
            if (interval.lo>interval.hi) {
                // Match the one-metre violation for an absent time-layer region.
                score.distance=std::max(score.distance,1.);
                continue;
            }
            const double left=offset-interval.lo, right=interval.hi-offset;
            score.distance=std::max({score.distance,-left,-right});
            const double width=interval.hi-interval.lo;
            if (width>1e-9) {
                const double ratio=std::min(1.,std::abs(left-right)/width);
                const double square=ratio*ratio;
                score.imbalance=std::max(score.imbalance,square*square);
            }
        }
        return score;
    };
    Eigen::Vector2d previous=start,furthest=start;
    double previous_time=0.,furthest_time=0.;
    double previous_remaining=(goal_section_center_-start).dot(goal_section_forward_);
    double best_remaining=previous_remaining;
    for (size_t i=0;i<rollout.path.size();++i) {
        const Eigen::Vector2d point=rollout.path[i].head<2>();
        const double time=rollout.times[i];
        const double remaining=(goal_section_center_-point).dot(goal_section_forward_);
        if (previous_remaining>0. && remaining<=0.) {
            const double fraction=previous_remaining/(previous_remaining-remaining);
            auto score=score_at(previous+fraction*(point-previous),previous_time+fraction*(time-previous_time));
            if (rollout.terminal) score.distance=0.;
            return score;
        }
        if (remaining<best_remaining) {
            best_remaining=remaining;
            furthest=point;
            furthest_time=time;
        }
        previous=point;
        previous_time=time;
        previous_remaining=remaining;
    }
    // A rollout ending at the goal only pays for a section it actually crossed.
    if (rollout.terminal) return {};
    auto score=score_at(furthest,furthest_time);
    score.distance=std::hypot(std::max(0.,best_remaining),score.distance);
    return score;
}


bool MpcController::timeCoveredByCorridor(double time) const
{
    if (!std::isfinite(time) || time < 0.) return false;
    if (!timed_corridor_active_) return true;
    for (const auto& window : corridor_windows_) {
        if (time >= window.start - 1e-9 && time <= window.end + 1e-9) return true;
    }
    return false;
}

double MpcController::spatialUnionDistance(const Eigen::Vector2d& p, bool* inside) const
{
    if (inside) *inside = false;
    if (!p.allFinite()) return std::numeric_limits<double>::infinity();
    for (const auto& region : spatial_union_regions_) {
        if (ConvexCorridor::contains(region, p, 1e-6)) {
            if (inside) *inside = true;
            return 0.0;
        }
    }
    if (spatial_union_boundary_.empty()) return 1.0;
    const double d2 = ConvexCorridor::squaredDistanceToBoundary(spatial_union_boundary_, p);
    return std::isfinite(d2) ? std::sqrt(std::max(0.0, d2)) : 1.0;
}

double MpcController::unifiedTipViolation(const Eigen::Vector2d& p, double time) const
{
    if (!p.allFinite() || !std::isfinite(time) || time < 0.) return 0.0;
    if (timed_corridor_active_) {
        const double v = timedCorridorPenalty(p, time, TimedPoint::CaneTip);
        return std::isfinite(v) ? v : 0.0;
    }
    return spatialUnionDistance(p) / (1.0 + time);
}

void MpcController::prepareCorridorBoundary()
{
    corridor_boundary_.clear();
    spatial_union_regions_.clear();
    spatial_union_boundary_.clear();
    if (!timed_corridor_active_ && cfg_.margin_cost_enable && cfg_.d_corridor_comfort > 0. && cfg_.w_corridor_margin > 0.)
        corridor_boundary_ = ConvexCorridor::unionBoundary(convex_corridor_segments_);
    if (cfg_.unified_corridor_penalty_enable) {
        if (timed_corridor_active_) {
            for (const auto& window : corridor_windows_) {
                for (const auto& region : window.regions)
                    spatial_union_regions_.push_back(region);
            }
        } else {
            spatial_union_regions_ = convex_corridor_segments_;
        }
        auto raw_boundary = ConvexCorridor::unionBoundary(spatial_union_regions_);
        // Deduplicate coincident outer edges shared across time layers to keep
        // squaredDistanceToBoundary fast across all sampled rollouts.
        spatial_union_boundary_.reserve(raw_boundary.size());
        constexpr double kEdgeTol2 = 1e-16;
        for (const auto& edge : raw_boundary) {
            bool dup = false;
            for (const auto& kept : spatial_union_boundary_) {
                if (((edge.a - kept.a).squaredNorm() <= kEdgeTol2 && (edge.b - kept.b).squaredNorm() <= kEdgeTol2) ||
                    ((edge.a - kept.b).squaredNorm() <= kEdgeTol2 && (edge.b - kept.a).squaredNorm() <= kEdgeTol2)) {
                    dup = true;
                    break;
                }
            }
            if (!dup) spatial_union_boundary_.push_back(edge);
        }
    }
}

bool MpcController::advance(LFPC& state,double action,std::vector<Eigen::Vector3d>& path,
                            double& elapsed,double& step_timed_penalty,
                            std::vector<double>* times,std::vector<double>* yaws,
                            std::vector<Footstep>* footsteps, double* clearance,
                            bool allow_spatial_violation, bool* step_spatial_feasible,
                            double* step_unified_penalty)
{
    if (step_spatial_feasible) *step_spatial_feasible = true;
    if (step_unified_penalty) *step_unified_penalty = 0.0;
    const size_t previous_samples = state.getStepCOMPath().size();
    const double phase_start = state.getPhaseTime();
    const double initial_yaw=state.getNextIterState()(2);
    const Eigen::Vector3d initial_com=state.getCOMPos();
    const bool unified_mode = cfg_.unified_corridor_penalty_enable;
    double d_com_k = 0.0, d_foot_k = 0.0, d_tip_k = 0.0;
    bool step_feasible = true;
    auto in_corridor=[&](const Eigen::Vector2d& p, double time, TimedPoint point) {
        last_debug_metrics_.corridor_evaluated=true;
        double violation = std::numeric_limits<double>::infinity();
        if (timed_corridor_active_) {
            const double penalty = timedCorridorPenalty(p, time, point);
            if (std::isfinite(penalty)) {
                step_timed_penalty = std::max(step_timed_penalty, penalty);
                return true;
            }
        } else if (corridorFree(p,time,&violation)) {
            return true;
        }
        last_debug_metrics_.max_convex_corridor_violation=std::max(last_debug_metrics_.max_convex_corridor_violation,violation);
        ++last_debug_metrics_.convex_corridor_reject_count;return false;
    };
    auto eval_spatial_unified = [&](const Eigen::Vector2d& p, double time, double& d_obj) {
        last_debug_metrics_.corridor_evaluated = true;
        bool inside = false;
        const double dist = spatialUnionDistance(p, &inside);
        const bool covered = timeCoveredByCorridor(time);
        if (inside && covered) return true;
        step_feasible = false;
        const double eff_dist = inside ? 1.0 : dist;
        last_debug_metrics_.max_convex_corridor_violation =
            std::max(last_debug_metrics_.max_convex_corridor_violation, eff_dist);
        ++last_debug_metrics_.convex_corridor_reject_count;
        if (!allow_spatial_violation) return false;
        d_obj = std::max(d_obj, eff_dist / (1.0 + std::max(0.0, time)));
        return true;
    };
    if(cfg_.footprint.enabled) {
        // LFPC changes torso yaw at a step boundary. Sample the swept yaw there;
        // retain these model-time-zero poses for execution-age revalidation.
        const int rotations=std::max(1,int(std::ceil(std::abs(action)/.0872664625997165)));
        for(int i=1;i<=rotations;++i) {
            const double yaw=initial_yaw+(i==rotations ? action : action*double(i)/rotations);
            if (unified_mode) {
                const Eigen::Vector2d tip = initial_com.head<2>() +
                    cfg_.footprint.cane_length * Eigen::Vector2d(std::cos(yaw), std::sin(yaw));
                d_tip_k = std::max(d_tip_k, unifiedTipViolation(tip, elapsed));
            } else if (timed_corridor_active_) {
                const Eigen::Vector2d tip = initial_com.head<2>() +
                    cfg_.footprint.cane_length * Eigen::Vector2d(std::cos(yaw), std::sin(yaw));
                step_timed_penalty = std::max(step_timed_penalty, timedCorridorPenalty(tip, elapsed, TimedPoint::CaneTip));
            }
            if (cfg_.timed_rollout_reject && !timedFree(initial_com.head<2>(),elapsed,timed_observation_age_,yaw)) return false;
            if (action != 0. && clearance && *clearance > 0.) {
                *clearance = ConvexCorridor::footprintClearance(corridor_boundary_, initial_com.head<2>(),
                                                                relativeFootprint(yaw), *clearance);
            }
            path.push_back(initial_com);if(times)times->push_back(elapsed);if(yaws)yaws->push_back(yaw);
        }
    }
    state.SetCtrlParams(Eigen::Vector3d(cfg_.nominal_al,cfg_.nominal_aw,action));
    state.updateOneStep();
    const auto points=state.getStepCOMPath();
    const auto& phases=state.getStepCOMTimes();
    if(points.size()<=previous_samples || phases.size()!=points.size() ||
       !state.getCOMPos().allFinite()) {
        ++last_debug_metrics_.static_reject_count;return false;
    }
    const double t_foot = elapsed + 0.5 * (phases.back() - phase_start);
    if (unified_mode) {
        if (!eval_spatial_unified(state.getFootPosition(), t_foot, d_foot_k)) return false;
    } else {
        if (!in_corridor(state.getFootPosition(), t_foot, TimedPoint::Foot)) return false;
    }
    const double walk_yaw = state.getNextIterState()(2);
    const Eigen::Vector2d walk_tip_offset = cfg_.footprint.enabled ?
        (cfg_.footprint.cane_length * Eigen::Vector2d(std::cos(walk_yaw), std::sin(walk_yaw))).eval() :
        Eigen::Vector2d::Zero();
    const auto walking_shape = clearance && *clearance > 0. ?
        relativeFootprint(walk_yaw) : HumanCaneFootprint::Polygon{};
    for(size_t i=previous_samples;i<points.size();++i) {
        const Eigen::Vector2d p=points[i].head<2>();
        const double time=elapsed+phases[i]-phase_start;
        if (!std::isfinite(time) || time<=elapsed) return false;
        if (unified_mode) {
            if (!eval_spatial_unified(p, time, d_com_k)) return false;
            if (cfg_.footprint.enabled)
                d_tip_k = std::max(d_tip_k, unifiedTipViolation(p + walk_tip_offset, time));
        } else {
            if(!in_corridor(p,time,TimedPoint::Com))return false;
            if (timed_corridor_active_ && cfg_.footprint.enabled) {
                step_timed_penalty = std::max(step_timed_penalty,
                    timedCorridorPenalty(p + walk_tip_offset, time, TimedPoint::CaneTip));
            }
        }
        if (cfg_.timed_rollout_reject && !timedFree(p,time,timed_observation_age_,walk_yaw)) return false;
        if (clearance && *clearance > 0.)
            *clearance = ConvexCorridor::footprintClearance(corridor_boundary_, p, walking_shape, *clearance);
    }
    if (unified_mode) {
        const auto sat = [&](double d) {
            return (d > 0.0) ? (cfg_.unified_corridor_penalty_weight * d / (d + cfg_.unified_corridor_penalty_eps)) : 0.0;
        };
        if (step_unified_penalty) *step_unified_penalty = sat(d_com_k) + sat(d_foot_k) + sat(d_tip_k);
        step_timed_penalty = std::max(step_timed_penalty, d_tip_k);
        if (step_spatial_feasible) *step_spatial_feasible = step_feasible;
    }
    for(size_t i=previous_samples;i<points.size();++i) {
        path.push_back(points[i]);
        if(times) times->push_back(elapsed+phases[i]-phase_start);
        if(yaws)yaws->push_back(state.getNextIterState()(2));
    }
    elapsed += phases.back()-phase_start;
    if(footsteps) {
        // Legacy LEFT_LEG uses -aw along local y; RIGHT_LEG uses +aw.
        // Decode the target-foot side without changing the LFPC dynamics.
        const char side=state.getSupportFeet()==LEFT_LEG?RIGHT_LEG:LEFT_LEG;
        footsteps->push_back({state.getFootPosition(),state.getNextIterState()(2),side});
    }
    state.prepareNextStep();return true;
}

std::vector<MpcController::ControlSequence> MpcController::sampleSequences(
    const ControlSequence& mean,const ControlSequence& incumbent)
{
    ControlSequence bounded_mean = mean;
    for (double& action : bounded_mean) action = boundTurn(action);
    std::vector<ControlSequence> samples(cfg_.num_samples,bounded_mean);
    if(samples.size()>1) {
        if (incumbent.size()==bounded_mean.size()) {
            samples[1]=incumbent;
            for (double& action : samples[1]) action = boundTurn(action);
        } else {
            samples[1]=ControlSequence(bounded_mean.size(),0.);
        }
    }
    const bool bounded = horizonTurnLimitActive();
    const double limit = bounded ? maxTurnRad() : 0.0;
    // Proposal and retained candidate (or straight sequence), then antithetic pairs.
    // Bounded mode uses exact inverse-CDF truncated Gaussian pairs on [-limit, +limit].
    for(size_t k=2;k<samples.size();k+=2)for(size_t n=0;n<bounded_mean.size();++n) {
        if (!bounded) {
            const double noise=cfg_.sigma_api*normal_dist_(rng_);
            samples[k][n]=shortestTurn(bounded_mean[n]+noise);
            if(k+1<samples.size())
                samples[k+1][n]=shortestTurn(bounded_mean[n]-noise);
        } else {
            const auto pair = sampleTruncatedNormalPair(
                bounded_mean[n], cfg_.sigma_api, limit, rng_, uniform_dist_);
            samples[k][n]=pair.first;
            if(k+1<samples.size())
                samples[k+1][n]=pair.second;
        }
    }
    return samples;
}

std::vector<MpcController::ControlSequence> MpcController::sampleDualCenterSequences(
    const ControlSequence& mean_a, const ControlSequence& mean_b, size_t& split_a)
{
    ControlSequence bounded_a = mean_a, bounded_b = mean_b;
    for (double& action : bounded_a) action = boundTurn(action);
    for (double& action : bounded_b) action = boundTurn(action);
    const size_t total = static_cast<size_t>(cfg_.num_samples);
    split_a = total / 2;
    std::vector<ControlSequence> samples(total);
    const bool bounded = horizonTurnLimitActive();
    const double limit = bounded ? maxTurnRad() : 0.0;
    auto fill_group = [&](size_t start, size_t end, const ControlSequence& center) {
        if (start >= end) return;
        samples[start] = center;
        for (size_t k = start + 1; k < end; k += 2) {
            samples[k].resize(center.size());
            if (k + 1 < end) samples[k + 1].resize(center.size());
            for (size_t n = 0; n < center.size(); ++n) {
                if (!bounded) {
                    const double noise = cfg_.sigma_api * normal_dist_(rng_);
                    samples[k][n] = shortestTurn(center[n] + noise);
                    if (k + 1 < end)
                        samples[k + 1][n] = shortestTurn(center[n] - noise);
                } else {
                    const auto pair = sampleTruncatedNormalPair(
                        center[n], cfg_.sigma_api, limit, rng_, uniform_dist_);
                    samples[k][n] = pair.first;
                    if (k + 1 < end)
                        samples[k + 1][n] = pair.second;
                }
            }
        }
    };
    fill_group(0, split_a, bounded_a);
    fill_group(split_a, total, bounded_b);
    return samples;
}

std::vector<double> MpcController::computeWeights(const std::vector<double>& costs) const
{
    std::vector<double> weights(costs.size(),0.);
    double minimum=std::numeric_limits<double>::infinity(),sum=0.;
    for(double cost:costs)if(std::isfinite(cost))minimum=std::min(minimum,cost);
    if(!std::isfinite(minimum))return weights; // no uniform weight for unsafe samples
    for(size_t i=0;i<costs.size();++i)if(std::isfinite(costs[i])) {
        weights[i]=std::exp(-(costs[i]-minimum)/cfg_.temperature);sum+=weights[i];
    }
    for(auto& weight:weights)weight/=sum; // minimum has weight one, sum cannot underflow
    return weights;
}

MpcController::ControlSequence MpcController::weightedUpdate(
    const std::vector<ControlSequence>& samples,const std::vector<double>& weights) const
{
    ControlSequence mean(cfg_.horizon_steps,0.);
    for (size_t k=0; k<samples.size(); ++k) {
        if (weights[k] == 0.) continue;
        for (size_t n=0; n<mean.size(); ++n) mean[n]+=weights[k]*samples[k][n];
    }
    if (horizonTurnLimitActive()) {
        for (double& action : mean) action = boundTurn(action);
    }
    return mean;
}

const TimedPedestrianCollision::Obstacle* MpcController::selectFocalPedestrian(
    const LFPC& base, const ControlSequence& proposal) const
{
    const auto& obstacles = timed_collision_.obstacles();
    if (obstacles.empty()) return nullptr;
    LFPC state;
    state.copyState(base);
    if (state.stepDuration() <= 0.) return nullptr;
    const TimedPedestrianCollision::Obstacle* focal = nullptr;
    double nearest = cfg_.passing_interact_dist;
    const auto consider = [&](const Eigen::Vector2d& point, double time) {
        for (const auto& obstacle : obstacles) {
            if (!obstacle.center.allFinite()) continue;
            const Eigen::Vector2d relative = point - obstacle.center -
                obstacle.velocity * (timed_observation_age_ + time);
            const double distance = relative.stableNorm();
            if (distance < nearest) {
                nearest = distance;
                focal = &obstacle;
            }
        }
    };
    consider(state.getCOMPos().head<2>(), 0.);
    double elapsed = 0.;
    for (double action : proposal) {
        const size_t previous = state.getStepCOMTimes().size();
        const double phase_start = state.getPhaseTime();
        // This prediction identifies the interaction even when the seed collides.
        state.SetCtrlParams({cfg_.nominal_al, cfg_.nominal_aw, action});
        state.updateOneStep();
        const auto path = state.getStepCOMPath();
        const auto& times = state.getStepCOMTimes();
        if (times.size() <= previous || times.size() != path.size()) return nullptr;
        for (size_t i = previous; i < path.size(); ++i) {
            const double time = elapsed + times[i] - phase_start;
            if (!path[i].allFinite() || !std::isfinite(time) || time <= elapsed) return nullptr;
            consider(path[i].head<2>(), time);
        }
        elapsed += times.back() - phase_start;
        state.prepareNextStep();
    }
    return focal;
}

int MpcController::passingMode(const Rollout& rollout, const TimedPedestrianCollision::Obstacle& obstacle) const
{
    const auto relative = [&](const Eigen::Vector2d& point, double time) -> Eigen::Vector2d {
        return point - obstacle.center - obstacle.velocity * (timed_observation_age_ + time);
    };
    const Eigen::Vector2d root = relative(timed_root_, 0.);
    const double initial = root.stableNorm();
    double nearest = initial, last = initial, last_time = 0.;
    size_t nearest_index = 0, samples = 0;
    for (size_t i = 0; i < rollout.path.size(); ++i) {
        if (rollout.times[i] <= last_time) continue; // Skip zero-duration torso turns.
        last_time = rollout.times[i];
        last = relative(rollout.path[i].head<2>(), last_time).stableNorm();
        ++samples;
        if (last < nearest) {
            nearest = last;
            nearest_index = samples;
        }
    }
    if (nearest_index == 0 || nearest_index == samples || nearest >= cfg_.passing_interact_dist ||
        initial - nearest < cfg_.passing_min_distance_change ||
        last - nearest < cfg_.passing_min_distance_change) return 0;

    Eigen::Vector2d previous = root;
    double angle = 0.;
    last_time = 0.;
    for (size_t i = 0; i < rollout.path.size(); ++i) {
        if (rollout.times[i] <= last_time) continue;
        last_time = rollout.times[i];
        const Eigen::Vector2d current = relative(rollout.path[i].head<2>(), last_time);
        angle += std::atan2(previous.x()*current.y()-previous.y()*current.x(), previous.dot(current));
        previous = current;
    }
    if (!std::isfinite(angle) || std::abs(angle) < cfg_.passing_min_winding) return 0;
    return angle > 0. ? 1 : -1;
}

MpcController::PassingIteration MpcController::selectPassingGroup(
    const std::vector<double>& costs, const std::vector<int>& modes) const
{
    PassingIteration result;
    const double infinity = std::numeric_limits<double>::infinity();
    double minima[2] = {infinity, infinity};
    for (size_t k = 0; k < modes.size(); ++k) {
        if (!std::isfinite(costs[k]) || modes[k] == 0) continue;
        const bool positive = modes[k] > 0;
        ++(positive ? result.positive : result.negative);
        minima[positive] = std::min(minima[positive], costs[k]);
    }
    // Sparse directional labels at the edge of the horizon can discard a large neutral group.
    constexpr int min_side_samples = 3;
    if (std::min(result.positive, result.negative) < min_side_samples) return result;
    double sums[2] = {};
    for (size_t k = 0; k < modes.size(); ++k) {
        if (!std::isfinite(costs[k]) || modes[k] == 0) continue;
        const bool positive = modes[k] > 0;
        sums[positive] += std::exp(-(costs[k]-minima[positive])/cfg_.temperature);
    }
    // The shared K in both normalized partition sums cancels in this comparison.
    const double negative_score = minima[0] - cfg_.temperature * std::log(sums[0]);
    const double positive_score = minima[1] - cfg_.temperature * std::log(sums[1]);
    result.selected_mode = positive_score < negative_score ? 1 : -1;
    return result;
}

MpcController::Rollout MpcController::rolloutSequence(const LFPC& base,
    const ControlSequence& controls,const Eigen::Vector3d& goal,
    const Eigen::Vector2d* final_goal,double final_radius,std::vector<Footstep>* footsteps,
    bool allow_spatial_violation)
{
    Rollout result;
    if(controls.size()!=size_t(cfg_.horizon_steps))return result;
    const bool check_turn_bound = horizonTurnLimitActive();
    const double turn_limit_rad = check_turn_bound ? maxTurnRad() : 0.0;
    for (double action : controls) {
        if (!std::isfinite(action)) return result;
        if (check_turn_bound && std::abs(action) > turn_limit_rad + 1e-9) return result;
    }
    const bool soft_spatial = cfg_.unified_corridor_penalty_enable && allow_spatial_violation;
    LFPC state;state.copyState(base);
    double clearance = cfg_.d_corridor_comfort;
    const bool section_goal = !goal_intervals_.empty() || goal_point_only_;
    const Eigen::Vector2d start=state.getCOMPos().head<2>();
    const bool score_clearance = cfg_.margin_cost_enable && cfg_.w_corridor_margin > 0. &&
                                 clearance > 0. && !corridor_boundary_.empty();
    double elapsed=0.,motion_cost=0.,previous_action=0.,timed_penalty=0.,unified_penalty=0.;bool arrived=false;
    double steer_c=0., dapi_c=0.;
    bool all_steps_spatially_feasible = true;
    for(size_t n=0;n<controls.size();++n) {
        const double action=controls[n];
        double step_timed_penalty=0., step_unified_penalty=0.;
        bool step_feasible = true;
        const int before_cc = last_debug_metrics_.convex_corridor_reject_count;
        const int before_st = last_debug_metrics_.static_reject_count;
        const int before_dyn = last_debug_metrics_.dynamic_reject_count;
        if(!std::isfinite(action) ||
           !advance(state,action,result.path,elapsed,step_timed_penalty,&result.times,&result.yaws,footsteps,
                    score_clearance ? &clearance : nullptr, soft_spatial, &step_feasible, &step_unified_penalty)) {
            if (last_debug_metrics_.convex_corridor_reject_count > before_cc) result.diag_reject_code = 1;
            else if (last_debug_metrics_.dynamic_reject_count > before_dyn) result.diag_reject_code = 2;
            else if (last_debug_metrics_.static_reject_count > before_st) result.diag_reject_code = 3;
            else result.diag_reject_code = 4;
            return result;
        }
        all_steps_spatially_feasible = all_steps_spatially_feasible && step_feasible;
        timed_penalty += step_timed_penalty;
        unified_penalty += step_unified_penalty;
        if (step_timed_penalty > 1e-9) ++result.timed_violation_steps;
        result.max_step_timed_penalty = std::max(result.max_step_timed_penalty, step_timed_penalty);
        if (n == 0) {
            result.first_step_samples = result.path.size();
            result.first_step_timed_penalty = step_timed_penalty;
        }
        const double sc_step = cfg_.w_steer * std::abs(action);
        const double dc_step = (n > 0 ? cfg_.w_dapi * std::abs(action - previous_action) : 0.);
        steer_c += sc_step; dapi_c += dc_step;
        motion_cost += sc_step + dc_step;
        previous_action=action;++result.steps;
        if (!section_goal) arrived=arrived || distanceToGoal(state,goal)<cfg_.goal_arrival_threshold;
        // Local arrival only suppresses terminal distance cost, never safety or
        // suffix walking cost. Only the actual final goal permits idle termination.
        result.terminal=final_goal && (state.getCOMPos().head<2>()-*final_goal).norm()<final_radius;
        if(result.terminal)break;
    }
    result.timed_penalty_sum = timed_penalty;
    result.unified_penalty_sum = unified_penalty;
    GoalSectionScore goal_score;
    if (section_goal) {
        goal_score=goalSectionScore(start,result);
    } else if (!arrived) goal_score.distance=distanceToGoal(state,goal);
    const double gd_c = (cfg_.w_goal/cfg_.horizon_steps)*goal_score.distance;
    const double gb_c = cfg_.timed_goal_balance_weight*goal_score.imbalance;
    const double tv_c = cfg_.unified_corridor_penalty_enable
        ? unified_penalty
        : (timed_corridor_active_ ? cfg_.timed_corridor_violation_weight*timed_penalty : 0.);
    result.diag_steer_cost = steer_c;
    result.diag_dapi_cost = dapi_c;
    result.diag_goal_dist_cost = gd_c;
    result.diag_goal_bal_cost = gb_c;
    result.diag_timed_cost = tv_c;
    result.cost=motion_cost+gd_c+gb_c+tv_c;
    if (score_clearance) {
        const double deficit = cfg_.d_corridor_comfort - clearance;
        result.cost += cfg_.w_corridor_margin * (deficit * deficit);
    }
    result.valid=std::isfinite(result.cost);
    result.spatial_feasible = result.valid && all_steps_spatially_feasible;
    return result;
}

Eigen::Vector3d MpcController::plan(const LFPC::Ptr& base,const Eigen::Vector3d& goal,
                                   const Eigen::Vector2d* final_goal,double final_radius)
{
    const auto started=std::chrono::steady_clock::now();
    footprint_local_=HumanCaneFootprint::relative(cfg_.footprint,0.);
    best_path_.clear();best_times_.clear();best_yaws_.clear();best_controls_.clear();best_footsteps_.clear();collision_witness_=CollisionWitness();
    last_timed_violation_=TimedViolationStats();
    last_plan_valid_=false;last_debug_metrics_=DebugMetrics();optimization_evidence_=OptimizationEvidence();
    last_debug_metrics_.timed_collision_active=!timed_collision_.empty() || !timed_input_valid_;
    const int N=cfg_.horizon_steps,K=cfg_.num_samples,I=cfg_.mpc_iters;
    auto& evidence=optimization_evidence_;evidence.horizon=N;evidence.samples_per_iteration=K;
    Eigen::Vector3d command=Eigen::Vector3d::Zero();
    auto finish=[&] {
        secondary_center_.clear();
        if(!last_plan_valid_)resetWarmStart("PLAN_INVALID");
        last_plan_time_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-started).count();
        last_debug_metrics_.plan_time_ms=last_plan_time_ms_;last_debug_metrics_.plan_valid=last_plan_valid_;
        publishOptimizationEvidence();return command;
    };
    bool config=HumanCaneFootprint::validConfig(cfg_.footprint) && (!final_goal || (final_goal->allFinite() && std::isfinite(final_radius) && final_radius>0.));
    for(double x:{cfg_.nominal_al,cfg_.nominal_aw,cfg_.min_al,cfg_.max_al,cfg_.max_aw,
                  cfg_.w_steer,cfg_.w_dapi,cfg_.w_goal,cfg_.goal_arrival_threshold,cfg_.sigma_api,cfg_.temperature})
        config=config && std::isfinite(x);
    config=config && N>=1 && N<=32 && K>=1 && K<=4096 && I>=1 && I<=16 && cfg_.random_seed>=0 &&
        cfg_.min_al>=0 && cfg_.nominal_al>=cfg_.min_al && cfg_.nominal_al<=cfg_.max_al &&
        cfg_.nominal_aw>=0 && cfg_.nominal_aw<=cfg_.max_aw && cfg_.sigma_api>=0 &&
        cfg_.temperature>0 && cfg_.w_steer>=0 && cfg_.w_dapi>=0 && cfg_.w_goal>=0 && cfg_.goal_arrival_threshold>=0;
    if (cfg_.margin_cost_enable) {
        for (double x : {cfg_.d_corridor_comfort, cfg_.w_corridor_margin})
            config = config && std::isfinite(x) && x >= 0.;
    }
    if (cfg_.passing_mode_enable) {
        for (double x : {cfg_.passing_interact_dist, cfg_.passing_min_winding,
                         cfg_.passing_min_distance_change})
            config = config && std::isfinite(x) && x > 0.;
    }
    if (timed_corridor_active_)
        config = config && std::isfinite(cfg_.timed_corridor_violation_weight) && cfg_.timed_corridor_violation_weight >= 0.;
    if (cfg_.unified_corridor_penalty_enable)
        config = config && std::isfinite(cfg_.unified_corridor_penalty_weight) && cfg_.unified_corridor_penalty_weight >= 0. &&
                 std::isfinite(cfg_.unified_corridor_penalty_eps) && cfg_.unified_corridor_penalty_eps > 0.;
    if(!config || !timed_input_valid_ || !goal.allFinite() || !has_convex_corridor_ ||
       !base || !std::isfinite(base->getNextIterState()(2))) {
        publishSampleTrajectories({},Eigen::VectorXd());return finish();
    }
    timed_root_=base->getCOMPos().head<2>();timed_root_yaw_=base->getNextIterState()(2);
    const bool root_inside = timed_corridor_active_ ?
        std::isfinite(timedCorridorPenalty(timed_root_,0.)) : corridorFree(timed_root_,0.);
    if (!root_inside) {
        publishSampleTrajectories({},Eigen::VectorXd());return finish();
    }
    if (cfg_.timed_rollout_reject && !timedFree(timed_root_,0.,timed_observation_age_,timed_root_yaw_)) {
        publishSampleTrajectories({},Eigen::VectorXd());return finish();
    }
    prepareCorridorBoundary();
    const bool used_warm_start = (warm_start_.size() == size_t(N));
    ControlSequence mean = used_warm_start ? warm_start_ : ControlSequence(N, 0.);
    for (double& action : mean) action = shortestTurn(action);
    evidence.used_warm_start = used_warm_start;
    evidence.raw_first_step_mean_rad = mean.empty() ? std::numeric_limits<double>::quiet_NaN() : mean.front();
    for (double& action : mean) action = boundTurn(action);
    evidence.initial_mean = mean;
    evidence.clamped_first_step_mean_rad = mean.empty() ? std::numeric_limits<double>::quiet_NaN() : mean.front();
    const bool dual_center_active = cfg_.dual_center_sampling_enable && used_warm_start &&
                                    secondary_center_.size() == size_t(N) && K >= 2;
    ControlSequence secondary_mean;
    if (dual_center_active) {
        secondary_mean = secondary_center_;
        for (double& action : secondary_mean) action = boundTurn(action);
        evidence.dual_center_used = true;
        evidence.secondary_initial_mean = secondary_mean;
        const double a0 = mean.empty() ? 0. : mean.front();
        const double b0 = secondary_mean.empty() ? 0. : secondary_mean.front();
        constexpr double kMinOppRad = 5.0 * kDeg2Rad;
        evidence.dual_opposite_dirs = (a0 * b0 < 0.) && (std::abs(a0) >= kMinOppRad) && (std::abs(b0) >= kMinOppRad);
    }
    const auto* focal = cfg_.passing_mode_enable ? selectFocalPedestrian(*base, mean) : nullptr;
    ControlSequence fallback_controls,optimized_controls;
    Rollout fallback,optimized;
    // Only verified weighted proposals compete for the final command.
    for(int iteration=0;iteration<I;++iteration) {
        size_t dual_split_a = 0;
        const bool use_dual_this_iter = (iteration == 0 && dual_center_active);
        const auto samples = use_dual_this_iter ?
            sampleDualCenterSequences(mean, secondary_mean, dual_split_a) :
            sampleSequences(mean, fallback_controls);
        std::vector<double> costs(K,std::numeric_limits<double>::infinity());
        std::vector<uint8_t> feasible_flags(K, 0);
        std::vector<int> modes(focal ? K : 0, 0);
        std::vector<std::vector<Eigen::Vector3d>> display_paths;
        if(iteration+1==I)display_paths.reserve(K);
        int iter_valid = 0;
        int iter_feas = 0;
        const bool diag_iter = loopDiagEnabled();
        int d_lt=0, d_rt=0, d_zt=0, d_lv=0, d_rv=0, d_zv=0;
        int d_rc[5] = {0,0,0,0,0};
        Rollout d_best_l, d_best_r;
        ControlSequence d_seq_l, d_seq_r;
        for(int k=0;k<K;++k) {
            auto rollout=rolloutSequence(*base,samples[k],goal,final_goal,final_radius,nullptr,
                                         /*allow_spatial_violation=*/cfg_.unified_corridor_penalty_enable);
            ++evidence.evaluated;
            if (diag_iter) {
                const double u0d = samples[k].empty() ? 0.0 : samples[k][0] * 180.0 / kPi;
                const int dir = u0d > 1.0 ? 1 : (u0d < -1.0 ? -1 : 0);
                if (dir > 0) ++d_lt; else if (dir < 0) ++d_rt; else ++d_zt;
                if (rollout.spatial_feasible) {
                    if (dir > 0) {
                        ++d_lv;
                        if (!d_best_l.valid || rollout.cost < d_best_l.cost) { d_best_l = rollout; d_seq_l = samples[k]; }
                    } else if (dir < 0) {
                        ++d_rv;
                        if (!d_best_r.valid || rollout.cost < d_best_r.cost) { d_best_r = rollout; d_seq_r = samples[k]; }
                    } else ++d_zv;
                } else {
                    const int rc = std::max(0, std::min(4, rollout.diag_reject_code));
                    ++d_rc[rc];
                }
            }
            if(rollout.valid) {
                costs[k]=rollout.cost;++evidence.valid;++iter_valid;
                if (focal) modes[k] = passingMode(rollout, *focal);
                if (rollout.spatial_feasible) {
                    feasible_flags[k] = 1;
                    ++evidence.feasible;
                    ++iter_feas;
                    if (use_dual_this_iter) {
                        if (size_t(k) < dual_split_a) {
                            ++evidence.dual_a_valid;
                            if (rollout.cost < evidence.dual_a_best_cost) evidence.dual_a_best_cost = rollout.cost;
                            if (k == 0) evidence.dual_center_a_feasible = true;
                        } else {
                            ++evidence.dual_b_valid;
                            if (rollout.cost < evidence.dual_b_best_cost) evidence.dual_b_best_cost = rollout.cost;
                            if (size_t(k) == dual_split_a) evidence.dual_center_b_feasible = true;
                        }
                    }
                    if(!fallback.valid || rollout.cost<fallback.cost) {fallback=rollout;fallback_controls=samples[k];}
                }
            }
            if(iteration+1==I)display_paths.push_back(std::move(rollout.path));
        }
        if (diag_iter) {
            auto fmt_best = [&](const Rollout& r, const ControlSequence& sq) -> std::string {
                if (!r.valid) return "null";
                std::ostringstream o;
                o << std::fixed << std::setprecision(2)
                  << "{\"u0\":" << (sq.empty() ? 0. : sq[0]*180./kPi)
                  << ",\"cost\":" << r.cost
                  << ",\"steer\":" << r.diag_steer_cost
                  << ",\"dapi\":" << r.diag_dapi_cost
                  << ",\"goal_d\":" << r.diag_goal_dist_cost
                  << ",\"goal_b\":" << r.diag_goal_bal_cost
                  << ",\"timed\":" << r.diag_timed_cost
                  << ",\"seq\":[";
                for (size_t i = 0; i < sq.size(); ++i) { if (i) o << ","; o << (sq[i]*180./kPi); }
                o << "]}";
                return o.str();
            };
            ROS_INFO("[LOOP_DIAG_ITER] {\"iter\":%d,\"valid\":%d,\"L_tot\":%d,\"R_tot\":%d,\"Z_tot\":%d,"
                     "\"L_val\":%d,\"R_val\":%d,\"Z_val\":%d,\"rej_corr\":%d,\"rej_dyn\":%d,\"rej_stat\":%d,\"rej_oth\":%d,"
                     "\"best_L\":%s,\"best_R\":%s}",
                     iteration, iter_valid, d_lt, d_rt, d_zt, d_lv, d_rv, d_zv,
                     d_rc[1], d_rc[2], d_rc[3], d_rc[4],
                     fmt_best(d_best_l, d_seq_l).c_str(), fmt_best(d_best_r, d_seq_r).c_str());
        }
        if(iteration+1==I) {
            Eigen::VectorXd c(K);for(int k=0;k<K;++k)c[k]=costs[k];
            publishSampleTrajectories(display_paths,c);
        }
        PassingIteration passing;
        if (focal) {
            passing = selectPassingGroup(costs, modes);
            if (passing.selected_mode != 0)
                for (int k = 0; k < K; ++k)
                    if (modes[k] != passing.selected_mode) costs[k] = std::numeric_limits<double>::infinity();
        }
        const auto weights=computeWeights(costs);
        double sum=0.,squares=0.,feasible_w_sum=0.,w_max=0.;
        for (int k=0; k<K; ++k) {
            const double w = weights[k];
            sum += w;
            squares += w * w;
            if (w > w_max) w_max = w;
            if (feasible_flags[k]) feasible_w_sum += w;
        }
        evidence.effective_samples=squares>0.?1./squares:0.;
        evidence.iteration_valid_counts.push_back(iter_valid);
        evidence.iteration_feasible_counts.push_back(iter_feas);
        evidence.iteration_effective_samples.push_back(evidence.effective_samples);
        evidence.iteration_feasible_weight_sums.push_back(feasible_w_sum);
        evidence.iteration_max_weights.push_back(w_max);
        if (cfg_.passing_mode_enable) {
            passing.weighted_samples = std::count_if(weights.begin(), weights.end(), [](double w) { return w > 0.; });
            passing.effective_samples = evidence.effective_samples;
            evidence.passing_iterations.push_back(passing);
        }
        double weighted_cost=std::numeric_limits<double>::infinity();
        double iter_weighted_first=std::numeric_limits<double>::quiet_NaN();
        int iter_weighted_ok=0;
        if(sum>0.) {
            auto proposal=weightedUpdate(samples,weights);
            iter_weighted_first = proposal.empty() ? std::numeric_limits<double>::quiet_NaN() : proposal.front();
            // Strict 8-step spatial-union admission check for weighted proposal.
            auto checked=rolloutSequence(*base,proposal,goal,final_goal,final_radius,nullptr,
                                         /*allow_spatial_violation=*/false);
            ++evidence.weighted_checks;
            if(checked.valid && checked.spatial_feasible) {
                weighted_cost=checked.cost;mean=proposal;iter_weighted_ok=1;
                if(!optimized.valid || checked.cost<optimized.cost) {optimized=checked;optimized_controls=proposal;}
                if(!fallback.valid || checked.cost<fallback.cost) {fallback=checked;fallback_controls=proposal;}
            } else {
                ++evidence.weighted_rejects;
                if (use_dual_this_iter) evidence.dual_iter0_weighted_rejected = true;
                if(fallback.valid) mean=fallback_controls;
                else if (cfg_.unified_corridor_penalty_enable) mean=proposal;
            }
        } else if(fallback.valid)mean=fallback_controls;
        evidence.iteration_weighted_first_step_rad.push_back(iter_weighted_first);
        evidence.iteration_weighted_accepted.push_back(iter_weighted_ok);
        ++evidence.iterations;
        evidence.best_verified_costs.push_back(fallback.cost);
        evidence.weighted_costs.push_back(weighted_cost);
    }
    last_debug_metrics_.num_samples=evidence.evaluated;
    last_debug_metrics_.valid_trajectory_count=evidence.valid;
    last_debug_metrics_.corridor_feasible_trajectory_count=evidence.feasible;
    last_debug_metrics_.valid_sample_ratio=double(evidence.feasible)/evidence.evaluated;
    last_debug_metrics_.candidate_inside_corridor_ratio=-1.;
    last_debug_metrics_.convex_corridor_segments=convex_corridor_segments_.size();
    last_debug_metrics_.weighted_checked=evidence.weighted_checks>0;
    last_debug_metrics_.best_total_cost=fallback.cost;
    const bool has_weighted = optimized.valid;
    if(fallback.valid) {
        const auto& selected=has_weighted?optimized:fallback;
        const auto& controls=has_weighted?optimized_controls:fallback_controls;
        std::vector<Footstep> footsteps;
        auto replay=rolloutSequence(*base,controls,goal,final_goal,final_radius,&footsteps,
                                    /*allow_spatial_violation=*/false);
        evidence.reroll_valid=replay.valid && replay.spatial_feasible &&
                              replay.cost==selected.cost && replay.steps==selected.steps &&
                              replay.terminal==selected.terminal;
        if(evidence.reroll_valid) {
            last_debug_metrics_.weighted_fallback=evidence.weighted_checks>0 && !has_weighted;
            last_plan_valid_=true;last_debug_metrics_.executed_total_cost=replay.cost;
            last_timed_violation_={replay.steps,replay.timed_violation_steps,replay.timed_penalty_sum,
                                   replay.max_step_timed_penalty,replay.first_step_timed_penalty};
            if (focal) evidence.output_passing_mode = passingMode(replay, *focal);
            if (cfg_.margin_cost_enable && !timed_collision_.empty()) {
                auto& minimum = last_debug_metrics_.min_sat_gap;
                minimum = timed_collision_.signedMargin(timed_root_, timed_observation_age_,
                                                        cfg_.footprint.enabled ? timed_root_yaw_ : 0.);
                for (size_t i = 0; i < replay.path.size(); ++i) {
                    const double yaw = cfg_.footprint.enabled ? replay.yaws[i] : 0.;
                    minimum = std::min(minimum, timed_collision_.signedMargin(
                        replay.path[i].head<2>(), timed_observation_age_ + replay.times[i], yaw));
                }
            }
            best_path_=std::move(replay.path);best_times_=std::move(replay.times);best_yaws_=std::move(replay.yaws);
            first_step_samples_=replay.first_step_samples;
            best_controls_.assign(controls.begin(),controls.begin()+replay.steps);
            best_footsteps_=std::move(footsteps);
            evidence.selected_steps=replay.steps;evidence.selected_terminal=replay.terminal;
            evidence.selected_first_step_rad=controls.front();
            command=Eigen::Vector3d(cfg_.nominal_al,cfg_.nominal_aw,controls.front());
            warm_start_=controls;
            std::rotate(warm_start_.begin(),warm_start_.begin()+1,warm_start_.end());
            warm_start_.back()=0.;
        }
    }
    if (optimization_pub_ && evidence.iterations > 0) {
        constexpr double kRad2Deg = 180.0 / M_PI;
        const auto degOrNan = [&](double rad) { return std::isfinite(rad) ? rad * kRad2Deg : std::numeric_limits<double>::quiet_NaN(); };
        const auto formatSeq = [&](const ControlSequence& seq) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(1) << "[";
            for (size_t i = 0; i < seq.size(); ++i) {
                if (i > 0) oss << ",";
                oss << (seq[i] * kRad2Deg);
            }
            oss << "]";
            return oss.str();
        };
        const int v0 = evidence.iteration_valid_counts.size() > 0 ? evidence.iteration_valid_counts[0] : -1;
        const int v1 = evidence.iteration_valid_counts.size() > 1 ? evidence.iteration_valid_counts[1] : -1;
        const int f0 = evidence.iteration_feasible_counts.size() > 0 ? evidence.iteration_feasible_counts[0] : -1;
        const int f1 = evidence.iteration_feasible_counts.size() > 1 ? evidence.iteration_feasible_counts[1] : -1;
        const double e0 = evidence.iteration_effective_samples.size() > 0 ? evidence.iteration_effective_samples[0] : 0.0;
        const double e1 = evidence.iteration_effective_samples.size() > 1 ? evidence.iteration_effective_samples[1] : 0.0;
        const double fw0 = evidence.iteration_feasible_weight_sums.size() > 0 ? evidence.iteration_feasible_weight_sums[0] : 0.0;
        const double fw1 = evidence.iteration_feasible_weight_sums.size() > 1 ? evidence.iteration_feasible_weight_sums[1] : 0.0;
        const double wm0 = evidence.iteration_max_weights.size() > 0 ? evidence.iteration_max_weights[0] : 0.0;
        const double wm1 = evidence.iteration_max_weights.size() > 1 ? evidence.iteration_max_weights[1] : 0.0;
        const double w0 = evidence.iteration_weighted_first_step_rad.size() > 0 ? degOrNan(evidence.iteration_weighted_first_step_rad[0]) : std::numeric_limits<double>::quiet_NaN();
        const double w1 = evidence.iteration_weighted_first_step_rad.size() > 1 ? degOrNan(evidence.iteration_weighted_first_step_rad[1]) : std::numeric_limits<double>::quiet_NaN();
        const int ok0 = evidence.iteration_weighted_accepted.size() > 0 ? evidence.iteration_weighted_accepted[0] : 0;
        const int ok1 = evidence.iteration_weighted_accepted.size() > 1 ? evidence.iteration_weighted_accepted[1] : 0;
        const double elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
        const ControlSequence opt_seq = last_plan_valid_ ? best_controls_ : ControlSequence{};
        ROS_INFO("[MPC sampling] x=%.3f y=%.3f yaw_deg=%.2f warm_used=%d raw_mean0_deg=%.2f clamped_mean0_deg=%.2f "
                 "iter0_valid=%d iter0_feas=%d iter0_ess=%.2f iter0_fw=%.4f iter0_wmax=%.4f iter0_w0_deg=%.2f iter0_wok=%d "
                 "iter1_valid=%d iter1_feas=%d iter1_ess=%.2f iter1_fw=%.4f iter1_wmax=%.4f iter1_w0_deg=%.2f iter1_wok=%d "
                 "selected0_deg=%.2f fallback=%d valid=%d ms=%.2f init_seq=%s opt_seq=%s",
                 timed_root_.x(), timed_root_.y(), timed_root_yaw_ * kRad2Deg,
                 evidence.used_warm_start ? 1 : 0,
                 degOrNan(evidence.raw_first_step_mean_rad), degOrNan(evidence.clamped_first_step_mean_rad),
                 v0, f0, e0, fw0, wm0, w0, ok0, v1, f1, e1, fw1, wm1, w1, ok1,
                 degOrNan(evidence.selected_first_step_rad),
                 (last_plan_valid_ && !has_weighted) ? 1 : 0, last_plan_valid_ ? 1 : 0, elapsed_ms,
                 formatSeq(evidence.initial_mean).c_str(), formatSeq(opt_seq).c_str());
        if (evidence.dual_center_used) {
            const auto numOrNull = [](double v) -> std::string {
                if (!std::isfinite(v)) return "null";
                std::ostringstream o; o << std::fixed << std::setprecision(3) << v; return o.str();
            };
            const double a0_deg = evidence.initial_mean.empty() ? 0. : evidence.initial_mean.front() * kRad2Deg;
            const double b0_deg = evidence.secondary_initial_mean.empty() ? 0. : evidence.secondary_initial_mean.front() * kRad2Deg;
            ROS_INFO("[MPC dual_center] {\"x\":%.3f,\"y\":%.3f,\"yaw\":%.2f,\"a0_deg\":%.2f,\"b0_deg\":%.2f,"
                     "\"opp\":%d,\"a_val\":%d,\"b_val\":%d,\"a_ok\":%d,\"b_ok\":%d,"
                     "\"a_best\":%s,\"b_best\":%s,\"w0_ok\":%d,\"w0_rej\":%d,\"w0_deg\":%s,"
                     "\"i1_val\":%d,\"sel0_deg\":%s,\"fb\":%d,\"valid\":%d,\"ms\":%.2f}",
                     timed_root_.x(), timed_root_.y(), timed_root_yaw_ * kRad2Deg, a0_deg, b0_deg,
                     evidence.dual_opposite_dirs ? 1 : 0, evidence.dual_a_valid, evidence.dual_b_valid,
                     evidence.dual_center_a_feasible ? 1 : 0, evidence.dual_center_b_feasible ? 1 : 0,
                     numOrNull(evidence.dual_a_best_cost).c_str(), numOrNull(evidence.dual_b_best_cost).c_str(),
                     ok0, evidence.dual_iter0_weighted_rejected ? 1 : 0, numOrNull(w0).c_str(),
                     v1, numOrNull(degOrNan(evidence.selected_first_step_rad)).c_str(),
                     (last_plan_valid_ && !has_weighted) ? 1 : 0, last_plan_valid_ ? 1 : 0, elapsed_ms);
        }
    }
    return finish();
}

} // namespace cane_planner
