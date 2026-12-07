#include <path_searching/mpc_controller.h>
#include <cmath>
#include <algorithm>
#include <visualization_msgs/MarkerArray.h>
#include <chrono>
#include <std_msgs/Float64MultiArray.h>
#include <Eigen/Geometry>

namespace cane_planner
{
namespace {
double shortestTurn(double angle)
{
    constexpr double pi = 3.14159265358979323846;
    // Keep a steering cue on the shortest arc and avoid sweeping full revolutions.
    if (std::isfinite(angle) && std::abs(angle) > pi)
        return std::remainder(angle, 2. * pi);
    return angle;
}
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
    rng_.seed(cfg_.random_seed); normal_dist_.reset();
    optimization_pub_=nh.advertise<std_msgs::Float64MultiArray>("/mpc/optimization_evidence",1);

    nh.param("mpc/max_al", cfg_.max_al, 0.4);
    nh.param("mpc/min_al", cfg_.min_al, 0.05);
    nh.param("mpc/max_aw", cfg_.max_aw, 0.15);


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
    nh.param("mpc/timed_corridor_footprint_check", cfg_.timed_corridor_footprint_check, false);
    nh.param("mpc/timed_corridor_violation_weight", cfg_.timed_corridor_violation_weight, 6.);
    nh.param("mpc/timed_goal_balance_weight", cfg_.timed_goal_balance_weight, 1.);
    if (!std::isfinite(cfg_.timed_goal_balance_weight) || cfg_.timed_goal_balance_weight<0.) {
        ROS_WARN("[MPC] Invalid timed goal balance weight; using 1.0");
        cfg_.timed_goal_balance_weight=1.;
    }
    nh.param("mpc/timed_robot_radius", cfg_.timed_robot_radius, 0.25);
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
    resetWarmStart(); optimization_evidence_=OptimizationEvidence();
    best_path_.clear(); best_times_.clear(); best_yaws_.clear(); best_controls_.clear(); best_footsteps_.clear();
    clearTimedPedestrians();
    last_plan_valid_ = false;
    last_plan_time_ms_ = 0.0;
    last_debug_metrics_ = DebugMetrics();
    publishSampleTrajectories({}, Eigen::VectorXd());
    publishOptimizationEvidence();
}

void MpcController::resetWarmStart()
{
    warm_start_.clear();
}

bool MpcController::seedReference(const LFPC& base,const std::vector<Eigen::Vector2d>& reference)
{
    if(!warm_start_.empty())return true;
    resetWarmStart();
    if(reference.size()<2 || cfg_.horizon_steps<1 || cfg_.horizon_steps>32)return false;
    for(const auto& p:reference)if(!p.allFinite())return false;
    LFPC state;state.copyState(base);ControlSequence proposal;size_t index=0;
    for(int i=0;i<cfg_.horizon_steps;++i) {
        const Eigen::Vector2d position=state.getCOMPos().head<2>();
        double nearest=std::numeric_limits<double>::infinity();
        // Advance the copied model's projection too. Reusing segment zero after
        // passing its endpoint would steer the remaining proposal backwards.
        for(size_t j=index;j+1<reference.size();++j) {
            const Eigen::Vector2d edge=reference[j+1]-reference[j];
            if(edge.squaredNorm()<1e-18)continue;
            const auto projection=(reference[j]+std::max(0.,std::min(1.,
                (position-reference[j]).dot(edge)/edge.squaredNorm()))*edge).eval();
            const double distance=(position-projection).squaredNorm();
            if(distance<nearest) {nearest=distance;index=j;}
        }
        const auto ahead=ConvexCorridor::referencePath(reference,index,position,
            std::max(.5,2.*cfg_.nominal_al));
        if(ahead.empty())return false;
        const Eigen::Vector2d d=ahead.back()-state.getCOMPos().head<2>();
        const double error=std::atan2(d.y(),d.x())-state.getNextIterState()(2);
        const double action=std::atan2(std::sin(error),std::cos(error));
        if(!std::isfinite(action))return false;
        proposal.push_back(action);
        state.SetCtrlParams(Eigen::Vector3d(cfg_.nominal_al,cfg_.nominal_aw,action));
        state.updateOneStep();state.prepareNextStep();
        if(!state.getCOMPos().allFinite())return false;
    }
    warm_start_=std::move(proposal);return true;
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
    for (const auto& layer : corridor.layers) {
        CorridorWindow window{layer.start, layer.end, {}, {}};
        for (const auto& cell : layer.cells)
            if (cell.feasible) window.regions.insert(window.regions.end(), cell.segments.begin(), cell.segments.end());
        window.boundary = ConvexCorridor::unionBoundary(window.regions);
        corridor_windows_.push_back(std::move(window));
    }
}

void MpcController::setTimedGoalSection(const ConvexCorridor::TimeLayers& corridor,
                                        double lookahead, const Eigen::Vector2d& final_goal, double final_radius)
{
    goal_intervals_.clear();
    if (!timed_corridor_active_ || corridor.reference.size()<2 || !(lookahead>0.)) return;
    const auto& reference=corridor.reference;
    size_t cell=0;
    double remaining=lookahead;
    for (;cell+2<reference.size();++cell) {
        const double length=(reference[cell+1]-reference[cell]).norm();
        if (remaining<=length) break;
        remaining-=length;
    }
    const Eigen::Vector2d edge=reference[cell+1]-reference[cell];
    const double length=edge.norm();
    if (!(length>1e-6)) return;
    goal_section_forward_=edge/length;
    goal_section_center_=reference[cell]+std::min(remaining,length)*goal_section_forward_;
    if ((goal_section_center_-final_goal).norm()<=final_radius ||
        (goal_section_center_-reference.front()).dot(goal_section_forward_)<=1e-6) return;
    const Eigen::Vector2d lateral(-goal_section_forward_.y(),goal_section_forward_.x());
    const double inf=std::numeric_limits<double>::infinity();
    bool usable=false;
    for (const auto& layer:corridor.layers) {
        GoalInterval interval{layer.start,layer.end,inf,-inf};
        if (cell<layer.cells.size() && layer.cells[cell].feasible) {
            for (const auto& region:layer.cells[cell].segments) {
                // Use the connected slice through the A* seed and keep its
                // bypass side. Adjacent disconnected regions are other routes.
                if (!ConvexCorridor::contains(region,goal_section_center_)) continue;
                double lo=-inf,hi=inf;
                for (const auto& face:region.halfspaces) {
                    const double slope=face.normal.dot(lateral);
                    const double slack=face.offset-face.normal.dot(goal_section_center_);
                    if (slope>1e-9) hi=std::min(hi,slack/slope);
                    else if (slope< -1e-9) lo=std::max(lo,slack/slope);
                }
                if (std::isfinite(lo) && std::isfinite(hi) && lo<=hi) {
                    interval.lo=std::min(interval.lo,lo);
                    interval.hi=std::max(interval.hi,hi);
                    usable=true;
                }
            }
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
    goal_intervals_.clear();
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

bool MpcController::revalidateTimedPath(double age, bool reject_overlap)
{
    if (!last_plan_valid_) return false;
    if (timed_collision_.empty() && timed_input_valid_) return true;
    last_debug_metrics_.timed_execution_checked = true;
    const size_t checked_samples = cfg_.timed_rollout_reject ? best_path_.size() : first_step_samples_;
    const bool valid = timed_input_valid_ && std::isfinite(age) && age >= 0. &&
                       best_path_.size() == best_times_.size() && best_path_.size()==best_yaws_.size() &&
                       checked_samples > 0 && checked_samples <= best_path_.size();
    // The execution-epoch witness takes precedence over an older search witness.
    collision_witness_ = CollisionWitness();
    bool safe = valid && timedFree(timed_root_,0.,age,timed_root_yaw_,reject_overlap);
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
bool MpcController::corridorFree(const Eigen::Vector2d& p, double time, double* violation,
                                 const HumanCaneFootprint::Polygon* footprint) const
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
        if (footprint) {
            if (!ConvexCorridor::containsFootprintInUnion(window.regions, window.boundary, p, *footprint))
                return false;
        } else if (!in_union(window.regions)) return false;
    }
    return matched;
}

double MpcController::timedCorridorPenalty(const Eigen::Vector2d& p, double time) const
{
    const double infinity = std::numeric_limits<double>::infinity();
    if (!p.allFinite() || !std::isfinite(time) || time < 0.) return infinity;
    const auto contains = [&](const CorridorWindow& window) {
        return std::any_of(window.regions.begin(),window.regions.end(),[&](const ConvexCorridor::Segment& region) {
            return ConvexCorridor::contains(region,p,1e-6);
        });
    };
    bool matched = false, inside_spatial_union = false;
    double distance_squared = 0.;
    for (const auto& window : corridor_windows_) {
        if (!(time >= window.start - 1e-9 && time <= window.end + 1e-9)) continue;
        matched = true;
        if (contains(window)) {
            inside_spatial_union = true;
        } else {
            // Treat an empty prediction layer like a one-metre violation.
            const double outside = window.boundary.empty() ? 1. :
                ConvexCorridor::squaredDistanceToBoundary(window.boundary,p);
            distance_squared = std::max(distance_squared,outside);
        }
    }
    if (!matched || (!inside_spatial_union &&
                     !std::any_of(corridor_windows_.begin(),corridor_windows_.end(),contains))) return infinity;
    return distance_squared/(1. + time);
}

MpcController::GoalSectionScore MpcController::goalSectionScore(
    const Eigen::Vector2d& start, const Rollout& rollout) const
{
    const Eigen::Vector2d lateral(-goal_section_forward_.y(),goal_section_forward_.x());
    const auto score_at=[&](const Eigen::Vector2d& point,double time) {
        const double offset=lateral.dot(point-goal_section_center_);
        GoalSectionScore score;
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

bool MpcController::timedFootprintFree(const Rollout& rollout)
{
    double yaw = timed_root_yaw_;
    auto shape = relativeFootprint(yaw);
    const auto check_pose = [&](const Eigen::Vector2d& position, double time, double pose_yaw) {
        if (pose_yaw != yaw) {
            shape = relativeFootprint(pose_yaw);
            yaw = pose_yaw;
        }
        if (corridorFree(position, time, nullptr, &shape)) return true;
        ++last_debug_metrics_.convex_corridor_reject_count;
        return false;
    };
    if (!check_pose(timed_root_, 0., timed_root_yaw_)) return false;
    for (size_t i = 0; i < rollout.path.size(); ++i)
        if (!check_pose(rollout.path[i].head<2>(), rollout.times[i], rollout.yaws[i])) return false;
    return true;
}

void MpcController::prepareCorridorBoundary()
{
    corridor_boundary_.clear();
    if (!timed_corridor_active_ && cfg_.margin_cost_enable && cfg_.d_corridor_comfort > 0. && cfg_.w_corridor_margin > 0.)
        corridor_boundary_ = ConvexCorridor::unionBoundary(convex_corridor_segments_);
}

bool MpcController::advance(LFPC& state,double action,std::vector<Eigen::Vector3d>& path,
                            double& elapsed,double& step_timed_penalty,
                            std::vector<double>* times,std::vector<double>* yaws,
                            std::vector<Footstep>* footsteps, double* clearance)
{
    const size_t previous_samples = state.getStepCOMPath().size();
    const double phase_start = state.getPhaseTime();
    const double initial_yaw=state.getNextIterState()(2);
    const Eigen::Vector3d initial_com=state.getCOMPos();
    auto in_corridor=[&](const Eigen::Vector2d& p, double time) {
        last_debug_metrics_.corridor_evaluated=true;
        double violation = std::numeric_limits<double>::infinity();
        if (timed_corridor_active_) {
            const double penalty = timedCorridorPenalty(p,time);
            if (std::isfinite(penalty)) {
                step_timed_penalty = std::max(step_timed_penalty,penalty);
                return true;
            }
        } else if (corridorFree(p,time,&violation)) {
            return true;
        }
        last_debug_metrics_.max_convex_corridor_violation=std::max(last_debug_metrics_.max_convex_corridor_violation,violation);
        ++last_debug_metrics_.convex_corridor_reject_count;return false;
    };
    if(cfg_.footprint.enabled) {
        // LFPC changes torso yaw at a step boundary. Sample the swept yaw there;
        // retain these model-time-zero poses for execution-age revalidation.
        const int rotations=std::max(1,int(std::ceil(std::abs(action)/.0872664625997165)));
        for(int i=1;i<=rotations;++i) {
            const double yaw=initial_yaw+(i==rotations ? action : action*double(i)/rotations);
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
    // Static free space is certified by FIRI once, outside the sampled rollouts.
    // Windows group whole support phases. The phase midpoint selects the
    // window for this stationary foot even when the foot changes at a boundary.
    if(!in_corridor(state.getFootPosition(),elapsed+.5*(phases.back()-phase_start)))return false;
    const auto walking_shape = clearance && *clearance > 0. ?
        relativeFootprint(state.getNextIterState()(2)) : HumanCaneFootprint::Polygon{};
    for(size_t i=previous_samples;i<points.size();++i) {
        const Eigen::Vector2d p=points[i].head<2>();
        const double time=elapsed+phases[i]-phase_start;
        if (!std::isfinite(time) || time<=elapsed) return false;
        if(!in_corridor(p,time))return false;
        if (cfg_.timed_rollout_reject && !timedFree(p,time,timed_observation_age_,state.getNextIterState()(2))) return false;
        if (clearance && *clearance > 0.)
            *clearance = ConvexCorridor::footprintClearance(corridor_boundary_, p, walking_shape, *clearance);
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
    std::vector<ControlSequence> samples(cfg_.num_samples,mean);
    if(samples.size()>1) samples[1]=incumbent.size()==mean.size()?incumbent:ControlSequence(mean.size(),0.);
    // Proposal and retained candidate (or straight sequence), then antithetic Gaussian
    // pairs. Paired noise reduces sampling bias without quantizing steering.
    for(size_t k=2;k<samples.size();k+=2)for(size_t n=0;n<mean.size();++n) {
        const double noise=cfg_.sigma_api*normal_dist_(rng_);
        samples[k][n]=shortestTurn(mean[n]+noise);
        if(k+1<samples.size())
            samples[k+1][n]=shortestTurn(mean[n]-noise);
    }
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
    const Eigen::Vector2d* final_goal,double final_radius,std::vector<Footstep>* footsteps)
{
    Rollout result;
    if(controls.size()!=size_t(cfg_.horizon_steps))return result;
    LFPC state;state.copyState(base);
    double clearance = cfg_.d_corridor_comfort;
    const bool section_goal = !goal_intervals_.empty();
    const Eigen::Vector2d start=state.getCOMPos().head<2>();
    const bool score_clearance = cfg_.margin_cost_enable && cfg_.w_corridor_margin > 0. &&
                                 clearance > 0. && !corridor_boundary_.empty();
    double elapsed=0.,motion_cost=0.,previous_action=0.,timed_penalty=0.;bool arrived=false;
    for(size_t n=0;n<controls.size();++n) {
        const double action=controls[n];
        double step_timed_penalty=0.;
        if(!std::isfinite(action) ||
           !advance(state,action,result.path,elapsed,step_timed_penalty,&result.times,&result.yaws,footsteps,
                    score_clearance ? &clearance : nullptr))return result;
        timed_penalty += step_timed_penalty;
        if (n == 0) result.first_step_samples = result.path.size();
        motion_cost+=cfg_.w_steer*std::abs(action)+(n>0?cfg_.w_dapi*std::abs(action-previous_action):0.);
        previous_action=action;++result.steps;
        if (!section_goal) arrived=arrived || distanceToGoal(state,goal)<cfg_.goal_arrival_threshold;
        // Local arrival only suppresses terminal distance cost, never safety or
        // suffix walking cost. Only the actual final goal permits idle termination.
        result.terminal=final_goal && (state.getCOMPos().head<2>()-*final_goal).norm()<final_radius;
        if(result.terminal)break;
    }
    GoalSectionScore goal_score;
    if (section_goal) {
        goal_score=goalSectionScore(start,result);
    } else if (!arrived) goal_score.distance=distanceToGoal(state,goal);
    result.cost=motion_cost+(cfg_.w_goal/cfg_.horizon_steps)*goal_score.distance+
        cfg_.timed_goal_balance_weight*goal_score.imbalance;
    if (timed_corridor_active_) result.cost += cfg_.timed_corridor_violation_weight*timed_penalty;
    if (score_clearance) {
        const double deficit = cfg_.d_corridor_comfort - clearance;
        result.cost += cfg_.w_corridor_margin * (deficit * deficit);
    }
    result.valid=std::isfinite(result.cost);
    return result;
}

Eigen::Vector3d MpcController::plan(const LFPC::Ptr& base,const Eigen::Vector3d& goal,
                                   const Eigen::Vector2d* final_goal,double final_radius)
{
    const auto started=std::chrono::steady_clock::now();
    footprint_local_=HumanCaneFootprint::relative(cfg_.footprint,0.);
    best_path_.clear();best_times_.clear();best_yaws_.clear();best_controls_.clear();best_footsteps_.clear();collision_witness_=CollisionWitness();
    last_plan_valid_=false;last_debug_metrics_=DebugMetrics();optimization_evidence_=OptimizationEvidence();
    last_debug_metrics_.timed_collision_active=!timed_collision_.empty() || !timed_input_valid_;
    const int N=cfg_.horizon_steps,K=cfg_.num_samples,I=cfg_.mpc_iters;
    auto& evidence=optimization_evidence_;evidence.horizon=N;evidence.samples_per_iteration=K;
    Eigen::Vector3d command=Eigen::Vector3d::Zero();
    auto finish=[&] {
        if(!last_plan_valid_)resetWarmStart();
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
    if(!config || !timed_input_valid_ || !goal.allFinite() || !has_convex_corridor_ ||
       !base || !std::isfinite(base->getNextIterState()(2))) {
        publishSampleTrajectories({},Eigen::VectorXd());return finish();
    }
    timed_root_=base->getCOMPos().head<2>();timed_root_yaw_=base->getNextIterState()(2);
    const bool timed_footprint = timed_corridor_active_ && cfg_.timed_corridor_footprint_check && cfg_.footprint.enabled;
    const bool root_inside = timed_corridor_active_ ?
        std::isfinite(timedCorridorPenalty(timed_root_,0.)) : corridorFree(timed_root_,0.);
    if (!root_inside) {
        publishSampleTrajectories({},Eigen::VectorXd());return finish();
    }
    if (cfg_.timed_rollout_reject && !timedFree(timed_root_,0.,timed_observation_age_,timed_root_yaw_)) {
        publishSampleTrajectories({},Eigen::VectorXd());return finish();
    }
    prepareCorridorBoundary();
    ControlSequence mean=warm_start_.size()==size_t(N)?warm_start_:ControlSequence(N,0.);
    for (double& action : mean) action = shortestTurn(action);
    const auto* focal = cfg_.passing_mode_enable ? selectFocalPedestrian(*base, mean) : nullptr;
    ControlSequence fallback_controls,optimized_controls;
    Rollout fallback,optimized;
    bool has_weighted=false;
    for(int iteration=0;iteration<I;++iteration) {
        const auto samples=sampleSequences(mean,fallback_controls);
        std::vector<double> costs(K,std::numeric_limits<double>::infinity());
        std::vector<int> modes(focal ? K : 0, 0);
        std::vector<std::vector<Eigen::Vector3d>> display_paths;
        if(iteration+1==I)display_paths.reserve(K);
        for(int k=0;k<K;++k) {
            auto rollout=rolloutSequence(*base,samples[k],goal,final_goal,final_radius);
            ++evidence.evaluated;
            if(rollout.valid) {
                costs[k]=rollout.cost;++evidence.valid;
                if (focal) modes[k] = passingMode(rollout, *focal);
                if(!fallback.valid || rollout.cost<fallback.cost) {fallback=rollout;fallback_controls=samples[k];}
                // Only an already verified warm start can compete with the weighted proposal.
                if(!timed_footprint && iteration==0 && k==0) {optimized=rollout;optimized_controls=samples[k];}
            }
            if(iteration+1==I)display_paths.push_back(std::move(rollout.path));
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
        double sum=0.,squares=0.;for(double w:weights){sum+=w;squares+=w*w;}
        evidence.effective_samples=squares>0.?1./squares:0.;
        if (cfg_.passing_mode_enable) {
            passing.weighted_samples = std::count_if(weights.begin(), weights.end(), [](double w) { return w > 0.; });
            passing.effective_samples = evidence.effective_samples;
            evidence.passing_iterations.push_back(passing);
        }
        double weighted_cost=std::numeric_limits<double>::infinity();
        if(sum>0.) {
            auto proposal=weightedUpdate(samples,weights);
            auto checked=rolloutSequence(*base,proposal,goal,final_goal,final_radius);
            ++evidence.weighted_checks;
            if(checked.valid && (!timed_footprint || timedFootprintFree(checked))) {
                has_weighted=true;weighted_cost=checked.cost;mean=proposal;
                if(!optimized.valid || checked.cost<optimized.cost) {optimized=checked;optimized_controls=proposal;}
                if(!fallback.valid || checked.cost<fallback.cost) {fallback=checked;fallback_controls=proposal;}
            } else {
                ++evidence.weighted_rejects;
                if(fallback.valid)mean=fallback_controls;
            }
        } else if(fallback.valid)mean=fallback_controls;
        ++evidence.iterations;
        evidence.best_verified_costs.push_back(timed_footprint ? optimized.cost : fallback.cost);
        evidence.weighted_costs.push_back(weighted_cost);
    }
    last_debug_metrics_.num_samples=evidence.evaluated;
    last_debug_metrics_.valid_trajectory_count=last_debug_metrics_.corridor_feasible_trajectory_count=evidence.valid;
    last_debug_metrics_.valid_sample_ratio=double(evidence.valid)/evidence.evaluated;
    last_debug_metrics_.candidate_inside_corridor_ratio=-1.;
    last_debug_metrics_.convex_corridor_segments=convex_corridor_segments_.size();
    last_debug_metrics_.weighted_checked=evidence.weighted_checks>0;
    last_debug_metrics_.best_total_cost=timed_footprint ? optimized.cost : fallback.cost;
    if(fallback.valid) {
        const auto& selected=has_weighted?optimized:fallback;
        const auto& controls=has_weighted?optimized_controls:fallback_controls;
        std::vector<Footstep> footsteps;
        auto replay=rolloutSequence(*base,controls,goal,final_goal,final_radius,&footsteps);
        evidence.reroll_valid=replay.valid && replay.cost==selected.cost && replay.steps==selected.steps &&
                              replay.terminal==selected.terminal &&
                              (!timed_footprint || timedFootprintFree(replay));
        if(evidence.reroll_valid) {
            last_debug_metrics_.weighted_fallback=evidence.weighted_checks>0 && !has_weighted;
            if (timed_footprint && !has_weighted) {
                evidence.best_verified_costs.back()=replay.cost;
                last_debug_metrics_.best_total_cost=replay.cost;
            }
            last_plan_valid_=true;last_debug_metrics_.executed_total_cost=replay.cost;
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
            command=Eigen::Vector3d(cfg_.nominal_al,cfg_.nominal_aw,controls.front());
            warm_start_=controls;std::rotate(warm_start_.begin(),warm_start_.begin()+1,warm_start_.end());
            warm_start_.back()=0.;
        }
    }
    return finish();
}

} // namespace cane_planner
