#include <plan_manager.h>
#include <mppi_replay_capture.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseArray.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/Float64MultiArray.h>
#include <std_msgs/String.h>

#include <boost/make_shared.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

namespace cane_planner
{
namespace
{

// Call only for a due deadline and a validated positive period. Preserve the
// phase after jitter; skip missed slots without launching catch-up work.
ros::Time nextPeriodicDeadline(const ros::Time& phase,const ros::Time& now,double period)
{
    const int64_t period_ns=ros::Duration(period).toNSec();
    const int64_t slots=(now-phase).toNSec()/period_ns+1;
    ros::Duration advance;advance.fromNSec(slots*period_ns);
    return phase+advance;
}

void clipReferenceToObservedGrid(ConvexCorridor::Polygon& path, const ConvexCorridor::Grid& grid,
                                 double clearance)
{
    using Point = Eigen::Vector2d;
    const Point inset = Point::Constant(clearance + 2e-9);
    const Eigen::AlignedBox2d bounds(grid.origin + inset,
        grid.origin + grid.resolution * Point(grid.width, grid.height) - inset);
    if (path.empty() || !bounds.contains(path.front())) {
        path.clear();
        return;
    }
    for (size_t i = 1; i < path.size(); ++i) {
        if (bounds.contains(path[i])) continue;
        const Point previous = path[i - 1];
        const Point delta = path[i] - previous;
        double fraction = 1.;
        for (int axis = 0; axis < 2; ++axis) {
            if (path[i][axis] < bounds.min()[axis])
                fraction = std::min(fraction, (bounds.min()[axis] - previous[axis]) / delta[axis]);
            if (path[i][axis] > bounds.max()[axis])
                fraction = std::min(fraction, (bounds.max()[axis] - previous[axis]) / delta[axis]);
        }
        path.resize(i);
        if (fraction * delta.norm() > 1e-9) path.push_back(previous + fraction * delta);
        return;
    }
}

visualization_msgs::MarkerPtr makeSandoHeatmapMarker(const Astar::GlobalReferenceQuery& query,
                                                   std::vector<float> heat,
                                                   const ros::Time& stamp)
{
    if (heat.empty()) return {};
    const auto& grid = query.grid;
    Eigen::AlignedBox2i cells = query.observed_cells;
    if (cells.isEmpty()) {
        // Keep a bounded display for other modes that use a full search map.
        const double half_width_cells = 3.0 / grid.resolution;
        const Eigen::Array2d center_index = (query.start - grid.origin).array() / grid.resolution - .5;
        const Eigen::Array2d grid_size(grid.width, grid.height);
        cells = Eigen::AlignedBox2i(
            (center_index - half_width_cells).ceil().max(0.).min(grid_size).cast<int>().matrix(),
            (center_index + half_width_cells).ceil().max(0.).min(grid_size).cast<int>().matrix());
    }

    auto marker=boost::make_shared<visualization_msgs::Marker>();
    marker->header.frame_id="world";
    marker->header.stamp=stamp;
    marker->ns="sando_heatmap";
    marker->type=visualization_msgs::Marker::CUBE_LIST;
    marker->action=visualization_msgs::Marker::ADD;
    marker->pose.orientation.w=1.;
    marker->scale.x=marker->scale.y=grid.resolution;
    marker->scale.z=.01;
    marker->color.a=.65;
    marker->lifetime=ros::Duration(.6);
    for (int y=cells.min().y();y<cells.max().y();++y) for (int x=cells.min().x();x<cells.max().x();++x) {
        const size_t i=size_t(y)*grid.width+x;
        if (heat[i]<=0.f) continue;
        geometry_msgs::Point point;
        point.x=grid.origin.x()+(x+.5)*grid.resolution;
        point.y=grid.origin.y()+(y+.5)*grid.resolution;
        point.z=.06;
        marker->points.push_back(point);
        // Keep the color scale comparable across weight settings and frames.
        const float t=std::min(1.f,heat[i]/1.2f);
        std_msgs::ColorRGBA color;
        color.r=std::min(1.f,2.f*t);
        color.g=1.f-std::abs(2.f*t-1.f);
        color.b=std::max(0.f,1.f-2.f*t);
        color.a=marker->color.a;
        marker->colors.push_back(color);
    }
    if (marker->points.empty()) marker->action=visualization_msgs::Marker::DELETE;
    return marker;
}

void certifyCorridorRoot(ConvexCorridor::Result& result, const Eigen::Vector2d& root,
    const std::vector<Eigen::Vector2d>& relative, bool allow_union)
{
    if (!result.feasible)
        return;
    // Match the controller's root union check before committing new geometry.
    if (root.allFinite() && std::any_of(result.segments.begin(), result.segments.end(),
            [&](const ConvexCorridor::Segment& segment) {
                return ConvexCorridor::containsFootprint(segment, root, relative, 1e-6);
            }))
        return;
    if (allow_union && relative.size() >= 3 &&
        ConvexCorridor::containsFootprintInUnion(result.segments,ConvexCorridor::unionBoundary(result.segments),
                                                root,relative))
        return;
    result.feasible = false;
    result.complete = false;result.covered_length = 0.;
    result.segments.clear();
    result.failure_reason = ConvexCorridor::FailureReason::OUTPUT_CERTIFICATE;
    result.diagnostics.stage = ConvexCorridor::FailureStage::OUTPUT_CERTIFICATE;
    result.failure_segment_index = 0;
    result.failure_s = 0.;
    result.failure_position = root;
    result.failure_position_valid = root.allFinite();
}

double cross2d(const Eigen::Vector2d& a, const Eigen::Vector2d& b)
{
    return a.x() * b.y() - a.y() * b.x();
}

std::vector<Eigen::Vector2d> convexHull2D(std::vector<Eigen::Vector2d> points)
{
    if (points.size() <= 3)
        return points;

    std::sort(points.begin(), points.end(),
              [](const Eigen::Vector2d& a, const Eigen::Vector2d& b)
              {
                  if (std::abs(a.x() - b.x()) > 1e-9)
                      return a.x() < b.x();
                  return a.y() < b.y();
              });

    std::vector<Eigen::Vector2d> hull;
    hull.reserve(points.size());
    for (const auto& p : points)
    {
        while (hull.size() >= 2 &&
               cross2d(hull.back() - hull[hull.size() - 2],
                       p - hull.back()) <= 1e-9)
        {
            hull.pop_back();
        }
        hull.push_back(p);
    }

    const size_t lower_size = hull.size();
    for (int i = static_cast<int>(points.size()) - 2; i >= 0; --i)
    {
        const auto& p = points[static_cast<size_t>(i)];
        while (hull.size() > lower_size &&
               cross2d(hull.back() - hull[hull.size() - 2],
                       p - hull.back()) <= 1e-9)
        {
            hull.pop_back();
        }
        hull.push_back(p);
    }
    if (!hull.empty())
        hull.pop_back();
    return hull;
}

std::vector<Eigen::Vector2d> buildHumanCaneFootprintWorld(
    const Eigen::Vector2d& center,
    const Eigen::Vector2d& forward,
    const DynamicWalkingCorridor::Config& cfg)
{
    std::vector<Eigen::Vector2d> vertices;
    if (!cfg.human_cane_footprint_enable)
        return vertices;

    Eigen::Vector2d f = forward;
    if (f.norm() < 1e-6)
        f = Eigen::Vector2d::UnitX();
    else
        f.normalize();
    const Eigen::Vector2d l(-f.y(), f.x());

    const int samples = std::max(4, cfg.human_cane_footprint_samples);
    const double body_radius = std::max(
        0.0, cfg.human_cane_body_radius + cfg.human_cane_safety_margin);
    const double front_radius = std::max(
        0.0, cfg.human_cane_front_radius + cfg.human_cane_safety_margin);
    const double cane_length = std::max(0.0, cfg.human_cane_cane_length);

    auto appendDisk = [&](const Eigen::Vector2d& disk_center,
                          const double radius)
    {
        if (radius < 1e-6)
        {
            vertices.push_back(disk_center);
            return;
        }
        for (int i = 0; i < samples; ++i)
        {
            const double theta =
                2.0 * std::acos(-1.0) *
                static_cast<double>(i) / static_cast<double>(samples);
            vertices.push_back(
                disk_center + radius *
                (std::cos(theta) * f + std::sin(theta) * l));
        }
    };

    appendDisk(center, body_radius);
    appendDisk(center + cane_length * f, front_radius);
    return convexHull2D(vertices);
}

}  // namespace

    PlannerManager::~PlannerManager()
    {
    }
    //------------------- real experience ---------------------
    void PlannerManager::Param_init(ros::NodeHandle &nh)
    {
        nh.param("manager/max_vel", pp_.max_vel_, -1.0);
        nh.param("manager/max_acc", pp_.max_acc_, -1.0);
        nh.param("manager/max_jerk", pp_.max_jerk_, -1.0);
        nh.param("manager/dynamic_environment", pp_.dynamic_, -1);
        nh.param("manager/clearance_threshold", pp_.clearance_, -1.0);
        nh.param("manager/local_segment_length", pp_.local_traj_len_, -1.0);
        nh.param("manager/control_points_distance", pp_.ctrl_pt_dist, -1.0);

        nh.param("fsm/thresh_replan", replan_thresh_, -1.0);
        nh.param("fsm/thresh_no_replan", no_replan_thresh_, -1.0);

        nh.param("planner_node/simulation", simulation_, false);
        nh.param("planner_node/gazebo_sim", gazebo_sim_, false);
        nh.param("manager/sim_speed", sim_speed_, 0.5);  // 仿真行走速度 m/s
        if (planner_ != 3)
        {
            nh.param("manager/global_wp_spacing", global_wp_spacing_, 1.0);
            nh.param("manager/global_wp_smoothing_enable", global_wp_smoothing_enable_, false);
            nh.param("manager/global_wp_smoothing_radius", global_wp_smoothing_radius_, 0.45);
            nh.param("manager/global_wp_smoothing_min_turn_angle",
                     global_wp_smoothing_min_turn_angle_, 0.55);
            nh.param("manager/global_wp_smoothing_samples", global_wp_smoothing_samples_, 4);
        }
        nh.param("manager/global_wp_arrival_radius", global_wp_arrival_radius_, 0.1);
        nh.param("manager/lookahead_dist", lookahead_dist_, 1.0);
        nh.param("mpc/fov_range", mpc_fov_range_, 5.0);
        nh.param("mpc/debug_enable", mpc_debug_enable_, true);
        if (planner_ == 4)
        {
            nh.param("mpc/stop_advice_enable", mpc_stop_advice_enable_, true);
            nh.param("mpc/stop_advice_enforce", mpc_stop_advice_enforce_, true);
            nh.param("mpc/interaction_enable", mpc_interaction_enable_, false);
            nh.param("mpc/interaction_enable_yield", mpc_interaction_enable_yield_, false);
            nh.param("mpc/interaction_st_horizon", mpc_interaction_st_horizon_, 4.0);
            nh.param("mpc/interaction_yield_trigger_time", mpc_interaction_yield_trigger_time_, 2.5);
            nh.param("mpc/interaction_robot_radius", mpc_interaction_robot_radius_, 0.25);
            nh.param("mpc/interaction_yield_safety_margin", mpc_interaction_yield_safety_margin_, 0.20);
            nh.param("mpc/interaction_front_min", mpc_interaction_front_min_, 0.3);
            nh.param("mpc/interaction_front_max", mpc_interaction_front_max_, 4.0);
            nh.param("mpc/interaction_corridor_width", mpc_interaction_corridor_width_, 0.7);
            nh.param("mpc/interaction_cross_speed", mpc_interaction_cross_speed_, 0.15);
            nh.param("mpc/interaction_time_gap", mpc_interaction_time_gap_, 0.8);
            nh.param("mpc/interaction_min_robot_speed", mpc_interaction_min_robot_speed_, 0.15);
            nh.param("mpc/interaction_cpa_horizon", mpc_interaction_cpa_horizon_, 3.0);
            nh.param("mpc/interaction_cpa_dist", mpc_interaction_cpa_dist_, 0.8);
            nh.param("mpc/interaction_use_cpa_check", mpc_interaction_use_cpa_check_, true);
        }
        nh.param("mpc/nominal_al", mpc_nominal_al_, 0.40);
        nh.param("lfpc/t_sup", lfpc_t_sup_, 0.35);
        nh.param("lfpc/delta_t", lfpc_delta_t_, 0.07);
    }


    void PlannerManager::init(ros::NodeHandle &nh)
    {
        nh_ = nh;
        // init FSM
        exec_state_ = FSM_STATE::INIT;
        have_odom_ = false;
        have_target_ = false;
        Param_init(nh);
        measured_guidance_ = planner_ == 3 && !simulation_ && !gazebo_sim_;
        if (measured_guidance_) {
            if (!std::isfinite(lfpc_t_sup_) || lfpc_t_sup_ <= 0.)
                throw std::invalid_argument("Guidance requires a positive nominal support duration");
            measured_pose_pub_ = nh.advertise<geometry_msgs::PoseStamped>("/cane/measured_pose", 1);
            heading_cue_pub_ = nh.advertise<geometry_msgs::PoseArray>("/cane/heading_cue", 1);
        }
        bool disable_esdf;
        nh.param("planner_node/disable_esdf", disable_esdf, false);
        nh.param("astar/sando_heatmap", astar_sando_heatmap_, false);
        if ((astar_sando_heatmap_ && planner_!=3) ||
            (disable_esdf && (!astar_sando_heatmap_ || !simulation_ || gazebo_sim_)))
            throw std::invalid_argument("SANDO heat map requires planner 3; disabling ESDF requires lightweight simulation");
        sim_local_observation_ = astar_sando_heatmap_ && simulation_ && !gazebo_sim_;
        bool use_static_map, use_static_esdf;
        nh.param("Collision/use_static_global_map", use_static_map, false);
        nh.param("Collision/use_static_global_esdf", use_static_esdf, false);
        const bool use_local_inflated_map = sim_local_observation_ && !use_static_map && !use_static_esdf;
        // init detector
        // ROS_WARN(" onboard detector start");
        // detector_.reset(new onboardDetector::dynamicDetector(nh));
        // init esdf_map and collision
        ROS_WARN(" sdf_map and collision start");
        sdf_map_.reset(new fast_planner::SDFMap);
        // sdf_map_->setDetector(detector_);
        sdf_map_->initMap(nh,!disable_esdf,use_local_inflated_map);
        collision_.reset(new CollisionDetection);
        collision_->init(nh,disable_esdf,use_local_inflated_map);
        collision_->setMap(sdf_map_);
        if (sim_local_observation_) {
            sim_observation_half_extent_ = sdf_map_->getLocalUpdateRange().head<2>();
            if ((!use_local_inflated_map && !collision_->usesProjectedStaticMap()) || !sim_observation_half_extent_.allFinite() ||
                (sim_observation_half_extent_.array() <= 0.).any())
                throw std::invalid_argument("Lightweight SANDO simulation requires inflated occupancy and a positive local map range");
        }
        if(astar_sando_heatmap_)
            ROS_INFO("[SANDO A*] Heat map enabled; ESDF computation %s",
                     disable_esdf?"disabled":"enabled");
        if (use_local_inflated_map)
            ROS_INFO("[SANDO A*] Using the moving window of inflated simulation occupancy");
        // init kin planner
        ROS_WARN(" Astar planer start");
        astar_finder_.reset(new Astar);
        astar_finder_->setParam(nh);
        astar_finder_->setCollision(collision_);
        astar_finder_->init();
        // init lfpc model
        ROS_WARN(" LFPC model start");
        lfpc_model_.reset(new LFPC);
        lfpc_model_->initializeModel(nh);
        lfpc_model_->setCollisionDetection(collision_);
        // Dedicated LFPC scratch instance for KinodynamicAstar search so tree
        // expansion never overwrites the live plant state in lfpc_model_.
        kin_lfpc_model_.reset(new LFPC);
        kin_lfpc_model_->initializeModel(nh);
        kin_lfpc_model_->setCollisionDetection(collision_);
        // init kin planner
        ROS_WARN(" kinodynamic planer start");
        kin_finder_.reset(new KinodynamicAstar);
        kin_finder_->setParam(nh);
        kin_finder_->setCollision(collision_);
        kin_finder_->setModel(kin_lfpc_model_);
        kin_finder_->init();
        if (planner_ == 2)
        {
            nh.param("use_pedestrians", kin_use_pedestrians_, false);
            double fallback_age = 0.5;
            nh.param("pedestrian/max_age", fallback_age, 0.5);
            nh.param("kinastar/pedestrian_max_age", kin_pedestrian_max_age_, fallback_age);
            if (!std::isfinite(kin_pedestrian_max_age_) || kin_pedestrian_max_age_ <= 0.0)
                kin_pedestrian_max_age_ = 0.5;
        }
        // init MPC controllers (planner=3: LFPC/LIPM MPPI, planner=4: kinematic MPPI)
        if (planner_ == 3)
        {
            ROS_WARN(" MPC controller start");
            mpc_controller_.reset(new MpcController);
            mpc_controller_->setParam(nh);
            mpc_controller_->setCollision(collision_);
            mpc_controller_->init();
        }
        else if (planner_ == 4)
        {
            ROS_WARN(" Kinematic MPPI controller start");
            kinematic_mppi_controller_.reset(new KinematicMppiController);
            kinematic_mppi_controller_->setParam(nh);
            kinematic_mppi_controller_->setCollision(collision_);
            kinematic_mppi_controller_->init();
        }
        if (planner_ == 4)
        {
            ROS_WARN(" Dynamic walking corridor start");
            dynamic_walking_corridor_.reset(new DynamicWalkingCorridor);
            dynamic_walking_corridor_->setParam(nh);
            dynamic_walking_corridor_->setCollision(collision_);
        }
        if (planner_ == 3)
        {
            ROS_WARN(" Mandatory static A* corridor start");
            convex_corridor_.reset(new ConvexCorridor);
            ConvexCorridor::Config cfg;
            nh.param("convex_corridor/local_radius", cfg.local_radius, 1.5);
            nh.param("convex_corridor/clearance", cfg.clearance, 0.002);
            nh.param("convex_corridor/max_segment_length", cfg.max_segment_length, 1.0);
            nh.param("convex_corridor/max_seconds", cfg.max_seconds, 0.5);
            nh.param("convex_corridor/iterations", cfg.iterations, 4);
            nh.param("convex_corridor/optimizer_iterations", cfg.optimizer_iterations, 150);
            nh.param("convex_corridor/max_regions", cfg.max_regions, 100);
            nh.param("convex_corridor/adaptive_sampling",cfg.adaptive_sampling,true);
            nh.param("convex_corridor/planning_length",corridor_planning_length_,8.);
            nh.param("manager/global_replan_period",global_replan_period_,.2);
            nh.param("astar/w_pedestrian_prediction",astar_pedestrian_weight_,4.);
            nh.param("astar/sando_pedestrian_heat_weight",astar_sando_pedestrian_heat_weight_,1.);
            nh.param("astar/sando_time_attenuation_enable",astar_sando_time_attenuation_enable_,false);
            nh.param("astar/sando_time_attenuation_v_ref",astar_sando_time_attenuation_v_ref_,1.4);
            nh.param("astar/sando_time_attenuation_sigma_t",astar_sando_time_attenuation_sigma_t_,0.8);
            if(!std::isfinite(astar_pedestrian_weight_) || astar_pedestrian_weight_<0.) {
                ROS_WARN("[Astar] Invalid pedestrian prediction weight, using 0.");
                astar_pedestrian_weight_=0.;
            }
            if(!std::isfinite(astar_sando_pedestrian_heat_weight_) || astar_sando_pedestrian_heat_weight_<0.) {
                ROS_WARN("[Astar] Invalid SANDO pedestrian heat weight, using 1.");
                astar_sando_pedestrian_heat_weight_=1.;
            }
            if(!std::isfinite(astar_sando_time_attenuation_v_ref_) || astar_sando_time_attenuation_v_ref_<=0.) {
                ROS_WARN("[Astar] Invalid SANDO time attenuation v_ref, using 1.4.");
                astar_sando_time_attenuation_v_ref_=1.4;
            }
            if(!std::isfinite(astar_sando_time_attenuation_sigma_t_) || astar_sando_time_attenuation_sigma_t_<=0.) {
                ROS_WARN("[Astar] Invalid SANDO time attenuation sigma_t, using 0.8.");
                astar_sando_time_attenuation_sigma_t_=0.8;
            }
            nh.param("convex_corridor/preview_length",corridor_preview_length_,20.);
            nh.param("convex_corridor/preview_enabled",corridor_preview_enabled_,true);
            nh.param("convex_corridor/preview_period",corridor_preview_period_,.2);
            nh.param("timed_corridor/preview",timed_corridor_preview_,false);
            nh.param("mpc/timed_corridor_enable",mpc_timed_corridor_enabled_,false);
            nh.param("mpc/point_corridor_enable",mpc_point_corridor_enabled_,true);
            nh.param("mpc/keep_warm_start_on_replan",mpc_keep_warm_start_on_replan_,false);
            nh.param("mpc/timed_goal_section_enable",mpc_timed_goal_section_enabled_,false);
            nh.param("mpc/stop_recovery_cycles",mpc_stop_recovery_cycles_,3);
            if(mpc_stop_recovery_cycles_<1) {
                ROS_WARN("[MPC] Invalid mpc/stop_recovery_cycles, using 1.");
                mpc_stop_recovery_cycles_=1;
            }
            nh.param("timed_corridor/max_segments",timed_corridor_max_segments_,5);
            nh.param("timed_corridor/max_segment_length",timed_corridor_max_segment_length_,1.);
            convex_corridor_->setConfig(cfg);
            nh.param("use_pedestrians", pedestrians_enabled_, false);
            nh.param("pedestrian/max_age", pedestrian_max_age_, .5);
            nh.param("pedestrian/safety_radius", pedestrian_config_.safety_radius, .4);
            nh.param("pedestrian/body_margin",pedestrian_config_.body_margin,.03);
            nh.param("pedestrian/wall_gain", pedestrian_config_.wall_gain, 1.);
            nh.param("pedestrian/system_gain", pedestrian_config_.system_gain, 1.);
            nh.param("pedestrian/peer_gain", pedestrian_config_.peer_gain, 1.);
            nh.param("pedestrian/decay_length", pedestrian_config_.decay_length, .5);
            nh.param("pedestrian/fov_amplification", pedestrian_config_.fov_amplification, 2.);
            nh.param("pedestrian/alpha", pedestrian_config_.alpha, .3);
            nh.param("pedestrian/max_force", pedestrian_config_.max_force, 4.);
            nh.param("pedestrian/max_extension", pedestrian_config_.max_extension, 1.5);
            nh.param("pedestrian/influence_distance", pedestrian_config_.influence_distance, 3.);
            nh.param("pedestrian/max_seconds", pedestrian_config_.max_seconds, .02);
            astar_finder_->setCorridorEdgeClearance(cfg.clearance);
            corridor_failure_directory_ = defaultCorridorFailureDirectory();
            if (corridor_failure_directory_.empty())
                ROS_ERROR("[StaticCorridor] failure snapshot directory unavailable: set ROS_HOME or HOME");
            else
                ROS_INFO("[StaticCorridor] first failure snapshot per goal: %s", corridor_failure_directory_.c_str());
        }
        //init bspline
        ROS_WARN(" Bspline start");
        bspline_init_.reset(new NonUniformBspline);
        // init bspline optimizer
        ROS_WARN(" Bspline optimizer start");
        bspline_optimizers_.reset(new BsplineOptimizer);
        bspline_optimizers_->setParam(nh);
        // replan
        goal_sub =
            nh.subscribe("/move_base_simple/goal", 1, &PlannerManager::GoalCallback, this);
        waypoint_sub_ =
            nh.subscribe("/waypoint_generator/waypoints", 1, &PlannerManager::waypointCallback, this);
        odom_sub_ =
            nh.subscribe("/odom_world", 1, &PlannerManager::odometryCallback, this);
        // Never overwrite measured localization with an RViz initial pose.
        if (!measured_guidance_)
            start_sub_ = nh.subscribe("/initialpose", 1, &PlannerManager::startCallback, this);
        // 订阅动态障碍物信息话题
        dyn_obs_sub_ = nh.subscribe("/onboard_detector/dynamic_obstacles_info", 10, 
                                     &PlannerManager::dynamicObstaclesCallback, this);
        // Timer
        timed_sim_execution_=planner_==3 && simulation_ && !gazebo_sim_;
        kin_lfpc_sim_execution_=planner_==2 && simulation_ && !gazebo_sim_;
        nh.param("human_response/enabled",human_response_enabled_,false);
        double response_delay;
        nh.param("human_response/reaction_delay",response_delay,.3);
        if(human_response_enabled_ && (!timed_sim_execution_ || !human_response_.setDelay(response_delay))) {
            ROS_FATAL("Human steering response requires planner 3 lightweight simulation and a finite nonnegative delay");
            throw std::invalid_argument("invalid human_response configuration");
        }
        human_response_diag_pub_=nh.advertise<std_msgs::Float64MultiArray>("/mpc/human_response_diagnostics",20);
        human_response_vis_pub_=nh.advertise<visualization_msgs::MarkerArray>("/mpc/human_response",1);
        mppi_replay_pub_=nh.advertise<plan_manage::MppiReplayInput>("/mpc/replay_input", 4);
        execution_diag_pub_=nh.advertise<std_msgs::Float64MultiArray>("/mpc/execution_diagnostics",20);
        if(timed_sim_execution_ || kin_lfpc_sim_execution_)execution_timer_=nh.createTimer(ros::Duration(.02), &PlannerManager::executionCallback,this);
        exec_timer_ =
            nh.createTimer(ros::Duration(0.1), &PlannerManager::execFSMCallback, this);
        // replan_timer_ =
            // nh.createTimer(ros::Duration(0.1), &PlannerManager::checkCollisionCallback, this);
        // Visial
        astar_pub_ = nh.advertise<visualization_msgs::Marker>("/planning_vis/kinpath_sample", 20);
        kin_vis_pub_ = nh.advertise<visualization_msgs::Marker>("/planning_vis/kin_astar", 20);
        kin_foot_pub_ = nh.advertise<visualization_msgs::Marker>("/planning_vis/kin_foot", 20);
        // Path
        kin_path_pub_ = nh.advertise<nav_msgs::Path>("/kin_astar/path", 20);
        a_path_pub_ = nh.advertise<nav_msgs::Path>("/astar/path", 20, true);
        if (astar_sando_heatmap_)
            sando_heatmap_pub_=nh.advertise<visualization_msgs::Marker>("/astar/sando_heatmap",1);
        traj_pub_ = nh.advertise<nav_msgs::Path>("/planning_vis/trajectory", 20);
        // MPC vis
        mpc_vis_pub_ = nh.advertise<visualization_msgs::Marker>("/planning_vis/mpc_rollout", 20);
        mpc_foot_pub_ = nh.advertise<visualization_msgs::Marker>("/planning_vis/mpc_foot", 20);
        mpc_path_pub_ = nh.advertise<nav_msgs::Path>("/mpc/path", 20);
        sim_odom_pub_ = nh.advertise<nav_msgs::Odometry>("/sim_odom", 20);
        mpc_fov_pub_ = nh.advertise<visualization_msgs::Marker>("/mpc/fov_range", 10);
        mpc_wp_pub_ = nh.advertise<visualization_msgs::Marker>("/mpc/current_waypoint", 10);
        mpc_wps_pub_ = nh.advertise<visualization_msgs::Marker>("/mpc/waypoints", 10, true);
        risk_field_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/mpc/risk_field", 1);
        risk_halo_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/mpc/risk_halo", 1);
        mpc_timed_collision_pub_ = nh.advertise<visualization_msgs::MarkerArray>("/mpc/timed_collision", 1);
        mpc_timed_plan_pub_ = nh.advertise<visualization_msgs::MarkerArray>("/mpc/timed_plan", 1);
        mpc_timed_path_pub_ = nh.advertise<nav_msgs::Path>("/mpc/timed_best_path", 1);
        mpc_best_traj_pub_ = nh.advertise<visualization_msgs::Marker>("/mpc/best_traj", 10);
        mpc_selected_footsteps_pub_ = nh.advertise<visualization_msgs::MarkerArray>("/mpc/selected_footsteps", 1);
        transaction_diag_pub_ = nh.advertise<std_msgs::Float64MultiArray>("/mpc/transaction_diagnostics",10);
        timed_corridor_diag_pub_ = nh.advertise<std_msgs::Float64MultiArray>("/mpc/timed_corridor_diagnostics",10);
        mpc_debug_metrics_pub_ = nh.advertise<std_msgs::Float64MultiArray>("/mpc/debug_metrics", 10);
        mpc_stop_advice_pub_ = nh.advertise<std_msgs::Bool>("/mpc/stop_advice", 10);
        mpc_stop_reason_pub_ = nh.advertise<std_msgs::String>("/mpc/stop_reason", 10);
        mpc_interaction_scene_pub_ = nh.advertise<std_msgs::String>("/mpc/interaction_scene", 10);
        mpc_interaction_mode_pub_ = nh.advertise<std_msgs::String>("/mpc/interaction_mode", 10);
        mpc_interaction_debug_pub_ = nh.advertise<std_msgs::Float64MultiArray>("/mpc/interaction_debug", 10);
        mpc_dynamic_body_pub_ = nh.advertise<visualization_msgs::MarkerArray>("/mpc/dynamic_obstacle_bodies", 10);
        mpc_walking_corridor_pub_ = nh.advertise<visualization_msgs::MarkerArray>("/mpc/walking_corridors", 10);
        mpc_walking_corridor_debug_pub_ = nh.advertise<std_msgs::String>("/mpc/walking_corridor_debug", 10);
        mpc_convex_corridor_pub_ = nh.advertise<visualization_msgs::MarkerArray>("/mpc/convex_corridor", 10);
        corridor_preview_pub_=nh.advertise<visualization_msgs::MarkerArray>("/mpc/corridor_preview",1);
        human_cane_pub_=nh.advertise<visualization_msgs::MarkerArray>("/mpc/human_cane",1);
        mpc_convex_corridor_debug_pub_ = nh.advertise<std_msgs::String>("/mpc/convex_corridor_debug", 10);
        if (gazebo_sim_)
        {
            cmd_vel_pub_ = nh.advertise<geometry_msgs::Twist>("/cmd_vel_footprint", 10);
            steer_pub_ = nh.advertise<std_msgs::Float64>(
                "/steering_joint_position_controller/command", 10);
        }
    }
    // real experience callback waypoint or goal
    bool PlannerManager::shouldIgnoreDuplicateGoal(const Eigen::Vector2d& goal, double yaw, const char* source)
    {
        const ros::Time now = ros::Time::now();
        if (std::isfinite(last_goal_cmd_(0)) && !last_goal_cmd_time_.isZero())
        {
            const double xy_diff = (goal - last_goal_cmd_).norm();
            const double yaw_diff = std::abs(std::atan2(std::sin(yaw - last_goal_yaw_),
                                                        std::cos(yaw - last_goal_yaw_)));
            const double dt = (now - last_goal_cmd_time_).toSec();
            if (xy_diff < duplicate_goal_xy_thresh_ &&
                yaw_diff < duplicate_goal_yaw_thresh_ &&
                dt >= 0.0 && dt < duplicate_goal_time_window_)
            {
                ROS_INFO_THROTTLE(1.0,
                                  "[FSM] Ignoring duplicate %s goal within %.2fs: pos_diff=%.3f yaw_diff=%.3f",
                                  source, duplicate_goal_time_window_, xy_diff, yaw_diff);
                return true;
            }
        }

        last_goal_cmd_ = goal;
        last_goal_yaw_ = yaw;
        last_goal_cmd_time_ = now;
        return false;
    }

    Eigen::Vector2d PlannerManager::computeInteractionPathForward(const Eigen::Vector3d& current_com) const
    {
        Eigen::Vector2d path_forward(mpc_sim_goal_(0) - current_com(0),
                                     mpc_sim_goal_(1) - current_com(1));
        if (path_forward.norm() < 1e-3)
        {
            path_forward = Eigen::Vector2d(std::cos(start_state_(2)),
                                           std::sin(start_state_(2)));
        }
        else
        {
            path_forward.normalize();
        }
        return path_forward;
    }

    double PlannerManager::estimateInteractionRobotSpeed() const
    {
        const double t_sup = std::max(1e-3, lfpc_t_sup_);
        const double nominal_speed = mpc_nominal_al_ / t_sup;
        return std::max(mpc_interaction_min_robot_speed_, nominal_speed);
    }

    const char* PlannerManager::interactionSceneName(InteractionScene scene) const
    {
        switch (scene)
        {
            case SCENE_CROSSING:
                return "crossing";
            case SCENE_NONE:
            default:
                return "none";
        }
    }

    const char* PlannerManager::interactionModeName(InteractionMode mode) const
    {
        switch (mode)
        {
            case MODE_YIELD:
                return "YIELD";
            case MODE_CONTINUE:
            default:
                return "CONTINUE";
        }
    }

    void PlannerManager::updateInteractionDebug(const Eigen::Vector3d& current_com,
                                                const std::vector<Eigen::Vector3d>& obs_pos,
                                                const std::vector<Eigen::Vector3d>& obs_vel,
                                                const std::vector<Eigen::Vector3d>& obs_size)
    {
        mpc_interaction_debug_ = InteractionDebug();

        if (!mpc_interaction_enable_)
        {
            mpc_interaction_scene_ = SCENE_NONE;
            mpc_interaction_mode_ = MODE_CONTINUE;
            mpc_interaction_st_yield_latched_ = false;
            mpc_interaction_st_latched_obs_idx_ = -1;
            return;
        }

        const Eigen::Vector2d path_forward = computeInteractionPathForward(current_com);
        const Eigen::Vector2d path_left(-path_forward.y(), path_forward.x());
        const Eigen::Vector2d robot_pos(current_com(0), current_com(1));
        const double robot_speed = estimateInteractionRobotSpeed();
        const Eigen::Vector2d robot_vel = path_forward * robot_speed;

        mpc_interaction_debug_.path_forward = path_forward;
        mpc_interaction_debug_.robot_speed_used = robot_speed;

        double best_st_score = std::numeric_limits<double>::infinity();
        InteractionDebug best_st_debug = mpc_interaction_debug_;
        InteractionDebug latched_st_debug = mpc_interaction_debug_;
        bool has_latched_st_debug = false;

        for (size_t oi = 0; oi < obs_pos.size(); ++oi)
        {
            const Eigen::Vector2d obs_p(obs_pos[oi](0), obs_pos[oi](1));
            const Eigen::Vector2d obs_v(obs_vel[oi](0), obs_vel[oi](1));
            const Eigen::Vector2d rel = obs_p - robot_pos;

            InteractionDebug candidate;
            candidate.obs_idx = static_cast<int>(oi);
            candidate.front = rel.dot(path_forward);
            candidate.lateral = rel.dot(path_left);
            candidate.v_front = obs_v.dot(path_forward);
            candidate.v_lateral = obs_v.dot(path_left);
            candidate.robot_speed_used = robot_speed;
            candidate.path_forward = path_forward;

            const double abs_v_lateral = std::abs(candidate.v_lateral);
            candidate.t_ped_to_path =
                std::abs(candidate.lateral) / std::max(1e-3, abs_v_lateral);
            if (abs_v_lateral > 1e-3)
            {
                candidate.signed_t_ped_to_path =
                    -candidate.lateral / candidate.v_lateral;
                candidate.ped_before_path = candidate.signed_t_ped_to_path > 0.0;
                candidate.ped_at_or_after_path = candidate.signed_t_ped_to_path <= 0.0;
            }
            candidate.t_robot_to_cross =
                candidate.front / std::max(mpc_interaction_min_robot_speed_, robot_speed);
            const double signed_ped_time =
                abs_v_lateral > 1e-3 ? candidate.signed_t_ped_to_path :
                candidate.t_ped_to_path;
            candidate.time_gap = candidate.t_robot_to_cross - signed_ped_time;

            const Eigen::Vector2d v_rel = obs_v - robot_vel;
            const double v_rel_sq = v_rel.squaredNorm();
            if (v_rel_sq > 1e-6)
            {
                candidate.t_cpa = -rel.dot(v_rel) / v_rel_sq;
                const Eigen::Vector2d cpa_rel = rel + v_rel * candidate.t_cpa;
                candidate.d_cpa = cpa_rel.norm();
                candidate.cpa_conflict =
                    candidate.t_cpa > 0.0 &&
                    candidate.t_cpa < mpc_interaction_cpa_horizon_ &&
                    candidate.d_cpa < mpc_interaction_cpa_dist_;
            }

            const double ped_radius =
                oi < obs_size.size() ?
                0.5 * std::max(std::abs(obs_size[oi](0)),
                                std::abs(obs_size[oi](1))) :
                0.25;
            candidate.st_safety_radius =
                std::max(0.0, mpc_interaction_robot_radius_) +
                std::max(0.0, ped_radius) +
                std::max(0.0, mpc_interaction_yield_safety_margin_);
            const double st_horizon =
                std::max(0.0, mpc_interaction_st_horizon_);
            const Eigen::Vector2d rel_path(candidate.front, candidate.lateral);
            const Eigen::Vector2d st_rel_vel(candidate.v_front - robot_speed,
                                             candidate.v_lateral);
            const double st_rel_vel_sq = st_rel_vel.squaredNorm();
            double st_t = 0.0;
            if (st_rel_vel_sq > 1e-6)
            {
                st_t = -rel_path.dot(st_rel_vel) / st_rel_vel_sq;
                st_t = std::max(0.0, std::min(st_horizon, st_t));
            }
            const double ped_front_at_t = candidate.front + candidate.v_front * st_t;
            const double ped_lateral_at_t = candidate.lateral + candidate.v_lateral * st_t;
            const double robot_front_at_t = robot_speed * st_t;
            const double st_dx = ped_front_at_t - robot_front_at_t;
            candidate.st_t_conflict = st_t;
            candidate.st_d_conflict = std::sqrt(st_dx * st_dx +
                                                ped_lateral_at_t * ped_lateral_at_t);
            candidate.st_robot_s = robot_front_at_t;
            candidate.st_ped_s = ped_front_at_t;
            const bool st_in_horizon = st_horizon > 1e-3;
            bool st_path_interval_valid = false;
            double st_path_t_enter = -1.0;
            double st_path_t_exit = -1.0;
            if (st_in_horizon)
            {
                const double tube_radius = candidate.st_safety_radius;
                if (std::abs(candidate.v_lateral) < 1e-6)
                {
                    if (std::abs(candidate.lateral) <= tube_radius)
                    {
                        st_path_t_enter = 0.0;
                        st_path_t_exit = st_horizon;
                        st_path_interval_valid = true;
                    }
                }
                else
                {
                    double t1 = (-tube_radius - candidate.lateral) /
                                candidate.v_lateral;
                    double t2 = (tube_radius - candidate.lateral) /
                                candidate.v_lateral;
                    if (t1 > t2)
                        std::swap(t1, t2);
                    st_path_t_enter = std::max(0.0, t1);
                    st_path_t_exit = std::min(st_horizon, t2);
                    st_path_interval_valid = st_path_t_enter <= st_path_t_exit;
                }

                if (st_path_interval_valid)
                {
                    const double front_enter =
                        candidate.front + candidate.v_front * st_path_t_enter;
                    const double front_exit =
                        candidate.front + candidate.v_front * st_path_t_exit;
                    const double min_front =
                        std::min(front_enter, front_exit);
                    const double max_front =
                        std::max(front_enter, front_exit);
                    const double path_span =
                        robot_speed * st_horizon + tube_radius;
                    const bool path_span_relevant =
                        max_front >= -tube_radius &&
                        min_front <= path_span;
                    if (!path_span_relevant)
                        st_path_interval_valid = false;
                }
            }
            candidate.st_path_occupied =
                st_path_interval_valid &&
                obs_v.norm() >= mpc_interaction_cross_speed_;
            candidate.st_path_t_enter =
                candidate.st_path_occupied ? st_path_t_enter : -1.0;
            candidate.st_path_t_exit =
                candidate.st_path_occupied ? st_path_t_exit : -1.0;
            const bool st_robot_on_path =
                robot_front_at_t >= -candidate.st_safety_radius &&
                robot_front_at_t <= robot_speed * st_horizon + candidate.st_safety_radius;
            const bool st_ped_near_path_span =
                ped_front_at_t >= -candidate.st_safety_radius &&
                ped_front_at_t <= robot_speed * st_horizon + candidate.st_safety_radius;
            const bool st_moving_ped =
                obs_v.norm() >= mpc_interaction_cross_speed_;
            const bool st_trigger_time_relevant =
                candidate.st_t_conflict <=
                std::max(0.0, mpc_interaction_yield_trigger_time_);
            const bool raw_st_conflict =
                st_in_horizon &&
                st_robot_on_path &&
                st_ped_near_path_span &&
                st_moving_ped &&
                candidate.st_path_occupied &&
                st_trigger_time_relevant &&
                candidate.st_d_conflict <= candidate.st_safety_radius;

            const bool in_front_range =
                candidate.front >= mpc_interaction_front_min_ &&
                candidate.front <= mpc_interaction_front_max_;
            const double crossing_detect_width =
                std::max(mpc_interaction_corridor_width_, 2.0 * mpc_interaction_corridor_width_);
            const bool lateral_relevant =
                std::abs(candidate.lateral) <= crossing_detect_width;
            const bool will_cross_path =
                std::abs(candidate.lateral) <= mpc_interaction_corridor_width_ ||
                (candidate.lateral * candidate.v_lateral < 0.0 &&
                 candidate.t_ped_to_path <= mpc_interaction_cpa_horizon_);
            const bool has_crossing_speed =
                abs_v_lateral >= mpc_interaction_cross_speed_;
            const bool moving_toward_path =
                candidate.lateral * candidate.v_lateral < 0.0 ||
                std::abs(candidate.lateral) <= mpc_interaction_corridor_width_;
            const bool timing_relevant =
                std::abs(candidate.time_gap) <= mpc_interaction_time_gap_ ||
                (mpc_interaction_use_cpa_check_ && candidate.cpa_conflict);

            candidate.candidate_valid =
                in_front_range && lateral_relevant && will_cross_path &&
                has_crossing_speed && moving_toward_path && timing_relevant;

            const bool crossing_type_candidate =
                has_crossing_speed &&
                moving_toward_path;
            const bool st_yield_entry_candidate =
                crossing_type_candidate &&
                candidate.ped_before_path &&
                candidate.st_path_occupied;
            candidate.st_conflict =
                raw_st_conflict && st_yield_entry_candidate;
            candidate.yield_required = candidate.st_conflict;

            if (mpc_interaction_st_yield_latched_ &&
                candidate.obs_idx == mpc_interaction_st_latched_obs_idx_)
            {
                has_latched_st_debug = true;
                latched_st_debug = candidate;
            }

            const double st_score =
                candidate.st_d_conflict +
                0.05 * candidate.st_t_conflict;
            if (st_yield_entry_candidate && st_score < best_st_score)
            {
                best_st_score = st_score;
                best_st_debug = candidate;
            }

        }

        const bool has_st_candidate =
            std::isfinite(best_st_score) &&
            best_st_debug.obs_idx >= 0;
        InteractionDebug active_st_debug = mpc_interaction_debug_;
        bool has_active_st_debug = false;

        if (has_st_candidate && best_st_debug.st_conflict)
        {
            mpc_interaction_st_yield_latched_ = true;
            mpc_interaction_st_latched_obs_idx_ = best_st_debug.obs_idx;
            active_st_debug = best_st_debug;
            has_active_st_debug = true;
        }
        else if (mpc_interaction_st_yield_latched_)
        {
            if (has_latched_st_debug && latched_st_debug.st_path_occupied)
            {
                active_st_debug = latched_st_debug;
                has_active_st_debug = true;
            }
            else
            {
                mpc_interaction_st_yield_latched_ = false;
                mpc_interaction_st_latched_obs_idx_ = -1;
            }
        }
        else if (has_st_candidate)
        {
            active_st_debug = best_st_debug;
            has_active_st_debug = true;
        }
        else
        {
            mpc_interaction_st_yield_latched_ = false;
            mpc_interaction_st_latched_obs_idx_ = -1;
        }

        if (has_active_st_debug)
        {
            active_st_debug.st_conflict =
                active_st_debug.st_conflict || mpc_interaction_st_yield_latched_;
            active_st_debug.candidate_valid = active_st_debug.st_conflict;
            active_st_debug.r_crossing =
                active_st_debug.st_conflict ?
                std::max(0.0, std::min(1.0,
                    (active_st_debug.st_safety_radius -
                     active_st_debug.st_d_conflict) /
                    std::max(1e-3, active_st_debug.st_safety_radius))) :
                0.0;
            mpc_interaction_debug_ = active_st_debug;
        }

        const bool st_yield_active =
            has_active_st_debug &&
            active_st_debug.st_conflict &&
            mpc_interaction_enable_yield_;
        mpc_interaction_scene_ = st_yield_active ? SCENE_CROSSING : SCENE_NONE;
        mpc_interaction_mode_ = st_yield_active ? MODE_YIELD : MODE_CONTINUE;
        mpc_interaction_debug_.crossing_confirm_count = st_yield_active ? 1 : 0;
        mpc_interaction_debug_.crossing_clear_count = st_yield_active ? 0 : 1;
        mpc_interaction_debug_.yield_required = st_yield_active;
    }

    void PlannerManager::publishInteractionState()
    {
        std_msgs::String scene_msg;
        scene_msg.data = interactionSceneName(mpc_interaction_scene_);
        mpc_interaction_scene_pub_.publish(scene_msg);

        std_msgs::String mode_msg;
        mode_msg.data = interactionModeName(mpc_interaction_mode_);
        mpc_interaction_mode_pub_.publish(mode_msg);

        std_msgs::Float64MultiArray debug_msg;
        debug_msg.data.reserve(35);
        debug_msg.data.push_back(mpc_interaction_enable_ ? 1.0 : 0.0);
        debug_msg.data.push_back(static_cast<double>(mpc_interaction_scene_));
        debug_msg.data.push_back(static_cast<double>(mpc_interaction_mode_));
        debug_msg.data.push_back(mpc_interaction_debug_.candidate_valid ? 1.0 : 0.0);
        debug_msg.data.push_back(static_cast<double>(mpc_interaction_debug_.obs_idx));
        debug_msg.data.push_back(mpc_interaction_debug_.front);
        debug_msg.data.push_back(mpc_interaction_debug_.lateral);
        debug_msg.data.push_back(mpc_interaction_debug_.v_front);
        debug_msg.data.push_back(mpc_interaction_debug_.v_lateral);
        debug_msg.data.push_back(mpc_interaction_debug_.t_ped_to_path);
        debug_msg.data.push_back(mpc_interaction_debug_.t_robot_to_cross);
        debug_msg.data.push_back(mpc_interaction_debug_.time_gap);
        debug_msg.data.push_back(mpc_interaction_debug_.t_cpa);
        debug_msg.data.push_back(mpc_interaction_debug_.d_cpa);
        debug_msg.data.push_back(mpc_interaction_debug_.cpa_conflict ? 1.0 : 0.0);
        debug_msg.data.push_back(mpc_interaction_debug_.robot_speed_used);
        debug_msg.data.push_back(mpc_interaction_debug_.path_forward.x());
        debug_msg.data.push_back(mpc_interaction_debug_.path_forward.y());
        debug_msg.data.push_back(mpc_interaction_debug_.r_crossing);
        debug_msg.data.push_back(static_cast<double>(mpc_interaction_debug_.crossing_confirm_count));
        debug_msg.data.push_back(static_cast<double>(mpc_interaction_debug_.crossing_clear_count));
        debug_msg.data.push_back(mpc_interaction_debug_.risk_front);
        debug_msg.data.push_back(mpc_interaction_debug_.signed_t_ped_to_path);
        debug_msg.data.push_back(mpc_interaction_debug_.ped_before_path ? 1.0 : 0.0);
        debug_msg.data.push_back(mpc_interaction_debug_.ped_at_or_after_path ? 1.0 : 0.0);
        debug_msg.data.push_back(mpc_interaction_debug_.yield_required ? 1.0 : 0.0);
        debug_msg.data.push_back(mpc_interaction_debug_.st_conflict ? 1.0 : 0.0);
        debug_msg.data.push_back(mpc_interaction_debug_.st_t_conflict);
        debug_msg.data.push_back(mpc_interaction_debug_.st_d_conflict);
        debug_msg.data.push_back(mpc_interaction_debug_.st_safety_radius);
        debug_msg.data.push_back(mpc_interaction_debug_.st_robot_s);
        debug_msg.data.push_back(mpc_interaction_debug_.st_ped_s);
        debug_msg.data.push_back(mpc_interaction_debug_.st_path_occupied ? 1.0 : 0.0);
        debug_msg.data.push_back(mpc_interaction_debug_.st_path_t_enter);
        debug_msg.data.push_back(mpc_interaction_debug_.st_path_t_exit);
        mpc_interaction_debug_pub_.publish(debug_msg);
    }

    DynamicWalkingCorridor::Result PlannerManager::updateAndPublishWalkingCorridor(
        const Eigen::Vector3d& current_pose,
        const std::vector<Eigen::Vector3d>& obs_pos,
        const std::vector<Eigen::Vector3d>& obs_vel,
        const std::vector<Eigen::Vector3d>& obs_size)
    {
        DynamicWalkingCorridor::Result empty_result;
        if (!dynamic_walking_corridor_)
            return empty_result;
        const auto cfg = dynamic_walking_corridor_->getConfig();
        if (!cfg.enable)
            return empty_result;

        const auto nominal_trajectory = buildWalkingCorridorNominalTrajectory(current_pose);
        auto result = nominal_trajectory.valid()
            ? dynamic_walking_corridor_->plan(nominal_trajectory, obs_pos, obs_vel, obs_size)
            : dynamic_walking_corridor_->plan(
                  current_pose.head(2), computeInteractionPathForward(current_pose),
                  obs_pos, obs_vel, obs_size);
        publishWalkingCorridor(result);
        return result;
    }

    TimedTrajectory PlannerManager::buildWalkingCorridorNominalTrajectory(
        const Eigen::Vector3d& current_pose) const
    {
        std::vector<Eigen::Vector3d> previous_mppi_path;
        previous_mppi_path.push_back(current_pose);

        const auto reference_path = buildWalkingCorridorReferencePath(current_pose);
        const auto cfg = dynamic_walking_corridor_->getConfig();
        return TimedTrajectoryBuilder::buildNominal(
            previous_mppi_path,
            reference_path,
            std::max(0.01, lfpc_delta_t_),
            std::max(0.1, cfg.robot_speed),
            std::max(0.5, cfg.length));
    }

    std::vector<Eigen::Vector2d> PlannerManager::buildWalkingCorridorReferencePath(
        const Eigen::Vector3d& current_pose) const
    {
        std::vector<Eigen::Vector2d> path;
        if (!dynamic_walking_corridor_)
            return path;

        const auto cfg = dynamic_walking_corridor_->getConfig();
        const double max_len = std::max(0.5, cfg.length);
        Eigen::Vector2d current = current_pose.head(2);
        path.push_back(current);

        const std::vector<Eigen::Vector2d>& ref = global_waypoints_;
        if (ref.size() >= 2)
        {
            double best_dist = std::numeric_limits<double>::infinity();
            size_t best_seg = 0;
            Eigen::Vector2d best_proj = ref.front();

            for (size_t i = 0; i + 1 < ref.size(); ++i)
            {
                const Eigen::Vector2d a = ref[i];
                const Eigen::Vector2d b = ref[i + 1];
                const Eigen::Vector2d ab = b - a;
                const double len_sq = ab.squaredNorm();
                if (len_sq < 1e-9)
                    continue;
                double u = (current - a).dot(ab) / len_sq;
                u = std::max(0.0, std::min(1.0, u));
                const Eigen::Vector2d proj = a + u * ab;
                const double dist = (current - proj).squaredNorm();
                if (dist < best_dist)
                {
                    best_dist = dist;
                    best_seg = i;
                    best_proj = proj;
                }
            }

            double accum = 0.0;
            Eigen::Vector2d prev = current;
            if ((best_proj - current).norm() > 0.05)
            {
                path.push_back(best_proj);
                accum += (best_proj - current).norm();
                prev = best_proj;
            }

            Eigen::Vector2d seg_end = ref[best_seg + 1];
            if ((seg_end - best_proj).norm() > 1e-6)
            {
                const Eigen::Vector2d seg = seg_end - best_proj;
                const double seg_len = seg.norm();
                if (accum + seg_len > max_len)
                {
                    path.push_back(best_proj + ((max_len - accum) / seg_len) * seg);
                    return path;
                }
                path.push_back(seg_end);
                accum += seg_len;
                prev = seg_end;
            }

            for (size_t i = best_seg + 1; i + 1 < ref.size() && accum < max_len; ++i)
            {
                const Eigen::Vector2d next = ref[i + 1];
                const Eigen::Vector2d seg = next - prev;
                const double seg_len = seg.norm();
                if (seg_len < 1e-6)
                    continue;
                if (accum + seg_len > max_len)
                {
                    path.push_back(prev + ((max_len - accum) / seg_len) * seg);
                    accum = max_len;
                    break;
                }
                path.push_back(next);
                accum += seg_len;
                prev = next;
            }

            if (path.size() >= 2)
                return path;
        }

        if (global_waypoints_.empty() || global_wp_idx_ + 1 >= global_waypoints_.size())
        {
            Eigen::Vector2d fallback(mpc_sim_goal_(0), mpc_sim_goal_(1));
            if ((fallback - current).norm() < 1e-3)
                fallback = end_pt_;
            if ((fallback - current).norm() > 1e-3)
                path.push_back(fallback);
            return path;
        }

        double accum = 0.0;
        Eigen::Vector2d prev = current;
        for (size_t i = global_wp_idx_ + 1; i < global_waypoints_.size() && accum < max_len; ++i)
        {
            const Eigen::Vector2d next = global_waypoints_[i];
            Eigen::Vector2d seg = next - prev;
            const double seg_len = seg.norm();
            if (seg_len < 1e-6)
                continue;

            if (accum + seg_len > max_len)
            {
                const double remain = max_len - accum;
                path.push_back(prev + (remain / seg_len) * seg);
                accum = max_len;
                break;
            }

            path.push_back(next);
            accum += seg_len;
            prev = next;
        }

        if (path.size() < 2 && (end_pt_ - current).norm() > 1e-3)
            path.push_back(end_pt_);
        return path;
    }

    void PlannerManager::publishWalkingCorridor(const DynamicWalkingCorridor::Result& result)
    {
        if (!mpc_walking_corridor_pub_)
            return;

        visualization_msgs::MarkerArray markers;
        visualization_msgs::Marker clear;
        clear.header.frame_id = "world";
        clear.header.stamp = ros::Time::now();
        clear.ns = "mpc_walking_corridors";
        clear.action = visualization_msgs::Marker::DELETEALL;
        clear.pose.orientation.w = 1.0;
        markers.markers.push_back(clear);

        if (!dynamic_walking_corridor_)
        {
            mpc_walking_corridor_pub_.publish(markers);
            return;
        }
        const auto dwc_cfg = dynamic_walking_corridor_->getConfig();
        for (size_t si = 0; si < result.timed_corridor.segments.size(); ++si)
        {
            const auto& segment = result.timed_corridor.segments[si];
            if (segment.polygon.size() < 3)
                continue;

            const bool rejected = !segment.feasible;
            visualization_msgs::Marker poly;
            poly.header = clear.header;
            poly.ns = rejected ? "mpc_walking_corridor_rejected_polygons"
                               : "mpc_walking_corridor_polygons";
            poly.id = (rejected ? 3000 : 2000) + static_cast<int>(si);
            poly.type = visualization_msgs::Marker::LINE_STRIP;
            poly.action = visualization_msgs::Marker::ADD;
            poly.pose.orientation.w = 1.0;
            poly.scale.x = rejected ? 0.025 : 0.035;
            poly.color.r = rejected ? 1.0 : 0.05;
            poly.color.g = rejected ? 0.08 : 0.95;
            poly.color.b = rejected ? 0.05 : 0.95;
            poly.color.a = rejected ? 0.45 : 0.85;
            poly.lifetime = ros::Duration(0.3);
            for (const auto& v : segment.polygon)
            {
                geometry_msgs::Point p;
                p.x = v.x();
                p.y = v.y();
                p.z = rejected ? 0.11 : 0.13;
                poly.points.push_back(p);
            }
            poly.points.push_back(poly.points.front());
            markers.markers.push_back(poly);

            for (size_t oi = 0; oi < segment.dynamic_obstacles.size(); ++oi)
            {
                const auto& obstacle = segment.dynamic_obstacles[oi];
                if (obstacle.vertices.size() < 3)
                    continue;

                visualization_msgs::Marker footprint;
                footprint.header = clear.header;
                footprint.ns = "mpc_walking_corridor_dynamic_footprints";
                footprint.id = 4000 + static_cast<int>(si * 100 + oi);
                footprint.type = visualization_msgs::Marker::LINE_STRIP;
                footprint.action = visualization_msgs::Marker::ADD;
                footprint.pose.orientation.w = 1.0;
                footprint.scale.x = 0.025;
                footprint.color.r = 1.0;
                footprint.color.g = 0.55;
                footprint.color.b = 0.05;
                footprint.color.a = 0.85;
                footprint.lifetime = ros::Duration(0.3);
                for (const auto& v : obstacle.vertices)
                {
                    geometry_msgs::Point p;
                    p.x = v.x();
                    p.y = v.y();
                    p.z = 0.17;
                    footprint.points.push_back(p);
                }
                footprint.points.push_back(footprint.points.front());
                markers.markers.push_back(footprint);
            }

            if (dwc_cfg.human_cane_footprint_enable)
            {
                const std::vector<Eigen::Vector2d> poses = {
                    0.5 * (segment.start + segment.end)
                };
                for (size_t pi = 0; pi < poses.size(); ++pi)
                {
                    const auto footprint_vertices =
                        buildHumanCaneFootprintWorld(
                            poses[pi], segment.forward, dwc_cfg);
                    if (footprint_vertices.size() < 3)
                        continue;

                    visualization_msgs::Marker footprint;
                    footprint.header = clear.header;
                    footprint.ns = "mpc_human_cane_footprint";
                    footprint.id = 5000 + static_cast<int>(si * 10 + pi);
                    footprint.type = visualization_msgs::Marker::LINE_STRIP;
                    footprint.action = visualization_msgs::Marker::ADD;
                    footprint.pose.orientation.w = 1.0;
                    footprint.scale.x = 0.016;
                    footprint.color.r = 0.95;
                    footprint.color.g = 0.15;
                    footprint.color.b = 1.0;
                    footprint.color.a = 0.55;
                    footprint.lifetime = ros::Duration(0.3);
                    for (const auto& v : footprint_vertices)
                    {
                        geometry_msgs::Point p;
                        p.x = v.x();
                        p.y = v.y();
                        p.z = 0.21;
                        footprint.points.push_back(p);
                    }
                    footprint.points.push_back(footprint.points.front());
                    markers.markers.push_back(footprint);

                    visualization_msgs::Marker direction;
                    direction.header = clear.header;
                    direction.ns = "mpc_human_cane_forward";
                    direction.id = 6000 + static_cast<int>(si * 10 + pi);
                    direction.type = visualization_msgs::Marker::LINE_STRIP;
                    direction.action = visualization_msgs::Marker::ADD;
                    direction.pose.orientation.w = 1.0;
                    direction.scale.x = 0.012;
                    direction.color.r = 1.0;
                    direction.color.g = 0.85;
                    direction.color.b = 0.05;
                    direction.color.a = 0.55;
                    direction.lifetime = ros::Duration(0.3);
                    geometry_msgs::Point a;
                    a.x = poses[pi].x();
                    a.y = poses[pi].y();
                    a.z = 0.23;
                    const Eigen::Vector2d tip =
                        poses[pi] + 0.65 * std::max(0.0, dwc_cfg.human_cane_cane_length) *
                        (segment.forward.norm() > 1e-6
                             ? segment.forward.normalized()
                             : Eigen::Vector2d::UnitX());
                    geometry_msgs::Point b;
                    b.x = tip.x();
                    b.y = tip.y();
                    b.z = 0.23;
                    direction.points.push_back(a);
                    direction.points.push_back(b);
                    markers.markers.push_back(direction);
                }
            }
        }

        mpc_walking_corridor_pub_.publish(markers);

        if (mpc_walking_corridor_debug_pub_)
        {
            auto sourceName = [](TimedTrajectorySource source) -> const char*
            {
                switch (source)
                {
                case TimedTrajectorySource::ASTAR_BOOTSTRAP:
                    return "astar_bootstrap";
                case TimedTrajectorySource::PREVIOUS_MPPI:
                    return "previous_mppi";
                default:
                    return "empty";
                }
            };

            std_msgs::String debug;
            std::ostringstream ss;
            size_t half_plane_count = 0;
            size_t polygon_count = 0;
            size_t feasible_segment_count = 0;
            size_t rejected_segment_count = 0;
            size_t dynamic_blocked_count = 0;
            size_t static_blocked_count = 0;
            size_t empty_polygon_count = 0;
            double polygon_area_sum = 0.0;
            double segment_length_sum = 0.0;
            size_t segment_length_count = 0;
            double overlap_ratio_sum = 0.0;
            size_t overlap_ratio_count = 0;
            const auto& segments = result.timed_corridor.segments;
            for (size_t i = 0; i < segments.size(); ++i)
            {
                const auto& segment = segments[i];
                if (segment.feasible)
                    feasible_segment_count++;
                else
                    rejected_segment_count++;
                if (segment.blocked_dynamic)
                    dynamic_blocked_count++;
                if (segment.blocked_static)
                    static_blocked_count++;
                if (segment.polygon.size() < 3)
                    empty_polygon_count++;

                half_plane_count += segment.half_planes.size();
                const double segment_length = (segment.end - segment.start).norm();
                if (segment_length > 1e-6)
                {
                    segment_length_sum += segment_length;
                    segment_length_count++;
                }
                if (i > 0)
                {
                    const auto& prev = segments[i - 1];
                    const double prev_length = (prev.end - prev.start).norm();
                    const double gap = (segment.start - prev.end).norm();
                    if (prev_length > 1e-6)
                    {
                        const double overlap_ratio =
                            std::max(0.0, std::min(1.0, 1.0 - gap / prev_length));
                        overlap_ratio_sum += overlap_ratio;
                        overlap_ratio_count++;
                    }
                }
                if (segment.polygon.size() >= 3)
                {
                    polygon_count++;
                    double area = 0.0;
                    for (size_t i = 0; i < segment.polygon.size(); ++i)
                    {
                        const auto& a = segment.polygon[i];
                        const auto& b = segment.polygon[(i + 1) % segment.polygon.size()];
                        area += a.x() * b.y() - a.y() * b.x();
                    }
                    polygon_area_sum += 0.5 * std::abs(area);
                }
            }
            ss << "source=" << sourceName(result.timed_corridor.source)
               << " segments=" << result.timed_corridor.segments.size()
               << " feasible=" << (result.has_feasible ? 1 : 0)
               << " feasible_segments=" << feasible_segment_count
               << " rejected_segments=" << rejected_segment_count
               << " dynamic_blocked=" << dynamic_blocked_count
               << " static_blocked=" << static_blocked_count
               << " empty_polygons=" << empty_polygon_count
               << " t_start=" << std::fixed << std::setprecision(3)
               << result.timed_corridor.tStart()
               << " t_end=" << result.timed_corridor.tEnd()
               << " candidates=" << result.candidates.size()
               << " half_planes=" << half_plane_count
               << " polygons=" << polygon_count
               << " poly_area_mean="
               << (polygon_count > 0
                       ? polygon_area_sum / static_cast<double>(polygon_count)
                       : 0.0)
               << " seg_len_mean="
               << (segment_length_count > 0
                       ? segment_length_sum / static_cast<double>(segment_length_count)
                       : 0.0)
               << " overlap_mean="
               << (overlap_ratio_count > 0
                       ? overlap_ratio_sum / static_cast<double>(overlap_ratio_count)
                       : 0.0);
            debug.data = ss.str();
            mpc_walking_corridor_debug_pub_.publish(debug);
        }
    }

    std::vector<ConvexCorridor::Polygon> PlannerManager::currentPedestrianPolygonsLocked(const ros::Time& epoch) const
    {
        std::vector<ConvexCorridor::Polygon> polygons;
        if(!pedestrians_enabled_)return polygons;
        const double age=(epoch-pedestrian_header_.stamp).toSec();
        for(size_t i=0;i<pedestrian_geometry_.size() && i<pedestrian_observations_.size();++i) {
            auto hull=pedestrian_geometry_[i].hull;
            for(auto& p:hull)p+=pedestrian_observations_[i].velocity*age;
            polygons.push_back(std::move(hull));
        }
        return polygons;
    }

    std::vector<ConvexCorridor::MovingPolygon> PlannerManager::movingPedestrianPolygonsLocked(const ros::Time& epoch) const
    {
        auto polygons=currentPedestrianPolygonsLocked(epoch);
        std::vector<ConvexCorridor::MovingPolygon> moving;
        for(size_t i=0;i<polygons.size();++i)
            moving.push_back({std::move(polygons[i]),pedestrian_observations_[i].velocity});
        return moving;
    }

    CollisionDetection::ObservationWindow PlannerManager::observationWindow(
        const Eigen::Vector2d& center, bool allow_unknown) const
    {
        return {Eigen::AlignedBox2d(center - sim_observation_half_extent_,
            center + sim_observation_half_extent_), allow_unknown};
    }

    bool PlannerManager::snapshotGlobalReference(Astar::GlobalReferenceQuery& query) const
    {
        const auto window = observationWindow(query.start, true);
        return astar_finder_->snapshotGlobalReference(query, sim_local_observation_ ? &window : nullptr);
    }

    ConvexCorridor::Result PlannerManager::updateAndPublishConvexCorridorLocked(
        const Eigen::Vector3d& current_pose, PedestrianFrameToken* used_frame,
        std::vector<Eigen::Vector2d>* pending_route, const ros::Time& schedule_epoch,
        ConvexCorridor::TimeLayers* timed, ConvexCorridor::Polygon* observed_reference,
        std::unique_ptr<GlobalRouteResult>* popped_candidate)
    {
        ConvexCorridor::Result result;
        if(timed)*timed=ConvexCorridor::TimeLayers();
        if(observed_reference)observed_reference->clear();
        // Caller holds the observation transaction mutex through MPPI/execution.
        if (used_frame) *used_frame = {pedestrian_generation_, pedestrians_enabled_,
                                      pedestrian_header_.stamp, pedestrian_receipt_};
#ifdef CANE_MANAGER_INTERLEAVING_TEST
        if (geometry_locked_test_hook_) geometry_locked_test_hook_();
#endif
        global_replan_reason_="NOT_NEEDED";global_replan_seconds_=0.;
        pedestrian_geometry_.clear();
        corridor_geometry_epoch_=ros::Time::now();
        if (pedestrians_enabled_ && !pedestrianDataValid(ros::Time::now())) {
            result.failure_reason = ConvexCorridor::FailureReason::DYNAMIC_DATA_INVALID;
            publishConvexCorridorLocked(result);
            return result;
        }
        if (!convex_corridor_)
        {
            result.failure_reason = ConvexCorridor::FailureReason::INVALID_INPUT;
            publishConvexCorridorLocked(result);
            return result;
        }

        if(!std::isfinite(corridor_planning_length_) || corridor_planning_length_<=0. || corridor_planning_length_>80.) {
            result.failure_reason=ConvexCorridor::FailureReason::INVALID_INPUT;
            publishConvexCorridorLocked(result);return result;
        }
        auto config=convex_corridor_->getConfig();
        if(mpc_controller_) {
            config.footprint=mpc_controller_->footprintConfig();
            if(mpc_point_corridor_enabled_)config.footprint.enabled=false;
        }
        config.root_yaw=current_pose.z();convex_corridor_->setConfig(config);
        auto reference_path=ConvexCorridor::referencePath(global_waypoints_,global_wp_idx_,current_pose.head<2>(),corridor_planning_length_);
        if (reference_path.size() < 2 || !collision_)
        {
            result.failure_reason = ConvexCorridor::FailureReason::INVALID_INPUT;
            publishConvexCorridorLocked(result);
            return result;
        }

        ConvexCorridor::Grid grid;
        Eigen::Vector2d lo = reference_path.front(), hi = lo;
        for (const auto& p : reference_path) { lo = lo.cwiseMin(p); hi = hi.cwiseMax(p); }
        const double radius = convex_corridor_->getConfig().local_radius;
        const auto observation = observationWindow(current_pose.head<2>());
        const auto* window = sim_local_observation_ ? &observation : nullptr;
        const auto padding = Eigen::Vector2d::Constant(radius).eval();
        const Eigen::Vector2d grid_lo = window ? window->bounds.min() : (lo-padding).eval();
        const Eigen::Vector2d grid_hi = window ? window->bounds.max() : (hi+padding).eval();
        Eigen::Vector2i size;
        std::string reason;
        if (!collision_->getStaticCorridorGrid(grid_lo, grid_hi, grid.origin, grid.resolution,
                size, grid.blocked, reason, &corridor_map_revision_, window)) {
            result.failure_reason = ConvexCorridor::FailureReason::UNSUPPORTED_BACKEND;
            result.failure_position = reference_path.front();
            result.failure_position_valid = true;
            ROS_WARN_THROTTLE(1.0, "[StaticCorridor] grid unavailable: %s", reason.c_str());
        } else {
            grid.width = size.x(); grid.height = size.y();
            if (pedestrians_enabled_) for (size_t i=0;i<pedestrian_observations_.size();++i) {
                std::vector<PedestrianPolygon::Observation> neighbors;
                for(size_t j=0;j<pedestrian_observations_.size();++j)if(j!=i)neighbors.push_back(pedestrian_observations_[j]);
                const auto geometry=PedestrianPolygon::build(pedestrian_observations_[i],current_pose,grid,pedestrian_config_,neighbors);
                if (!geometry.valid) {
                    pedestrian_data_reason_=geometry.reason;
                    pedestrian_geometry_.clear();
                    result.failure_reason=ConvexCorridor::FailureReason::DYNAMIC_DATA_INVALID;
                    publishConvexCorridorLocked(result); return result;
                }
                pedestrian_geometry_.push_back(geometry);
            }
            if(pending_route && astar_finder_) {
                if(!std::isfinite(global_replan_period_) || global_replan_period_<.1 || global_replan_period_>5.) {
                    result.failure_reason=ConvexCorridor::FailureReason::INVALID_INPUT;
                    publishConvexCorridorLocked(result);return result;
                }
                if(refreshGlobalRouteLocked(current_pose,*pending_route,schedule_epoch,true,popped_candidate)) {
                    reference_path=ConvexCorridor::referencePath(*pending_route,0,current_pose.head<2>(),corridor_planning_length_);
                    if (!window) {
                        lo=reference_path.front();hi=lo;
                        for(const auto& p:reference_path){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
                        if(!collision_->getStaticCorridorGrid(lo-padding,hi+padding,grid.origin,grid.resolution,
                                size,grid.blocked,reason,&corridor_map_revision_)) {
                            global_replan_reason_="REBUILD_FAILED";
                            result.failure_reason=ConvexCorridor::FailureReason::UNSUPPORTED_BACKEND;
                            publishConvexCorridorLocked(result);return result;
                        }
                        grid.width=size.x();grid.height=size.y();
                    }
                }
            }
            if (window) {
                clipReferenceToObservedGrid(reference_path, grid, config.clearance);
                if (reference_path.size() < 2) {
                    result.failure_reason = ConvexCorridor::FailureReason::NO_PROGRESS;
                    publishConvexCorridorLocked(result);
                    return result;
                }
                if (observed_reference) *observed_reference = reference_path;
            }
            const auto firi_started=std::chrono::steady_clock::now();
            corridor_geometry_epoch_=ros::Time::now();
            if(timed) {
                ConvexCorridor builder;
                config.max_seconds=std::min(.1,config.max_seconds);
                builder.setConfig(config);
                *timed=builder.buildTimeLayers(reference_path,grid,movingPedestrianPolygonsLocked(corridor_geometry_epoch_),
                    timed_corridor_max_segments_,timed_corridor_max_segment_length_,mpc_controller_->horizonSteps(),
                    lfpc_model_->stepDuration());
                result=timed->spatialUnion();
            } else {
                const auto polygons=currentPedestrianPolygonsLocked(corridor_geometry_epoch_);
                result = pending_route && !pending_route->empty() ?
                    convex_corridor_->buildStatic(reference_path,grid,polygons) :
                    convex_corridor_->buildPrefix(reference_path,grid,polygons);
            }
            if(collision_->getStaticMapRevision()!=corridor_map_revision_) {
                result=ConvexCorridor::Result();
                result.failure_reason=ConvexCorridor::FailureReason::MAP_CHANGED;
                if(timed)*timed=ConvexCorridor::TimeLayers();
            }
            transaction_diag_[13]=std::chrono::duration<double>(std::chrono::steady_clock::now()-firi_started).count();
            if(pending_route && !pending_route->empty())transaction_diag_[15]=transaction_diag_[13];
            // Recheck after cooperative numerical work; never execute a stale frame.
            if (pedestrians_enabled_ && !pedestrianDataValid(ros::Time::now())) {
                result=ConvexCorridor::Result();
                result.failure_reason=ConvexCorridor::FailureReason::DYNAMIC_DATA_INVALID;
                pedestrian_geometry_.clear();
                if(timed)*timed=ConvexCorridor::TimeLayers();
            }
            certifyCorridorRoot(result,current_pose.head<2>(),
                HumanCaneFootprint::relative(config.footprint,current_pose.z()),timed != nullptr);
            static const bool switch_diag = (std::getenv("CANE_ASTAR_SWITCH_DIAG") != nullptr &&
                                             std::string(std::getenv("CANE_ASTAR_SWITCH_DIAG")) == "1");
            if (switch_diag && pending_route && !pending_route->empty() && astar_finder_ && global_waypoints_.size() >= 2) {
                astar_switch_diag_ = AstarSwitchDiag();
                astar_switch_diag_.active = true;
                astar_switch_diag_.seq = ++astar_switch_diag_seq_;
                astar_switch_diag_.stamp_s = corridor_geometry_epoch_.toSec();
                astar_switch_diag_.pos = current_pose.head<2>();
                astar_switch_diag_.yaw_deg = current_pose.z() * 180.0 / M_PI;

                // Build old_full from current actual position to goal along retained global_waypoints_.
                size_t old_near = std::min(global_wp_idx_, global_waypoints_.size() - 2);
                double best_d2 = std::numeric_limits<double>::infinity();
                for (size_t i = old_near; i + 1 < global_waypoints_.size(); ++i) {
                    const auto e = (global_waypoints_[i + 1] - global_waypoints_[i]).eval();
                    if (e.squaredNorm() < 1e-18) continue;
                    const double t = std::max(0., std::min(1., (current_pose.head<2>() - global_waypoints_[i]).dot(e) / e.squaredNorm()));
                    const double d2 = (current_pose.head<2>() - global_waypoints_[i] - t * e).squaredNorm();
                    if (d2 <= best_d2) { best_d2 = d2; old_near = i; }
                }
                const auto old_full = ConvexCorridor::referencePath(global_waypoints_, old_near, current_pose.head<2>(), 0.);

                // Evaluate both old_full and *pending_route on the SAME current snapshot & SANDO heatmap.
                Astar::GlobalReferenceQuery dq;
                dq.start = current_pose.head<2>();
                dq.goal = end_pt_;
                if (snapshotGlobalReference(dq)) {
                    populateGlobalReferenceForecastLocked(dq, corridor_geometry_epoch_);
                    Astar::evaluatePolylinesOnSnapshot(dq, old_full, *pending_route,
                                                       astar_switch_diag_.old_eval, astar_switch_diag_.new_eval);
                }

                // Also test read-only whether FIRI timed corridor on old_full is still feasible now.
                auto old_ref = ConvexCorridor::referencePath(global_waypoints_, old_near, current_pose.head<2>(), corridor_planning_length_);
                if (window && old_ref.size() >= 2) clipReferenceToObservedGrid(old_ref, grid, config.clearance);
                if (old_ref.size() >= 2 && timed && mpc_controller_ && lfpc_model_) {
                    ConvexCorridor old_builder;
                    auto old_cfg = config;
                    old_cfg.max_seconds = std::min(.1, old_cfg.max_seconds);
                    old_builder.setConfig(old_cfg);
                    const auto old_tl = old_builder.buildTimeLayers(old_ref, grid,
                        movingPedestrianPolygonsLocked(corridor_geometry_epoch_),
                        timed_corridor_max_segments_, timed_corridor_max_segment_length_,
                        mpc_controller_->horizonSteps(), lfpc_model_->stepDuration());
                    auto old_res = old_tl.spatialUnion();
                    certifyCorridorRoot(old_res, current_pose.head<2>(),
                        HumanCaneFootprint::relative(old_cfg.footprint, current_pose.z()), true);
                    astar_switch_diag_.old_corr_feasible = old_res.feasible;
                    astar_switch_diag_.old_corr_reason = old_res.feasible ? "OK" :
                        ConvexCorridor::failureReasonName(old_res.failure_reason);
                } else {
                    astar_switch_diag_.old_corr_feasible = false;
                    astar_switch_diag_.old_corr_reason = "OLD_REF_EMPTY";
                }

                auto wrap_deg = [](double rad) {
                    return std::atan2(std::sin(rad), std::cos(rad)) * 180.0 / M_PI;
                };
                auto look_yaw = [&](const std::vector<Eigen::Vector2d>& path, double dist, double& out_yaw) {
                    const auto sub = ConvexCorridor::referencePath(path, 0, current_pose.head<2>(), dist);
                    if (sub.size() < 2) return false;
                    const Eigen::Vector2d d = sub.back() - current_pose.head<2>();
                    if (d.norm() < 1e-6) return false;
                    out_yaw = std::atan2(d.y(), d.x());
                    return true;
                };
                const double yaw_rad = current_pose.z();
                double oy08 = yaw_rad, ny08 = yaw_rad, oy12 = yaw_rad, ny12 = yaw_rad;
                if (look_yaw(old_full, 0.8, oy08) && look_yaw(*pending_route, 0.8, ny08)) {
                    astar_switch_diag_.ang_old_new_08 = std::abs(wrap_deg(ny08 - oy08));
                    astar_switch_diag_.ang_old_yaw_08 = wrap_deg(oy08 - yaw_rad);
                    astar_switch_diag_.ang_new_yaw_08 = wrap_deg(ny08 - yaw_rad);
                }
                if (look_yaw(old_full, lookahead_dist_, oy12) && look_yaw(*pending_route, lookahead_dist_, ny12)) {
                    astar_switch_diag_.ang_old_new_12 = std::abs(wrap_deg(ny12 - oy12));
                    astar_switch_diag_.ang_old_yaw_12 = wrap_deg(oy12 - yaw_rad);
                    astar_switch_diag_.ang_new_yaw_12 = wrap_deg(ny12 - yaw_rad);
                }
            }
            if(!timed && result.feasible && !result.complete)
                ROS_INFO_THROTTLE(1.,"[Corridor] certified prefix length=%.2f m, suffix_reason=%s",
                    result.covered_length,ConvexCorridor::failureReasonName(result.truncation_reason));
            std::string snapshot_file, snapshot_error;
            if (!timed && !result.has_dynamic_input && result.failure_reason!=ConvexCorridor::FailureReason::DYNAMIC_DATA_INVALID) {
                const auto capture = corridor_failure_capture_.saveOnce(corridor_failure_directory_,
                    grid, reference_path, convex_corridor_->getConfig(), result, snapshot_file, snapshot_error);
                if (capture == CorridorFailureCapture::Status::SAVED)
                    ROS_WARN("[StaticCorridor] saved first failure snapshot: %s", snapshot_file.c_str());
                else if (capture == CorridorFailureCapture::Status::IO_ERROR)
                    ROS_ERROR("[StaticCorridor] first failure snapshot failed (no retry until new goal): %s", snapshot_error.c_str());
            } else if (!timed && !result.feasible) {
                ROS_WARN_THROTTLE(1., "[Corridor] snapshot=DYNAMIC_INPUT_NOT_CAPTURED; static replay would be incomplete");
            }
        }
        publishConvexCorridorLocked(result);
        return result;
    }

    bool PlannerManager::refreshGlobalRouteLocked(const Eigen::Vector3d& pose,
        std::vector<Eigen::Vector2d>& pending_route,const ros::Time& schedule_epoch,bool accept_result,
        std::unique_ptr<GlobalRouteResult>* popped_candidate)
    {
        if(popped_candidate)popped_candidate->reset();
        if(!astar_finder_ || !std::isfinite(global_replan_period_) || global_replan_period_<.1 || global_replan_period_>5.)return false;
        const auto now=ros::Time::now();
        bool ready=false;
        if(global_route_job_.valid() && global_route_job_.wait_for(std::chrono::seconds(0))==std::future_status::ready)
            global_route_ready_.reset(new GlobalRouteResult(global_route_job_.get()));
        if(accept_result && global_route_ready_) {
                auto result=std::move(*global_route_ready_);global_route_ready_.reset();
                const auto& candidate=result.search;
                transaction_diag_[14]=global_replan_seconds_=candidate.seconds;
                global_replan_heatmap_seconds_=candidate.profile.heatmap_seconds;
                transaction_diag_[22]=candidate.profile.hard_seconds;
                transaction_diag_[23]=candidate.profile.soft_seconds;
                transaction_diag_[24]=candidate.profile.grid_seconds;
                transaction_diag_[25]=candidate.profile.hard_calls;
                transaction_diag_[26]=candidate.profile.soft_calls;
                transaction_diag_[27]=candidate.profile.grid_calls;
                transaction_diag_[28]=candidate.profile.expanded;
#ifdef CANE_MANAGER_INTERLEAVING_TEST
                if(after_global_search_test_hook_)after_global_search_test_hook_();
#endif
                const auto accepted=ros::Time::now();
                const double source_age=(accepted-result.stamp).toSec(),receipt_age=(accepted-result.receipt).toSec();
                if(result.revision!=global_route_revision_ || result.dynamic!=pedestrians_enabled_)
                    global_replan_reason_="SUPERSEDED";
                else if(accepted<result.requested || (result.dynamic &&
                    (source_age<0. || receipt_age<0. || source_age>pedestrian_max_age_ || receipt_age>pedestrian_max_age_)))
                    global_replan_reason_="EXPIRED";
                else if(candidate.status!=Astar::RecoveryStatus::FOUND)
                    global_replan_reason_=candidate.status==Astar::RecoveryStatus::TIMEOUT?"TIMEOUT":"NO_PATH";
                else {
                    // Full global result, reattached at the current actual pose.
                    // The fresh FIRI/MPPI transaction certifies this connector.
                    size_t nearest=0;double distance=std::numeric_limits<double>::infinity();
                    for(size_t i=0;i+1<candidate.path.size();++i) {
                        const auto edge=(candidate.path[i+1]-candidate.path[i]).eval();
                        if(edge.squaredNorm()<1e-18)continue;
                        const double t=std::max(0.,std::min(1.,(pose.head<2>()-candidate.path[i]).dot(edge)/edge.squaredNorm()));
                        const double d=(pose.head<2>()-candidate.path[i]-t*edge).squaredNorm();
                        if(d<=distance){distance=d;nearest=i;}
                    }
                    pending_route=ConvexCorridor::referencePath(candidate.path,nearest,pose.head<2>(),0.);
                    ready=pending_route.size()>=2;
                    global_replan_reason_=ready?"READY":"NO_PATH";
                }
                if(result.heatmap && global_replan_reason_!="SUPERSEDED" && global_replan_reason_!="EXPIRED")
                    sando_heatmap_pub_.publish(result.heatmap);
                result.heatmap.reset();
                if(ready && popped_candidate)
                    popped_candidate->reset(new GlobalRouteResult(std::move(result)));
        } else if(global_route_job_.valid())global_replan_reason_="SEARCHING";
        const auto epoch=schedule_epoch.isZero()?now:schedule_epoch;
        if(last_global_replan_.isZero() || epoch<last_global_replan_ || next_global_replan_.isZero())
            next_global_replan_=epoch;
        if(epoch<next_global_replan_)return ready;
        next_global_replan_=nextPeriodicDeadline(next_global_replan_,epoch,global_replan_period_);
        if(global_route_job_.valid())return ready; // one running job, no queue or blocking replacement
        last_global_replan_=epoch;
        double budget=.2;
        if(pedestrians_enabled_) {
            const double remaining=pedestrian_max_age_-std::max((now-pedestrian_header_.stamp).toSec(),(now-pedestrian_receipt_).toSec());
            if(!std::isfinite(remaining) || remaining<=0.){if(!ready)global_replan_reason_="EXPIRED";return ready;}
            budget=std::min(budget,remaining*.5);
        }
        const auto began=std::chrono::steady_clock::now();
        const auto deadline=began+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(budget));
        Astar::GlobalReferenceQuery query;
        query.start=pose.head<2>();query.goal=end_pt_;
        if(!snapshotGlobalReference(query)) {
            if(!ready)global_replan_reason_="NO_PATH";
            return ready;
        }
        populateGlobalReferenceForecastLocked(query,now);
        GlobalRouteResult metadata;metadata.revision=global_route_revision_;metadata.dynamic=pedestrians_enabled_;
        metadata.stamp=pedestrian_header_.stamp;metadata.receipt=pedestrian_receipt_;metadata.requested=now;
#ifdef CANE_MANAGER_INTERLEAVING_TEST
        const auto worker_hook=global_worker_test_hook_;
#else
        const std::function<void()> worker_hook;
#endif
        ++global_replan_attempts_;
        global_route_job_=std::async(std::launch::async,
            [query=std::move(query),metadata,deadline,worker_hook]() mutable {
                if(worker_hook)worker_hook();
                metadata.search=Astar::evaluateGlobalReference(query,deadline);
                metadata.heatmap=makeSandoHeatmapMarker(query,std::move(metadata.search.heatmap),metadata.requested);
                return metadata;
            });
        if(!ready && global_replan_reason_=="NOT_NEEDED")global_replan_reason_="SEARCHING";
        return ready;
    }

    void PlannerManager::populateGlobalReferenceForecastLocked(Astar::GlobalReferenceQuery& query,
                                                               const ros::Time& epoch)
    {
        query.sando_heatmap=astar_sando_heatmap_;
        query.sando_pedestrian_heat_weight=astar_sando_pedestrian_heat_weight_;
        query.sando_time_attenuation_enable=astar_sando_time_attenuation_enable_;
        query.sando_time_attenuation_v_ref=astar_sando_time_attenuation_v_ref_;
        query.sando_time_attenuation_sigma_t=astar_sando_time_attenuation_sigma_t_;
        query.capture_heatmap=sando_heatmap_pub_ && sando_heatmap_pub_.getNumSubscribers()>0;
        if(!query.sando_heatmap)query.obstacles=currentPedestrianPolygonsLocked(epoch);
        if(!lfpc_model_ || !mpc_controller_)return;
        const double step_time=lfpc_model_->stepDuration();
        const int steps=mpc_controller_->horizonSteps();
        if(!(step_time>0.) || steps<=0 || steps>32)return;
        query.prediction_horizon=steps*step_time;
        if(query.sando_heatmap) {
            if(!pedestrians_enabled_ || !pedestrianDataValid(epoch))return;
            const double age=(epoch-pedestrian_header_.stamp).toSec();
            for(const auto& observation:pedestrian_observations_) {
                const Eigen::Vector2d center=observation.position+age*observation.velocity;
                const Eigen::Vector2d lo=center-.5*observation.full_size;
                const Eigen::Vector2d hi=center+.5*observation.full_size;
                query.obstacles.push_back({lo,{hi.x(),lo.y()},hi,{lo.x(),hi.y()}});
                query.obstacle_velocities.push_back(observation.velocity);
            }
        } else if(astar_pedestrian_weight_>0. && !query.obstacles.empty() &&
                  std::isfinite(mpc_nominal_al_) && mpc_nominal_al_>0.) {
            query.pedestrian_weight=astar_pedestrian_weight_;
            query.reference_speed=mpc_nominal_al_/step_time;
            for(size_t i=0;i<query.obstacles.size();++i)
                query.obstacle_velocities.push_back(pedestrian_observations_[i].velocity);
        }
    }

    void PlannerManager::publishHumanCaneLocked(const Eigen::Vector3d& pose,bool show_plan)
    {
        if(!human_cane_pub_ || !mpc_controller_)return;
        visualization_msgs::MarkerArray markers;visualization_msgs::Marker marker;
        marker.header.frame_id="world";marker.header.stamp=ros::Time::now();
        marker.action=visualization_msgs::Marker::DELETEALL;markers.markers.push_back(marker);
        auto draw=[&](const Eigen::Vector2d& p,double yaw,int id) {
            const auto polygon=mpc_controller_->robotFootprintAt(p,yaw);
            if(polygon.empty())return;
            marker.ns=id==0?"human_cane_current":"human_cane_predicted";marker.id=id;
            marker.action=visualization_msgs::Marker::ADD;marker.type=visualization_msgs::Marker::LINE_STRIP;
            marker.pose.orientation.w=1.;marker.scale.x=id==0?.045:.018;
            marker.color.r=id==0?1.:.1;marker.color.g=1.;marker.color.b=id==0?0.:1.;marker.color.a=id==0?1.:.45;
            marker.lifetime=ros::Duration(.3);marker.points.clear();
            for(size_t j=0;j<=polygon.size();++j) {
                const auto& v=polygon[j%polygon.size()];geometry_msgs::Point q;q.x=v.x();q.y=v.y();q.z=.28;marker.points.push_back(q);
            }
            markers.markers.push_back(marker);
        };
        if(pose.allFinite())draw(pose.head<2>(),pose.z(),0);
        if(show_plan) {
            const auto path=mpc_controller_->getBestPath();const auto& yaws=mpc_controller_->getBestYaws();
            const size_t common=std::min(path.size(),yaws.size()),count=std::min<size_t>(8,common);
            for(size_t j=0;j<count;++j) {const size_t i=count>1?j*(common-1)/(count-1):0;draw(path[i].head<2>(),yaws[i],j+1);}
        }
        human_cane_pub_.publish(markers);
    }

    void PlannerManager::publishCorridorPreviewLocked(const CorridorPreview* preview)
    {
        if(!corridor_preview_pub_)return;
        visualization_msgs::MarkerArray markers;visualization_msgs::Marker marker;
        const ros::Time now=ros::Time::now();marker.header.frame_id="world";marker.header.stamp=now;
        marker.action=visualization_msgs::Marker::DELETEALL;markers.markers.push_back(marker);
        if(preview) {
            const double age=(now-preview->stamp).toSec(),receipt_age=(now-preview->receipt).toSec();
            const double remaining=preview->dynamic?pedestrian_max_age_-std::max(age,receipt_age):.6;
            if(age<0. || receipt_age<0. || remaining<=0.) {corridor_preview_pub_.publish(markers);return;}
            if(timed_corridor_preview_ || mpc_timed_corridor_enabled_) {
                if(!preview->timed.layers.empty() && (!preview->dynamic || pedestrianDataValid(now))) {
                    marker.header.stamp=preview->epoch;
                    marker.action=visualization_msgs::Marker::ADD;
                    marker.pose.orientation.w=1.;
                    marker.lifetime=ros::Duration(std::min(.6,remaining));
                    marker.scale.x=.025;
                    const auto& timed=preview->timed;
                    constexpr std::array<std::array<float,3>,5> layer_colors{{
                        {{.31f,.84f,.94f}}, {{.38f,.89f,.64f}}, {{.49f,.58f,1.f}},
                        {{.73f,.55f,1.f}}, {{1.f,.47f,.71f}}
                    }};
                    size_t valid=0,complete_layers=0,blocked=0,budget=0;
                    double z=.24;
                    double total_ref_len=0.;
                    for(size_t k=0;k+1<timed.reference.size();++k)
                        total_ref_len+=(timed.reference[k+1]-timed.reference[k]).norm();
                    auto slice_polyline=[&](double s_lo,double s_hi) {
                        ConvexCorridor::Polygon poly;
                        if(timed.reference.size()<2 || s_hi<=s_lo+1e-9)return poly;
                        double acc=0.;
                        for(size_t k=0;k+1<timed.reference.size();++k) {
                            const auto a=timed.reference[k],b=timed.reference[k+1];
                            const double len=(b-a).norm();
                            if(len<=1e-12)continue;
                            const double e0=acc,e1=acc+len;
                            acc=e1;
                            if(e1<s_lo || e0>s_hi)continue;
                            const double t0=std::max(0.,(s_lo-e0)/len);
                            const double t1=std::min(1.,(s_hi-e0)/len);
                            const auto p0=(a+t0*(b-a)).eval(),p1=(a+t1*(b-a)).eval();
                            if(poly.empty() || (p0-poly.back()).norm()>1e-9)poly.push_back(p0);
                            if((p1-poly.back()).norm()>1e-9)poly.push_back(p1);
                        }
                        return poly;
                    };
                    for(size_t i=0;i<timed.layers.size();++i,z+=.19) {
                        const auto& layer=timed.layers[i];
                        const auto& color=layer_colors[i % layer_colors.size()];
                        const std::string layer_name="timed_layer_"+std::to_string(i+1);
                        auto line=[&](const ConvexCorridor::Polygon& polygon,int id,bool close,
                                      double r,double g,double b) {
                            marker.ns=layer_name;marker.id=id;
                            marker.type=visualization_msgs::Marker::LINE_STRIP;
                            marker.pose.position=geometry_msgs::Point();
                            marker.color.r=r;marker.color.g=g;marker.color.b=b;marker.color.a=.85;
                            marker.points.clear();
                            for(const auto& vertex:polygon) {
                                geometry_msgs::Point point;point.x=vertex.x();point.y=vertex.y();point.z=z;
                                marker.points.push_back(point);
                            }
                            if(close && !marker.points.empty())marker.points.push_back(marker.points.front());
                            markers.markers.push_back(marker);
                        };
                        for(size_t j=0;j<layer.regions.size();++j) {
                            line(layer.regions[j].vertices,static_cast<int>(j),true,color[0],color[1],color[2]);
                        }
                        if(layer.covered_length>1e-6) {
                            const auto covered_poly=slice_polyline(0.,layer.covered_length);
                            if(covered_poly.size()>=2)line(covered_poly,80,false,.8,.94,1.);
                        }
                        if(!layer.complete) {
                            const bool expired=layer.failure_reason==ConvexCorridor::FailureReason::BUDGET;
                            const auto tail_poly=slice_polyline(layer.covered_length,total_ref_len);
                            if(tail_poly.size()>=2)line(tail_poly,81,false,1.,expired?.75:.12,.08);
                            budget+=expired;
                            blocked+=layer.failure_reason==ConvexCorridor::FailureReason::DYNAMIC_REFERENCE_BLOCKED;
                        } else {
                            ++complete_layers;
                        }
                        valid+=layer.regions.size();
                        for(size_t j=0;j<layer.swept_obstacles.size();++j)
                            line(layer.swept_obstacles[j],100+static_cast<int>(j),true,1.,.55,.08);
                        marker.ns=layer_name;marker.id=200;marker.points.clear();
                        marker.type=visualization_msgs::Marker::TEXT_VIEW_FACING;marker.scale.z=.14;
                        if(!timed.reference.empty()) {
                            marker.pose.position.x=timed.reference.front().x();
                            marker.pose.position.y=timed.reference.front().y();
                        }
                        marker.pose.position.z=z+.08;
                        marker.color.r=color[0];marker.color.g=color[1];marker.color.b=color[2];marker.color.a=1.;
                        std::ostringstream label;
                        label<<std::fixed<<std::setprecision(2)<<'+'<<layer.start<<" to +"<<layer.end<<" s  "
                             <<layer.regions.size()<<" reg ("
                             <<(layer.complete?"OK":ConvexCorridor::failureReasonName(layer.failure_reason))<<')';
                        marker.text=label.str();markers.markers.push_back(marker);
                    }
                    ROS_INFO_THROTTLE(1.,"[TimedCorridorPreview] layers=%zu complete=%zu regions=%zu blocked=%zu budget=%zu %.1f ms",
                        timed.layers.size(),complete_layers,valid,blocked,budget,1000.*timed.elapsed_seconds);
                }
                corridor_preview_pub_.publish(markers);
                return;
            }
            if(preview->dynamic) {
                if(!pedestrians_enabled_ || !pedestrianDataValid(now) ||
                   pedestrian_geometry_.size()!=pedestrian_observations_.size()) {corridor_preview_pub_.publish(markers);return;}
                const auto polygons=currentPedestrianPolygonsLocked(now);
                if(preview->result.has_dynamic_input!=!polygons.empty()) {corridor_preview_pub_.publish(markers);return;}
                // A completed async preview is still only a snapshot. Never draw
                // it as free space if a newer/current pedestrian has entered it.
                for(const auto& region:preview->result.segments)for(const auto& polygon:polygons) {
                    bool separated=false;
                    for(const auto& h:region.halfspaces) {
                        double gap=std::numeric_limits<double>::infinity();
                        for(const auto& p:polygon)gap=std::min(gap,h.normal.dot(p)-h.offset);
                        separated=separated || gap>=convex_corridor_->getConfig().clearance-1e-7;
                    }
                    if(!separated) {corridor_preview_pub_.publish(markers);return;}
                }
            }
            marker.action=visualization_msgs::Marker::ADD;marker.pose.orientation.w=1.;
            marker.lifetime=ros::Duration(std::min(.6,remaining));marker.scale.x=.012;
            marker.color.r=.65;marker.color.g=.8;marker.color.b=1.;marker.color.a=.45;
            marker.ns="corridor_preview";marker.type=visualization_msgs::Marker::LINE_STRIP;
            for(size_t i=0;i<preview->result.segments.size();++i) {
                marker.id=i;marker.points.clear();const auto& polygon=preview->result.segments[i].vertices;
                for(size_t j=0;j<=polygon.size();++j) {
                    const auto& p=polygon[j%polygon.size()];geometry_msgs::Point q;q.x=p.x();q.y=p.y();q.z=.09;marker.points.push_back(q);
                }
                markers.markers.push_back(marker);
            }
            marker.points.clear();marker.ns="corridor_preview_status";marker.id=0;
            marker.type=visualization_msgs::Marker::TEXT_VIEW_FACING;marker.scale.z=.18;
            const auto& result=preview->result;
            Eigen::Vector2d position=result.failure_position_valid?result.failure_position:
                result.segments.empty()?Eigen::Vector2d::Zero():result.segments.front().center;
            marker.pose.position.x=position.x();marker.pose.position.y=position.y();marker.pose.position.z=.75;
            if(!result.feasible){marker.color.r=1.;marker.color.g=.15;marker.color.b=.05;}
            marker.color.a=.9;
            marker.text=result.feasible?(result.has_dynamic_input?"Preview only (current frame)":"Preview only (static space)"):
                "Preview blocked: "+std::string(ConvexCorridor::failureReasonName(result.failure_reason));
            if(preview->dynamic)marker.text+=" (observation age "+std::to_string(age)+" s)";
            markers.markers.push_back(marker);
        }
        corridor_preview_pub_.publish(markers);
    }

    void PlannerManager::updateCorridorPreviewLocked(const Eigen::Vector3d& pose,bool active_valid,
        const ros::Time& schedule_epoch)
    {
        if(!active_valid || (!corridor_preview_enabled_ && !timed_corridor_preview_ && !mpc_timed_corridor_enabled_)) {
            ++corridor_preview_revision_;publishCorridorPreviewLocked(nullptr);
            if(corridor_preview_job_.valid() && corridor_preview_job_.wait_for(std::chrono::seconds(0))==std::future_status::ready)
                corridor_preview_job_.get();
            return;
        }
        if(mpc_timed_corridor_enabled_)return; // Published from the actual planning snapshot.
        if(corridor_preview_job_.valid()) {
            if(corridor_preview_job_.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return;
            const auto result=corridor_preview_job_.get();
            if(result.revision==corridor_preview_revision_)publishCorridorPreviewLocked(&result);
        }
        // Both schedulers decide eligibility at the same transaction epoch.
        // MPPI may cross a deadline after the global decision for this cycle.
        const ros::Time now=schedule_epoch.isZero()?ros::Time::now():schedule_epoch;
        if(!std::isfinite(corridor_preview_period_) || corridor_preview_period_<.1 || corridor_preview_period_>5. ||
           !std::isfinite(corridor_preview_length_) || corridor_preview_length_<0. || corridor_preview_length_>80. ||
           !convex_corridor_ || !collision_) {publishCorridorPreviewLocked(nullptr);return;}
        if(corridor_preview_started_.isZero() || now<corridor_preview_started_ || corridor_preview_next_.isZero()) {
            // Match the global schedule's phase, rather than anchoring to the
            // variable completion time of A*/MPPI in the first preview cycle.
            corridor_preview_next_=!last_global_replan_.isZero() && now>=last_global_replan_?
                last_global_replan_:now;
        }
        if(now<corridor_preview_next_)return;
        corridor_preview_started_=now;
        corridor_preview_next_=nextPeriodicDeadline(corridor_preview_next_,now,corridor_preview_period_);
        const int prediction_steps=timed_corridor_preview_ && mpc_controller_?mpc_controller_->horizonSteps():0;
        const double step_time=timed_corridor_preview_ && lfpc_model_?lfpc_model_->stepDuration():0.;
        const double path_length=timed_corridor_preview_?
            timed_corridor_max_segments_*timed_corridor_max_segment_length_:corridor_preview_length_;
        if(timed_corridor_preview_ && (timed_corridor_max_segments_<1 || timed_corridor_max_segments_>16 ||
            !std::isfinite(path_length) || timed_corridor_max_segment_length_<.001 || path_length>80. ||
            prediction_steps<1 || prediction_steps>32 || step_time<=0.)) {
            ROS_WARN_THROTTLE(1.,"[TimedCorridorPreview] Invalid segment limit or MPPI timing.");
            publishCorridorPreviewLocked(nullptr);return;
        }
        auto path=ConvexCorridor::referencePath(global_waypoints_,global_wp_idx_,pose.head<2>(),
                                                timed_corridor_preview_?0.:path_length);
        if(path.size()<2){publishCorridorPreviewLocked(nullptr);return;}
        auto config=convex_corridor_->getConfig();
        if(mpc_controller_) {
            config.footprint=mpc_controller_->footprintConfig();
            if(mpc_point_corridor_enabled_)config.footprint.enabled=false;
        }
        config.root_yaw=pose.z();config.max_seconds=std::min(.1,config.max_seconds);
        Eigen::Vector2d lo=path.front(),hi=lo;
        if(timed_corridor_preview_) {
            lo.array()-=path_length;hi.array()+=path_length;
        } else for(const auto& p:path){lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
        const auto padding=Eigen::Vector2d::Constant(config.local_radius).eval();
        const auto observation = observationWindow(pose.head<2>());
        const auto* window = sim_local_observation_ ? &observation : nullptr;
        const Eigen::Vector2d grid_lo = window ? window->bounds.min() : (lo-padding).eval();
        const Eigen::Vector2d grid_hi = window ? window->bounds.max() : (hi+padding).eval();
        ConvexCorridor::Grid grid;Eigen::Vector2i size;std::string reason;
        if(!collision_->getStaticCorridorGrid(grid_lo,grid_hi,grid.origin,grid.resolution,
                size,grid.blocked,reason,nullptr,window)) {
            publishCorridorPreviewLocked(nullptr);return;
        }
        grid.width=size.x();grid.height=size.y();
        if (window) {
            clipReferenceToObservedGrid(path, grid, config.clearance);
            if (path.size() < 2) {publishCorridorPreviewLocked(nullptr);return;}
        }
        const bool dynamic=pedestrians_enabled_;
        const ros::Time created=ros::Time::now();
        if(dynamic && (!pedestrianDataValid(created) || pedestrian_geometry_.size()!=pedestrian_observations_.size())) {
            publishCorridorPreviewLocked(nullptr);return;
        }
        const ros::Time stamp=dynamic?pedestrian_header_.stamp:created,receipt=dynamic?pedestrian_receipt_:created;
        const uint64_t revision=corridor_preview_revision_;
        if(timed_corridor_preview_) {
            auto obstacles=movingPedestrianPolygonsLocked(created);
            const int max_segments=timed_corridor_max_segments_;
            const double max_length=timed_corridor_max_segment_length_;
            corridor_preview_job_=std::async(std::launch::async,
                [path=std::move(path),grid=std::move(grid),config,obstacles=std::move(obstacles),created,
                 stamp,receipt,revision,dynamic,max_segments,max_length,prediction_steps,step_time]() {
                    CorridorPreview preview;
                    preview.epoch=created;preview.stamp=stamp;preview.receipt=receipt;
                    preview.revision=revision;preview.dynamic=dynamic;
                    ConvexCorridor generator;generator.setConfig(config);
                    preview.timed=generator.buildTimeLayers(path,grid,obstacles,max_segments,max_length,prediction_steps,step_time);
                    return preview;
                });
            return;
        }
        // Worker owns only immutable value copies: no ROS callbacks, route recovery,
        // controller changes, manager access, or accepted-observation lock.
        auto polygons=currentPedestrianPolygonsLocked(created);
        corridor_preview_job_=std::async(std::launch::async,
            [path=std::move(path),grid=std::move(grid),config,polygons=std::move(polygons),stamp,receipt,revision,dynamic]() {
                CorridorPreview preview;preview.stamp=stamp;preview.receipt=receipt;preview.revision=revision;preview.dynamic=dynamic;
                ConvexCorridor generator;generator.setConfig(config);preview.result=generator.buildStatic(path,grid,polygons);return preview;
            });
    }

    void PlannerManager::publishConvexCorridorLocked(const ConvexCorridor::Result& result)
    {
        if (!result.feasible)
            ROS_WARN_THROTTLE(1.0, "[StaticCorridor] reason=%s segment=%d position_valid=%d x=%.3f y=%.3f s=%.3f%s",
                ConvexCorridor::failureReasonName(result.failure_reason), result.failure_segment_index,
                static_cast<int>(result.failure_position_valid), result.failure_position.x(), result.failure_position.y(), result.failure_s,
                ConvexCorridor::diagnosticsText(result).c_str());
        visualization_msgs::MarkerArray markers;
        visualization_msgs::Marker clear;
        clear.header.frame_id = "world"; clear.header.stamp = ros::Time::now();
        clear.action = visualization_msgs::Marker::DELETEALL; clear.pose.orientation.w = 1.;
        markers.markers.push_back(clear);
        for (size_t i=0; i<result.segments.size(); ++i) {
            const auto& polygon = result.segments[i].vertices;
            visualization_msgs::Marker outline;
            outline.header=clear.header; outline.ns="mpc_convex_corridor"; outline.id=i;
            outline.action=visualization_msgs::Marker::ADD; outline.type=visualization_msgs::Marker::LINE_STRIP;
            outline.pose.orientation.w=1.; outline.scale.x=.015;
            outline.color.r=.1; outline.color.g=.65; outline.color.b=.9; outline.color.a=.8;
            outline.lifetime=ros::Duration(.3);
            for(const auto& p:polygon) { geometry_msgs::Point q; q.x=p.x();q.y=p.y();q.z=.14;outline.points.push_back(q); }
            if(!outline.points.empty())outline.points.push_back(outline.points.front());
            markers.markers.push_back(outline);
            visualization_msgs::Marker fill=outline;
            fill.ns="mpc_convex_corridor_fill"; fill.type=visualization_msgs::Marker::TRIANGLE_LIST;
            fill.scale.x=fill.scale.y=fill.scale.z=1.; fill.color.a=.14; fill.points.clear();
            for(size_t j=1;j+1<polygon.size();++j) {
                for(size_t k: {size_t(0),j,j+1}) {geometry_msgs::Point q;q.x=polygon[k].x();q.y=polygon[k].y();q.z=.13;fill.points.push_back(q);}
            }
            markers.markers.push_back(fill);
        }
        for (size_t i=0;i<pedestrian_geometry_.size();++i) {
            const auto& geometry=pedestrian_geometry_[i];
            const Eigen::Vector2d displacement=pedestrian_observations_[i].velocity*(corridor_geometry_epoch_-pedestrian_header_.stamp).toSec();
            for (int social=0;social<3;++social) {
                if(social==1 && geometry.social.size()<3)continue;
                visualization_msgs::Marker marker;
                marker.header=clear.header; marker.id=i;
                marker.ns=social==2?"mpc_pedestrian_used_hull":social==1?"mpc_pedestrian_social_hull":"mpc_pedestrian_body";
                marker.action=visualization_msgs::Marker::ADD; marker.type=visualization_msgs::Marker::LINE_STRIP;
                marker.pose.orientation.w=1.; marker.scale.x=social?.025:.045;
                marker.color.r=1.; marker.color.g=social==2?.65:social==1?.15:.0;marker.color.b=social==1?.8:0.; marker.color.a=.9;
                marker.lifetime=ros::Duration(.3);
                for (const auto& p:(social==2?geometry.hull:social==1?geometry.social:geometry.body)) {
                    geometry_msgs::Point q; q.x=p.x()+displacement.x();q.y=p.y()+displacement.y();q.z=social?.2:.22;marker.points.push_back(q);
                }
                if (!marker.points.empty()) marker.points.push_back(marker.points.front());
                markers.markers.push_back(marker);
            }
        }
        for(size_t i=0;i<pedestrian_geometry_.size() && i<pedestrian_observations_.size();++i) {
            const auto& observation=pedestrian_observations_[i];const auto& geometry=pedestrian_geometry_[i];
            const Eigen::Vector2d position=observation.position+observation.velocity*(corridor_geometry_epoch_-pedestrian_header_.stamp).toSec();
            auto arrow=[&](const char* ns,const Eigen::Vector2d& value,double scale,double z,
                           double red,double green,double blue) {
                if(value.norm()<=1e-9)return;
                visualization_msgs::Marker marker;marker.header=clear.header;marker.ns=ns;marker.id=i;
                marker.action=visualization_msgs::Marker::ADD;marker.type=visualization_msgs::Marker::ARROW;
                marker.pose.orientation.w=1.;marker.scale.x=.035;marker.scale.y=.08;marker.scale.z=.12;
                marker.color.r=red;marker.color.g=green;marker.color.b=blue;marker.color.a=.9;
                marker.lifetime=ros::Duration(.3);
                for(const Eigen::Vector2d point:{position,Eigen::Vector2d(position+scale*value)}) {
                    geometry_msgs::Point q;q.x=point.x();q.y=point.y();q.z=z;marker.points.push_back(q);
                }
                markers.markers.push_back(marker);
            };
            arrow("mpc_pedestrian_map_force",geometry.map_force,.3,.30,.1,.75,1.);
            arrow("mpc_pedestrian_robot_force",geometry.system_force,.3,.34,1.,.55,0.);
            arrow("mpc_pedestrian_peer_force",geometry.peer_force,.3,.36,.2,.3,1.);
            arrow("mpc_pedestrian_force",geometry.force,.3,.38,1.,0.,1.);
            arrow("mpc_pedestrian_velocity",observation.velocity,.8,.42,.1,1.,.2);
            visualization_msgs::Marker label;label.header=clear.header;label.ns="mpc_pedestrian_force_label";label.id=i;
            label.action=visualization_msgs::Marker::ADD;label.type=visualization_msgs::Marker::TEXT_VIEW_FACING;
            label.pose.orientation.w=1.;label.pose.position.x=position.x();label.pose.position.y=position.y();label.pose.position.z=1.95;
            label.scale.z=.13;label.color.r=label.color.g=label.color.b=label.color.a=1.;label.lifetime=ros::Duration(.3);
            label.text="Planner force estimate #"+std::to_string(i+1)+"\nmap cyan | robot orange | peers blue\nsum magenta | velocity green";
            markers.markers.push_back(label);
            if(observation.velocity.norm()>1e-6) {
                visualization_msgs::Marker force;force.header=clear.header;force.id=i;
                force.action=visualization_msgs::Marker::ADD;force.pose.orientation.w=1.;
                force.color.r=1.;force.color.b=1.;force.lifetime=ros::Duration(.3);
                force.ns="mpc_pedestrian_fov";force.type=visualization_msgs::Marker::LINE_STRIP;force.scale.x=.012;
                force.points.clear();force.color.a=.45;
                const double yaw=std::atan2(observation.velocity.y(),observation.velocity.x());
                geometry_msgs::Point q;q.x=position.x();q.y=position.y();q.z=.18;force.points.push_back(q);
                for(int j=0;j<=44;++j) {
                    const double angle=yaw+(-110.+5.*j)*3.14159265358979323846/180.;
                    q.x=position.x()+pedestrian_config_.safety_radius*std::cos(angle);
                    q.y=position.y()+pedestrian_config_.safety_radius*std::sin(angle);force.points.push_back(q);
                }
                q.x=position.x();q.y=position.y();force.points.push_back(q);markers.markers.push_back(force);
            }
        }
        if((!result.feasible || result.truncation_reason!=ConvexCorridor::FailureReason::NONE) && result.failure_position_valid) {
            visualization_msgs::Marker failed;failed.header=clear.header;failed.ns="mpc_corridor_blocked";failed.id=0;
            failed.action=visualization_msgs::Marker::ADD;failed.type=visualization_msgs::Marker::SPHERE;
            failed.pose.orientation.w=1.;failed.pose.position.x=result.failure_position.x();failed.pose.position.y=result.failure_position.y();failed.pose.position.z=.2;
            failed.scale.x=failed.scale.y=failed.scale.z=.15;failed.color.r=1.;failed.color.g=result.feasible?.6:0.;failed.color.a=1.;failed.lifetime=ros::Duration(.3);markers.markers.push_back(failed);
        }
        if(mpc_convex_corridor_pub_)mpc_convex_corridor_pub_.publish(markers);
        if(mpc_convex_corridor_debug_pub_) {
            std_msgs::String debug;std::ostringstream ss;
            ss << "generator=firi_2d cells=" << result.segments.size() << " generated=" << result.generated_regions
               << " domain=" << (result.has_dynamic_input?"CURRENT_FRAME":"STATIC_BASE")
               << " dynamic_validation=" << (mpc_controller_ && mpc_controller_->timedCollisionEnabled()?"TIMED_SAT":"SPATIAL_ABLATION")
               << " planning_length=" << corridor_planning_length_ << " preview_length=" << corridor_preview_length_ << " feasible=" << result.feasible
               << " complete=" << result.complete << " covered_length=" << result.covered_length
               << " suffix_reason=" << ConvexCorridor::failureReasonName(result.truncation_reason)
               << " reason=" << ConvexCorridor::failureReasonName(result.failure_reason)
               << " failure_segment=" << result.failure_segment_index << " failure_s=" << result.failure_s
               << " position_valid=" << result.failure_position_valid
               << " failure_x=" << result.failure_position.x() << " failure_y=" << result.failure_position.y()
               << " min_overlap_area=" << result.min_overlap_area << " min_overlap_depth=" << result.min_overlap_depth
               << " seconds=" << result.elapsed_seconds << " overlap_is_geometric_not_lfpc_guarantee"
               << " pedestrians_enabled=" << pedestrians_enabled_
               << " pedestrian_data=" << (pedestrians_enabled_?pedestrian_data_reason_:"DISABLED")
               << " pedestrian_count=" << pedestrian_geometry_.size()
               << " snapshot=" << (result.has_dynamic_input?"DYNAMIC_INPUT_NOT_CAPTURED":"STATIC")
               << " route_scope=FULL_GLOBAL period=" << global_replan_period_ << " global_replan=" << global_replan_reason_ << " global_replan_attempts=" << global_replan_attempts_
               << " global_replan_seconds=" << global_replan_seconds_
               << ConvexCorridor::diagnosticsText(result);
            debug.data=ss.str();mpc_convex_corridor_debug_pub_.publish(debug);
        }
    }

    void PlannerManager::GoalCallback(const geometry_msgs::PoseStamped::ConstPtr &msg)
    {
#ifdef CANE_MANAGER_INTERLEAVING_TEST
        if(goal_entry_test_hook_)goal_entry_test_hook_();
#endif
        std::lock_guard<std::mutex> fsm_lock(fsmMutex_);
        std::lock_guard<std::mutex> lock(dynObsMutex_);
        if (msg->pose.position.z < -0.1)
            return;
        Eigen::Vector2d new_goal(msg->pose.position.x, msg->pose.position.y);
        double yaw = QuatenionToYaw(msg->pose.orientation);
        if (shouldIgnoreDuplicateGoal(new_goal, yaw, "2D Nav"))
            return;
        resetCorridorForGoalLocked();
        kin_last_search_delay_sec_ = 0.0;
        dynObsReceived_ = false;
        dynObsFrameValid_ = false;
        dynObsReason_ = "MISSING_FRAME";
        clearKinExecutionLocked();
        end_pt_ = new_goal;
        end_state_(0) = msg->pose.position.x;
        end_state_(1) = msg->pose.position.y;
        end_state_(2) = yaw;
        // ROS_INFO("set end pos is: %lf and %lf", end_pt_(0), end_pt_(1));
        // ROS_INFO("end yaw is: %lf", yaw);
        have_target_ = true;
        mpc_reached_goal_ = false;
        if (have_odom_ && exec_state_ != INIT && exec_state_ != WAIT_TARGET)
        {
            if (gazebo_sim_)
            {
                geometry_msgs::Twist cmd;
                cmd_vel_pub_.publish(cmd);
            }
            sim_path_.clear();
            changeFSMExecState(GEN_NEW_TRAJ);
            ROS_INFO("[FSM] New 2D Nav Goal received, replanning from current pose.");
        }
    }
    void PlannerManager::waypointCallback(const nav_msgs::PathConstPtr &msg)
    {
        std::lock_guard<std::mutex> fsm_lock(fsmMutex_);
        std::lock_guard<std::mutex> lock(dynObsMutex_);
        if(msg->poses.empty())return;
        if (msg->poses[0].pose.position.z < -0.1)
            return;
        Eigen::Vector2d new_goal(msg->poses[0].pose.position.x, msg->poses[0].pose.position.y);
        double yaw = QuatenionToYaw(msg->poses[0].pose.orientation);
        if (shouldIgnoreDuplicateGoal(new_goal, yaw, "waypoint"))
            return;
        resetCorridorForGoalLocked();
        kin_last_search_delay_sec_ = 0.0;
        dynObsReceived_ = false;
        dynObsFrameValid_ = false;
        dynObsReason_ = "MISSING_FRAME";
        clearKinExecutionLocked();
        end_pt_ = new_goal;
        end_state_(0) = msg->poses[0].pose.position.x;
        end_state_(1) = msg->poses[0].pose.position.y;
        end_state_(2) = yaw;
        // ROS_INFO("set end pos is: %lf and %lf", end_pt_(0), end_pt_(1));
        // ROS_INFO("end yaw is: %lf", yaw);
        have_target_ = true;
        mpc_reached_goal_ = false;
        if (have_odom_ && exec_state_ != INIT && exec_state_ != WAIT_TARGET)
        {
            if (gazebo_sim_)
            {
                geometry_msgs::Twist cmd;
                cmd_vel_pub_.publish(cmd);
            }
            sim_path_.clear();
            changeFSMExecState(GEN_NEW_TRAJ);
            ROS_INFO("[FSM] New waypoint goal received, replanning from current pose.");
        }
    }
    // odomtry
    void PlannerManager::startCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &start)
    {
        std::lock_guard<std::mutex> fsm_lock(fsmMutex_);
        std::lock_guard<std::mutex> lock(dynObsMutex_);
        double px = start->pose.pose.position.x;
        double py = start->pose.pose.position.y;
        double yaw = QuatenionToYaw(start->pose.pose.orientation);

        start_pt_(0) = px;
        start_pt_(1) = py;
        start_state_(0) = px;
        start_state_(1) = py;
        start_state_(2) = yaw;

        odom_pos_(0) = px;
        odom_pos_(1) = py;
        odom_pos_(2) = 0.0;

        if(timed_sim_execution_ || kin_lfpc_sim_execution_) {
            resetCorridorForGoalLocked();
            clearKinExecutionLocked();
            lfpc_model_->reset(Eigen::Vector3d(0,0,yaw),Eigen::Vector3d(px,py,0),LEFT_LEG,0);
            kin_lfpc_initialized_=true;
            if(timed_sim_execution_)resetHumanResponseLocked(yaw);
            odom_vel_=Eigen::Vector3d(0,0,yaw);
            mpc_reached_goal_=false;publishSimOdom(true);
            if(have_target_)changeFSMExecState(GEN_NEW_TRAJ);
        }
        have_odom_ = true;
    }

    bool PlannerManager::guidanceReadyLocked(const ros::Time& now) const
    {
        ros::Time map_stamp;
        map_stamp.fromNSec(sdf_map_->integratedCloudStampNs());
        const auto fresh = [&](const ros::Time& stamp) {
            return !stamp.isZero() && stamp <= now && (now - stamp).toSec() < 0.5;
        };
        return have_odom_ && fresh(measured_stamp_) && fresh(map_stamp);
    }

    void PlannerManager::publishHeadingLocked(bool valid, double yaw)
    {
        if (!measured_guidance_) return;
        // A single world-frame heading, or an empty array to revoke it.
        geometry_msgs::PoseArray cue;
        cue.header.frame_id = "world";
        cue.header.stamp = ros::Time::now();
        if (valid && std::isfinite(yaw) && guidanceReadyLocked(cue.header.stamp)) {
            geometry_msgs::Pose target;
            target.position.x = odom_pos_.x();
            target.position.y = odom_pos_.y();
            target.orientation = tf::createQuaternionMsgFromYaw(yaw);
            cue.poses.push_back(target);
        }
        heading_cue_pub_.publish(cue);
    }

    void PlannerManager::odometryCallback(const nav_msgs::OdometryConstPtr &msg)
    {
        // Overflowing pedestrian frames use the same world pose snapshot.
        std::unique_lock<std::mutex> fsm_lock(fsmMutex_, std::defer_lock);
        if (measured_guidance_) fsm_lock.lock();
        std::unique_lock<std::mutex> pose_lock(dynObsMutex_, std::defer_lock);
        if (planner_ == 3 && (gazebo_sim_ || !simulation_)) pose_lock.lock();

        if (measured_guidance_) {
            // Faster-LIO reports the IMU pose. Apply the static mounting transform
            // at the measurement epoch, never mix a latest TF with an old position.
            const auto stamp = msg->header.stamp;
            const auto now = ros::Time::now();
            try {
                if (stamp.isZero() || stamp > now || (now-stamp).toSec() >= 0.5 ||
                    stamp <= measured_stamp_ || msg->header.frame_id.empty() || msg->child_frame_id.empty())
                    throw tf::TransformException("invalid or stale odometry header");
                const auto& q = msg->pose.pose.orientation;
                const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
                if (!std::isfinite(norm) || std::abs(norm-1.) > 0.01)
                    throw tf::TransformException("invalid orientation");
                tf::StampedTransform world_from_frame, body_from_cane;
                tf_listener_.lookupTransform("world", msg->header.frame_id, stamp, world_from_frame);
                tf_listener_.lookupTransform(msg->child_frame_id, "cane_base", stamp, body_from_cane);
                tf::Transform frame_from_body;
                tf::poseMsgToTF(msg->pose.pose, frame_from_body);
                const auto pose = world_from_frame * frame_from_body * body_from_cane;
                const auto& t = pose.getOrigin();
                const Eigen::Vector3d position(t.x(), t.y(), t.z());
                const double yaw = tf::getYaw(pose.getRotation());
                if (!position.allFinite() || !std::isfinite(yaw))
                    throw tf::TransformException("nonfinite measured pose");
                odom_pos_ = position;
                odom_vel_.setZero(); // no measured human gait state
                start_state_ << position.x(), position.y(), yaw;
                measured_stamp_ = stamp;
                have_odom_ = true;
                geometry_msgs::PoseStamped feedback;
                feedback.header.frame_id = "world";
                feedback.header.stamp = stamp;
                tf::poseTFToMsg(pose, feedback.pose);
                measured_pose_pub_.publish(feedback);
            } catch (const tf::TransformException& ex) {
                publishHeadingLocked(false);
                have_odom_ = false;
                ROS_WARN_THROTTLE(1., "[Guidance] Reject localization: %s", ex.what());
            }
            return;
        }
        // Gazebo mode: read odom directly (planar_move publishes in "odom" frame, identity to "world")
        if (gazebo_sim_)
        {
            odom_pos_(0) = msg->pose.pose.position.x;
            odom_pos_(1) = msg->pose.pose.position.y;
            odom_pos_(2) = msg->pose.pose.position.z;
            odom_vel_(0) = msg->twist.twist.linear.x;
            odom_vel_(1) = msg->twist.twist.linear.y;
            odom_vel_(2) = msg->twist.twist.linear.z;
            double yaw = QuatenionToYaw(msg->pose.pose.orientation);
            start_state_(0) = odom_pos_(0);
            start_state_(1) = odom_pos_(1);
            start_state_(2) = yaw;
            if (!have_odom_)
            {
                have_odom_ = true;
                ROS_INFO("[Gazebo] First odom received: pos=(%.2f,%.2f) yaw=%.2f",
                         odom_pos_(0), odom_pos_(1), yaw);
            }
            return;
        }

        // 仿真模式下odom由自身控制(MPC步进或沿路径推进)，不依赖外部里程计
        if (simulation_)
            return;

        // transform cam to world
        geometry_msgs::PoseStamped pose_cam;
        pose_cam.header = msg->header;
        pose_cam.pose = msg->pose.pose;
        geometry_msgs::PoseStamped pose_world;
        tf_listener_.transformPose("world", pose_cam, pose_world);
        // position
        odom_pos_(0) = pose_world.pose.position.x;
        odom_pos_(1) = pose_world.pose.position.y;
        odom_pos_(2) = pose_world.pose.position.z;
        // ori
        if (!simulation_) // using faster-lio
        {
            tf::StampedTransform trans;
            try
            {
                tf_listener_.lookupTransform("/world", "/cane_base", ros::Time(), trans);
            }
            catch (tf::TransformException &ex)
            {
                ROS_ERROR("%s", ex.what());
                return;
            }

            auto cane_Q = trans.getRotation();

            odom_ori_.x() = cane_Q.getX();
            odom_ori_.y() = cane_Q.getY();
            odom_ori_.z() = cane_Q.getZ();
            odom_ori_.w() = cane_Q.getW();
        }
        else
        {
            odom_vel_(0) = msg->twist.twist.linear.x;
            odom_vel_(1) = msg->twist.twist.linear.y;
            odom_vel_(2) = msg->twist.twist.linear.z;
            odom_ori_.x() = pose_world.pose.orientation.x;
            odom_ori_.y() = pose_world.pose.orientation.y;
            odom_ori_.z() = pose_world.pose.orientation.z;
            odom_ori_.w() = pose_world.pose.orientation.w;
        }

        // odom and start set
        // start_pt_(0) = odom_pos_(0);
        // start_pt_(1) = odom_pos_(1);
        // start_state_(0) = odom_pos_(0);
        // start_state_(1) = odom_pos_(1);

        // yaw = QuatenionToYaw(odom_ori_);
        // yaw = QuatenionToYaw(msg->pose.pose.orientation);
        // ROS_WARN("start_pt_ is %f and %f", start_pt_(0), start_pt_(1));
        // ROS_WARN("odom_yaw is %f,change is %f", yaw_test, yaw);

        double yaw = 0.0;
        Eigen::Vector3d rot_x = odom_ori_.toRotationMatrix().block(0, 0, 3, 1);
        yaw = atan2(rot_x(1), rot_x(0));
        start_state_(2) = yaw;
        // ROS_WARN("odom_yaw is %f", yaw);

        have_odom_ = true;
    }

    // 动态障碍物话题回调函数
    void PlannerManager::publishDynamicObstacleBodies(const onboard_detector::DynamicObstacles::ConstPtr &msg)
    {
        visualization_msgs::MarkerArray markers;

        visualization_msgs::Marker clear;
        clear.header = msg->header;
        // Planner visualization uses the RViz fixed frame "world"; the lightweight
        // pedestrian simulator publishes obstacle messages in "map" without a map->world TF.
        clear.header.frame_id = "world";
        clear.header.stamp = ros::Time::now();
        clear.ns = "mpc_dynamic_obstacle_bodies";
        clear.action = visualization_msgs::Marker::DELETEALL;
        clear.pose.orientation.w = 1.0;
        markers.markers.push_back(clear);

        const size_t count = std::min(
            static_cast<size_t>(msg->num),
            std::min(msg->position.size(), msg->size.size()));
        for (size_t i = 0; i < count; ++i)
        {
            const double sx = std::max(0.01, msg->size[i].x);
            const double sy = std::max(0.01, msg->size[i].y);
            const double sz = std::max(0.01, msg->size[i].z);

            visualization_msgs::Marker body;
            body.header = clear.header;
            body.ns = "mpc_dynamic_obstacle_bodies";
            body.id = static_cast<int>(i);
            body.type = visualization_msgs::Marker::CUBE;
            body.action = visualization_msgs::Marker::ADD;
            body.pose.position.x = msg->position[i].x;
            body.pose.position.y = msg->position[i].y;
            body.pose.position.z = msg->position[i].z;
            if (body.pose.position.z < 0.5 * sz)
                body.pose.position.z += 0.5 * sz;
            body.pose.orientation.w = 1.0;
            body.scale.x = sx;
            body.scale.y = sy;
            body.scale.z = sz;
            body.color.r = 0.05;
            body.color.g = 0.85;
            body.color.b = 0.95;
            body.color.a = 0.35;
            body.lifetime = ros::Duration(0.3);
            markers.markers.push_back(body);
        }

        mpc_dynamic_body_pub_.publish(markers);
    }

    void PlannerManager::resetCorridorForGoalLocked()
    {
        publishHeadingLocked(false);
        corridor_failure_capture_.resetForGoal();
        if (planner_==3) {
            publishSelectedFootstepsLocked(ros::Time::now(),false);
            ++global_route_revision_;global_route_ready_.reset();execution_active_=false;execution_phase_=0.;
            mpc_stop_active_=false;mpc_stop_recovery_count_=0;mpc_stop_trigger_reason_="OK";
            if(sando_heatmap_pub_ && sando_heatmap_pub_.getNumSubscribers()>0) {
                visualization_msgs::Marker marker;
                marker.header.frame_id="world";marker.ns="sando_heatmap";
                marker.action=visualization_msgs::Marker::DELETE;
                sando_heatmap_pub_.publish(marker);
            }
            resetHumanResponseLocked(lfpc_model_?lfpc_model_->getNextIterState().z():0.);
            ++pedestrian_generation_; // invalidate an outstanding plan on goal reset too
            ++corridor_preview_revision_;corridor_preview_started_=corridor_preview_next_=ros::Time();publishCorridorPreviewLocked(nullptr);
            if(human_cane_pub_) {visualization_msgs::MarkerArray clear;visualization_msgs::Marker marker;marker.header.frame_id="world";marker.header.stamp=ros::Time::now();marker.action=visualization_msgs::Marker::DELETEALL;clear.markers.push_back(marker);human_cane_pub_.publish(clear);}
            initial_route_active_=false;last_global_replan_=next_global_replan_=ros::Time();
            if(mpc_controller_) {mpc_controller_->clearConvexCorridor();mpc_controller_->resetWarmStart("GOAL_RESET");}
            clearPedestrianMarkersLocked();
        }
    }

    bool PlannerManager::authorizePedestrianFrameLocked(const PedestrianFrameToken& frame,
                                                        const ros::Time& now)
    {
        if (frame.generation != pedestrian_generation_ || frame.enabled != pedestrians_enabled_) {
            pedestrian_data_reason_ = "OBSERVATION_REPLACED";
            return false;
        }
        if (!frame.enabled) return true;
        // Inspect the immutable timestamps used for geometry, never a newer cache.
        const double age=(now-frame.stamp).toSec(), receipt_age=(now-frame.receipt).toSec();
        if (now.isZero() || age<0. || receipt_age<0. || age>pedestrian_max_age_ || receipt_age>pedestrian_max_age_) {
            pedestrian_data_reason_="PLANNED_FRAME_EXPIRED";
            return false;
        }
        return pedestrianDataValid(now);
    }

    void PlannerManager::clearPedestrianMarkersLocked()
    {
        pedestrian_geometry_.clear();
        if (mpc_controller_) mpc_controller_->clearTimedPedestrians();
        publishTimedCollisionLocked(ros::Time::now(), false);
        if (!mpc_convex_corridor_pub_) return;
        visualization_msgs::MarkerArray markers;
        for(const char* ns:{"mpc_pedestrian_body","mpc_pedestrian_social_hull","mpc_pedestrian_used_hull","mpc_pedestrian_force","mpc_pedestrian_fov",
                            "mpc_pedestrian_map_force","mpc_pedestrian_robot_force","mpc_pedestrian_peer_force","mpc_pedestrian_velocity","mpc_pedestrian_force_label"}) {
            for(size_t i=0;i<ConvexCorridor::kMaxPedestrians;++i) {
                visualization_msgs::Marker marker;marker.header.frame_id="world";
                marker.header.stamp=ros::Time::now();marker.ns=ns;marker.id=i;
                marker.action=visualization_msgs::Marker::DELETE;markers.markers.push_back(marker);
            }
        }
        mpc_convex_corridor_pub_.publish(markers);
    }

    void PlannerManager::publishSelectedFootstepsLocked(const ros::Time& epoch, bool show_plan)
    {
        if (!mpc_selected_footsteps_pub_) return;
        visualization_msgs::MarkerArray markers;
        visualization_msgs::Marker marker;
        marker.header.frame_id = "world";
        marker.header.stamp = epoch;
        marker.action = visualization_msgs::Marker::DELETEALL;
        markers.markers.push_back(marker);
        if (show_plan && mpc_controller_ && mpc_controller_->lastPlanValid()) {
            const auto& footsteps = mpc_controller_->getBestFootsteps();
            for (size_t i = 0; i < footsteps.size(); ++i) {
                const auto& foot = footsteps[i];
                const bool left = foot.side == LEFT_LEG;
                marker.ns = left ? "selected_left_foot" : "selected_right_foot";
                marker.id = i;
                marker.action = visualization_msgs::Marker::ADD;
                // Symbol centered on the model's point support, not collision geometry.
                marker.type = visualization_msgs::Marker::CUBE;
                marker.pose.position.x = foot.position.x();
                marker.pose.position.y = foot.position.y();
                marker.pose.position.z = .04;
                marker.pose.orientation = tf::createQuaternionMsgFromYaw(foot.yaw);
                marker.scale.x = .22;
                marker.scale.y = .10;
                marker.scale.z = .025;
                marker.color.r = left ? .15 : 1.;
                marker.color.g = .5;
                marker.color.b = left ? 1. : .05;
                marker.color.a = .95;
                marker.lifetime = ros::Duration(.6);
                markers.markers.push_back(marker);
                marker.ns = "selected_foot_labels";
                marker.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
                marker.pose.position.z = .19;
                marker.pose.orientation = geometry_msgs::Quaternion();
                marker.pose.orientation.w = 1.;
                marker.scale.z = .13;
                marker.text = std::string(left ? "L" : "R") + std::to_string(i + 1);
                markers.markers.push_back(marker);
            }
        }
        mpc_selected_footsteps_pub_.publish(markers);
    }

    void PlannerManager::publishTimedCollisionLocked(const ros::Time& epoch, bool show_plan, double observation_age)
    {
        if (!mpc_timed_collision_pub_ && !mpc_timed_path_pub_ && !mpc_timed_plan_pub_) return;
        visualization_msgs::MarkerArray markers;
        visualization_msgs::Marker marker;
        marker.header.frame_id="world"; marker.header.stamp=epoch;
        marker.action=visualization_msgs::Marker::DELETEALL;
        markers.markers.push_back(marker);
        nav_msgs::Path path; path.header=marker.header;
        if (mpc_controller_ && !mpc_controller_->timedCollision().empty() &&
            mpc_controller_->timedCollision().valid()) {
            const auto& geometry=mpc_controller_->timedCollision();
            auto outline=[&](const TimedPedestrianCollision::Polygon& polygon,
                             const Eigen::Vector2d& shift, const std::string& ns,
                             int id, double fraction, bool rejected) {
                if(polygon.empty())return;
                marker.ns=ns; marker.id=id; marker.action=visualization_msgs::Marker::ADD;
                marker.type=visualization_msgs::Marker::LINE_STRIP;
                marker.pose.position=geometry_msgs::Point(); marker.pose.orientation.w=1.;
                marker.scale.x=.025; marker.color.a=.8;
                marker.color.r=rejected?1.:fraction;
                marker.color.g=rejected?0.:1.-fraction;
                marker.color.b=rejected?0.:1.;
                marker.lifetime=ros::Duration(.6); marker.points.clear();
                for(size_t j=0;j<=polygon.size();++j) {
                    const Eigen::Vector2d p=polygon[j%polygon.size()]+shift;
                    geometry_msgs::Point point; point.x=p.x();point.y=p.y();point.z=.25;
                    marker.points.push_back(point);
                }
                markers.markers.push_back(marker);
            };
            auto pair=[&](const Eigen::Vector2d& com, double time, double age,
                          int id, double fraction, bool rejected,double yaw) {
                outline(mpc_controller_->robotFootprintAt(com,yaw),Eigen::Vector2d::Zero(),"timed_robot",id,fraction,rejected);
                int k=0;
                for(const auto& obstacle:geometry.obstacles())
                    outline(obstacle.hull,obstacle.velocity*(age+time),
                            "timed_pedestrian",id*32+k++,fraction,rejected);
                marker.ns="timed_labels";marker.id=id;marker.type=visualization_msgs::Marker::TEXT_VIEW_FACING;
                marker.points.clear();marker.pose.position.x=com.x();marker.pose.position.y=com.y();
                marker.pose.position.z=.55;marker.scale.z=.16;
                std::ostringstream label;label<< (rejected?"Rejected ":"") << "+" <<std::fixed<<std::setprecision(2)<<time<<" s";
                marker.text=label.str();markers.markers.push_back(marker);
            };
            if(show_plan) {
                const auto points=mpc_controller_->getBestPath();
                const auto& times=mpc_controller_->getBestTimes();
                const auto& yaws=mpc_controller_->getBestYaws();
                const double age=observation_age>=0.?observation_age:mpc_controller_->timedObservationAge();
                for(size_t i=0;i<points.size() && i<times.size() && i<yaws.size();++i) {
                    geometry_msgs::PoseStamped pose;pose.header=path.header;
                    pose.header.stamp=epoch+ros::Duration(times[i]);
                    pose.pose.position.x=points[i].x();pose.pose.position.y=points[i].y();
                    pose.pose.position.z=points[i].z();pose.pose.orientation=tf::createQuaternionMsgFromYaw(yaws[i]);path.poses.push_back(pose);
                }
                const size_t count=std::min<size_t>(10,path.poses.size());
                for(size_t j=0;j<count;++j) {
                    const size_t i=count>1?j*(path.poses.size()-1)/(count-1):0;
                    pair(points[i].head<2>(),times[i],age,j,
                         count>1?double(j)/(count-1):0.,false,yaws[i]);
                }
            } else {
                const auto& hit=mpc_controller_->collisionWitness();
                if(hit.valid) pair(hit.com,hit.future_time,hit.observation_age,0,0.,true,hit.yaw);
            }
        }
        if(mpc_timed_collision_pub_)mpc_timed_collision_pub_.publish(markers);
        if(mpc_timed_path_pub_)mpc_timed_path_pub_.publish(path);
        // The 20ms execution display replaces timed_collision with the checked
        // remainder of one step. Keep the last selected full prediction in a separate
        // RViz display; STOP/invalid/empty/reset clears it instead of retaining
        // an old safe-looking prediction. This snapshot is not live execution
        // authorization and keeps its original epoch and bounded lifetime.
        if(mpc_timed_plan_pub_) {
            visualization_msgs::MarkerArray plan;
            plan.markers.push_back(markers.markers.front()); // DELETEALL
            if(show_plan) {
                plan=markers;
                for(auto& item:plan.markers)
                    if(item.action==visualization_msgs::Marker::ADD &&
                       item.type==visualization_msgs::Marker::TEXT_VIEW_FACING)
                        item.text="Plan "+item.text;
            }
            mpc_timed_plan_pub_.publish(plan);
        }
    }

    bool PlannerManager::pedestrianDataValid(const ros::Time& now)
    {
        if (!std::isfinite(pedestrian_max_age_) || pedestrian_max_age_ <= 0. || pedestrian_max_age_ > 2. ||
            !PedestrianPolygon::validConfig(pedestrian_config_)) {
            pedestrian_data_reason_ = "INVALID_CONFIG"; return false;
        }
        if (!pedestrian_frame_valid_) return false;
        const double age = (now - pedestrian_header_.stamp).toSec();
        const double receipt_age = (now - pedestrian_receipt_).toSec();
        if (now.isZero() || age < 0. || receipt_age < 0. || age > pedestrian_max_age_ || receipt_age > pedestrian_max_age_) {
            pedestrian_data_reason_ = "STALE_OR_FUTURE_FRAME"; return false;
        }
        pedestrian_data_reason_ = "OK";
        return true;
    }

    void PlannerManager::receivePedestrians(const onboard_detector::DynamicObstacles::ConstPtr& msg,
                                             const ros::Time& receipt)
    {
        // Invalid observations replace rather than preserve previous valid state.
        pedestrian_frame_valid_ = false;
        pedestrian_header_ = msg->header;
        pedestrian_receipt_ = receipt; // callback entry time, before transaction-lock waiting
        pedestrian_observations_.clear(); pedestrian_geometry_.clear();
        pedestrian_positions_.clear(); pedestrian_velocities_.clear(); pedestrian_full_sizes_.clear();
        pedestrian_data_reason_ = "MALFORMED_FRAME";
        if (msg->position.size() != size_t(msg->num) ||
            msg->velocity.size() != size_t(msg->num) || msg->size.size() != size_t(msg->num)) return;
        if (msg->header.stamp.isZero() || msg->header.frame_id.empty() ||
            pedestrian_receipt_.isZero() || msg->header.stamp>pedestrian_receipt_ ||
            !std::isfinite(pedestrian_max_age_) || pedestrian_max_age_<=0. ||
            (pedestrian_receipt_-msg->header.stamp).toSec()>pedestrian_max_age_) {
            pedestrian_data_reason_ = "INVALID_HEADER"; return;
        }
        // Resolve even an empty foreign-frame observation: no map/world relabeling.
        tf::StampedTransform transform;
        transform.setIdentity();
        try {
            if (msg->header.frame_id != "world")
                tf_listener_.lookupTransform("world", msg->header.frame_id, msg->header.stamp, transform);
        } catch (const tf::TransformException&) {
            pedestrian_data_reason_ = "TRANSFORM_UNAVAILABLE"; return;
        }

        const size_t limit = ConvexCorridor::kMaxPedestrians;
        const bool select_nearest = msg->num > limit;
        Eigen::Vector2d robot_position = Eigen::Vector2d::Zero();
        if (select_nearest) {
            if (!have_odom_ || !odom_pos_.head<2>().allFinite()) {
                pedestrian_data_reason_ = "ROBOT_POSITION_UNAVAILABLE";
                return;
            }
            robot_position = odom_pos_.head<2>();
        }

        struct Candidate {
            std::pair<double, size_t> rank; // Horizontal distance and source index for ties.
            PedestrianPolygon::Observation observation;
        };
        const auto nearer = [](const Candidate& a, const Candidate& b) { return a.rank < b.rank; };
        std::vector<Candidate> selected;
        selected.reserve(std::min(msg->position.size(), limit));
        for (size_t i=0; i<size_t(msg->num); ++i) {
            const auto& p=msg->position[i]; const auto& v=msg->velocity[i]; const auto& s=msg->size[i];
            Eigen::Vector3d position(p.x,p.y,p.z), velocity(v.x,v.y,v.z), size(s.x,s.y,s.z);
            if (!position.allFinite() || position.cwiseAbs().maxCoeff()>1e4 || !velocity.allFinite() ||
                velocity.norm()>10 || !size.allFinite() || size.minCoeff()<.01 || size.maxCoeff()>4) return;
            const tf::Vector3 tp=transform*tf::Vector3(p.x,p.y,p.z);
            const tf::Vector3 tv=transform.getBasis()*tf::Vector3(v.x,v.y,v.z);
            position=Eigen::Vector3d(tp.x(),tp.y(),tp.z());
            velocity=Eigen::Vector3d(tv.x(),tv.y(),tv.z());
            // Rotation of the complete 3D axis-aligned box: |R|*full_size is a
            // conservative world-axis box including every transformed corner.
            Eigen::Vector3d extent=Eigen::Vector3d::Zero();
            for(int row=0;row<3;++row)for(int col=0;col<3;++col)
                extent[row]+=std::abs(transform.getBasis()[row][col])*size[col];
            PedestrianPolygon::Observation observation;
            observation.position=position.head<2>(); observation.velocity=velocity.head<2>();
            observation.full_size=extent.head<2>();
            if (!position.allFinite() || !velocity.allFinite() || !extent.allFinite() ||
                !PedestrianPolygon::validObservation(observation)) return;

            const double distance = select_nearest ?
                std::hypot(position.x() - robot_position.x(), position.y() - robot_position.y()) : 0.;
            const Candidate candidate{{distance, i}, observation};
            if (selected.size() < limit) {
                selected.push_back(candidate);
            } else {
                const auto farthest = std::max_element(selected.begin(), selected.end(), nearer);
                if (nearer(candidate, *farthest)) *farthest = candidate;
            }
        }

        if (select_nearest) std::sort(selected.begin(), selected.end(), nearer);
        for (const auto& candidate : selected) {
            const auto i = candidate.rank.second;
            const auto& p = msg->position[i];
            const auto& v = msg->velocity[i];
            const auto& s = msg->size[i];
            pedestrian_observations_.push_back(candidate.observation);
            pedestrian_positions_.push_back(Eigen::Vector3d(p.x,p.y,p.z));
            pedestrian_velocities_.push_back(Eigen::Vector3d(v.x,v.y,v.z));
            pedestrian_full_sizes_.push_back(Eigen::Vector3d(s.x,s.y,s.z));
        }
        pedestrian_frame_valid_=true;
        pedestrianDataValid(pedestrian_receipt_);
    }

    void PlannerManager::dynamicObstaclesCallback(const onboard_detector::DynamicObstacles::ConstPtr &msg)
    {
        if (planner_ == 3) {
            const ros::Time receipt = ros::Time::now();
            const auto callback_started=std::chrono::steady_clock::now();
#ifdef CANE_MANAGER_INTERLEAVING_TEST
            if (pedestrian_callback_entry_test_hook_) pedestrian_callback_entry_test_hook_();
#endif
            std::lock_guard<std::mutex> lock(dynObsMutex_);
            if (!pedestrians_enabled_) return; // disabled sources cannot invalidate static plans
            pedestrian_callback_wait_seconds_=std::chrono::duration<double>(std::chrono::steady_clock::now()-callback_started).count();
            ++pedestrian_generation_; // includes malformed and same-stamp enabled frames
            receivePedestrians(msg, receipt);
            if (!pedestrian_frame_valid_ || pedestrian_observations_.empty()) clearPedestrianMarkersLocked();
            if (!pedestrian_frame_valid_) {
                publishSelectedFootstepsLocked(receipt,false);
                updateCorridorPreviewLocked(Eigen::Vector3d::Zero(),false);
            }
            return;
        }
        publishDynamicObstacleBodies(msg);

        const ros::Time receipt = ros::Time::now();
        std::lock_guard<std::mutex> lock(dynObsMutex_);
        dynObsReceived_ = true;
        dynObsStamp_ = msg->header.stamp;
        dynObsReceipt_ = receipt;
        dynObsFrameValid_ = false;
        dynObsReason_ = "MALFORMED_FRAME";

        // 清空旧数据
        dynObsPos_.clear();
        dynObsVel_.clear();
        dynObsSize_.clear();

        if (msg->position.size() != size_t(msg->num) ||
            msg->velocity.size() != size_t(msg->num) ||
            msg->size.size() != size_t(msg->num))
        {
            return;
        }
        if (msg->header.stamp.isZero() || receipt.isZero() ||
            msg->header.stamp > receipt ||
            (receipt - msg->header.stamp).toSec() > kin_pedestrian_max_age_)
        {
            dynObsReason_ = "INVALID_HEADER";
            // Still populate vectors for legacy WPG (non-prediction mode) backward compatibility
            for (size_t i = 0; i < msg->num; ++i) {
                dynObsPos_.emplace_back(msg->position[i].x, msg->position[i].y, msg->position[i].z);
                dynObsVel_.emplace_back(msg->velocity[i].x, msg->velocity[i].y, msg->velocity[i].z);
                dynObsSize_.emplace_back(msg->size[i].x, msg->size[i].y, msg->size[i].z);
            }
            return;
        }

        // 从消息中提取动态障碍物信息并检查数值有效性
        bool all_values_valid = true;
        for (size_t i = 0; i < msg->num; ++i) {
            Eigen::Vector3d pos(msg->position[i].x, msg->position[i].y, msg->position[i].z);
            Eigen::Vector3d vel(msg->velocity[i].x, msg->velocity[i].y, msg->velocity[i].z);
            Eigen::Vector3d size(msg->size[i].x,
                                 msg->size[i].y,
                                 msg->size[i].z);
            if (!pos.allFinite() || pos.cwiseAbs().maxCoeff() > 1e4 ||
                !vel.allFinite() || vel.norm() > 10.0 ||
                !size.allFinite() || size.minCoeff() < 0.01 || size.maxCoeff() > 4.0)
            {
                all_values_valid = false;
            }
            dynObsPos_.push_back(pos);
            dynObsVel_.push_back(vel);
            dynObsSize_.push_back(size);
        }
        if (all_values_valid)
        {
            dynObsFrameValid_ = true;
            dynObsReason_ = "OK";
        }
    }

    // ------------------------ FSM Callback --------------------------------
    void PlannerManager::execFSMCallback(const ros::TimerEvent &e)
    {
        std::lock_guard<std::mutex> fsm_lock(fsmMutex_);
        static int fsm_num = 0;
        static bool success1 = false;
        static bool success2 = false;
        fsm_num++;
        if (measured_guidance_) {
            std::lock_guard<std::mutex> lock(dynObsMutex_);
            if (!guidanceReadyLocked(ros::Time::now()) ||
                (pedestrians_enabled_ && !pedestrianDataValid(ros::Time::now()))) {
                publishHeadingLocked(false);
                if (exec_state_ == MPC_STEP) changeFSMExecState(REPLAN_TRAJ);
                return;
            }
        }
        if (planner_==3 && pedestrians_enabled_) {
            std::lock_guard<std::mutex> lock(dynObsMutex_);
            if (!pedestrianDataValid(ros::Time::now())) {
                clearPedestrianMarkersLocked();
                publishSelectedFootstepsLocked(ros::Time::now(),false);
                updateCorridorPreviewLocked(Eigen::Vector3d::Zero(),false);
            }
        }
        if (fsm_num == 100)
        {
            fsm_num = 0;
            if (!have_odom_)
                ROS_WARN("no odom.");
            if (!have_target_)
                ROS_WARN("wait for goal.");
        }
        // Risk field visualization (always on for planner=3, regardless of FSM state)
        if ((planner_ == 3 && mpc_controller_) ||
            (planner_ == 4 && kinematic_mppi_controller_))
        {
            std::vector<Eigen::Vector3d> obs_pos, obs_vel;
            {
                std::lock_guard<std::mutex> lock(dynObsMutex_);
                obs_pos = dynObsPos_;
                obs_vel = dynObsVel_;
            }
            if (planner_ == 4)
                publishRiskField(obs_pos, obs_vel);
        }

        // FSM loop
        switch (exec_state_)
        {
            case INIT:
            {
                if (!have_odom_)
                    return;
                changeFSMExecState(WAIT_TARGET);
                break;
            }
            case WAIT_TARGET:
            {
                std::lock_guard<std::mutex> lock(dynObsMutex_);
                // A placed LFPC plant remains stationary and authoritative
                // while waiting for a goal, including after another pose reset.
                if (planner_==3 && simulation_ && !gazebo_sim_ &&
                    have_odom_ && lfpc_model_ && !have_target_)
                    publishSimOdom(true);
                else if (kin_lfpc_sim_execution_ && have_odom_ && lfpc_model_)
                    publishSimOdom(true);
                if (!have_target_)
                    return;
                changeFSMExecState(GEN_NEW_TRAJ);
                break;
            }
            case GEN_NEW_TRAJ:
            {
                if (planner_ == 1)
                {
                    success1 = callAstarPlan();
                    if (success1)
                    {
                        loadSimPath();
                        changeFSMExecState(EXEC_TRAJ);
                    }
                    else
                        changeFSMExecState(REPLAN_TRAJ);
                }
                else if (planner_ == 2)
                {
                    if (kin_lfpc_sim_execution_)
                    {
                        std::lock_guard<std::mutex> lock(dynObsMutex_);
                        if ((odom_pos_.head<2>() - end_pt_).norm() <= global_wp_arrival_radius_)
                        {
                            finishKinArrivalLocked();
                            break;
                        }
                    }
                    success2 = callKinodynamicAstarPlan();
                    if (success2)
                    {
                        if (!kin_lfpc_sim_execution_)
                            loadSimPath();
                        changeFSMExecState(EXEC_TRAJ);
                    }
                    else
                        changeFSMExecState(REPLAN_TRAJ);
                }
                else if (planner_ == 3)
                {
                    activatePlanner3Route();
                }
                else if (planner_ == 4)
                {
                    // A* 全局规划 → 生成 waypoints，MPC 局部追踪
                    bool astar_ok = callAstarPlan();
                    if (!astar_ok && gazebo_sim_)
                    {
                        ros::Duration(0.5).sleep();  // wait for odom/map to settle
                        astar_ok = callAstarPlan();
                    }
                    if (!astar_ok)
                    {
                        if (gazebo_sim_)
                        {
                            geometry_msgs::Twist cmd;
                            cmd_vel_pub_.publish(cmd);
                        }
                        ROS_WARN_THROTTLE(1.0, "[MPC global] Waiting for a valid global A* path before starting MPC.");
                        changeFSMExecState(REPLAN_TRAJ);
                        break;
                    }
                    generateGlobalWaypoints();
                    if (global_waypoints_.size() < 2)
                    {
                        ROS_WARN_THROTTLE(1.0, "[MPC global] A* returned an unusable path; keeping MPC stopped.");
                        changeFSMExecState(REPLAN_TRAJ);
                        break;
                    }
                    mpcSimInit();
                    changeFSMExecState(MPC_STEP);
                }

                break;
            }
            case MPC_STEP:
            {
                bool done = mpcSimStep();
                if (done)
                {
                    if (mpc_reached_goal_)
                    {
                        displayMpcPlan();
                        publishMpcPath();
                        success2 = true;
                        have_target_ = false;
                        sim_path_.clear();
                        changeFSMExecState(WAIT_TARGET);
                    }
                    else
                    {
                        ROS_WARN("MPC: max steps, replanning...");
                        success2 = false;
                        changeFSMExecState(REPLAN_TRAJ);
                    }
                }
                break;
            }
            case REPLAN_TRAJ:
            {
                if (planner_ == 1)
                {
                    success1 = callAstarPlan();
                    if (success1)
                    {
                        loadSimPath();
                        changeFSMExecState(EXEC_TRAJ);
                    }
                    else
                        changeFSMExecState(REPLAN_TRAJ);
                }
                else if (planner_ == 2)
                {
                    if (kin_lfpc_sim_execution_)
                    {
                        std::lock_guard<std::mutex> lock(dynObsMutex_);
                        if ((odom_pos_.head<2>() - end_pt_).norm() <= global_wp_arrival_radius_)
                        {
                            finishKinArrivalLocked();
                            break;
                        }
                    }
                    success2 = callKinodynamicAstarPlan();
                    if (success2)
                    {
                        if (!kin_lfpc_sim_execution_)
                            loadSimPath();
                        changeFSMExecState(EXEC_TRAJ);
                    }
                    else
                        changeFSMExecState(REPLAN_TRAJ);
                }
                else if (planner_ == 3)
                {
                    activatePlanner3Route();
                }
                else if (planner_ == 4)
                {
                    // 重规划：从当前位置重新跑 A* + 生成 waypoints
                    if (!callAstarPlan())
                    {
                        if (gazebo_sim_)
                        {
                            geometry_msgs::Twist cmd;
                            cmd_vel_pub_.publish(cmd);
                        }
                        ROS_WARN_THROTTLE(1.0, "[MPC global] Replan has no valid A* path yet; keeping MPC stopped.");
                        changeFSMExecState(REPLAN_TRAJ);
                        break;
                    }
                    generateGlobalWaypoints();
                    if (global_waypoints_.size() < 2)
                    {
                        ROS_WARN_THROTTLE(1.0, "[MPC global] A* returned an unusable path; keeping MPC stopped.");
                        changeFSMExecState(REPLAN_TRAJ);
                        break;
                    }
                    mpcSimInit();
                    changeFSMExecState(MPC_STEP);
                }
                break;
            }
            case EXEC_TRAJ:
            {
                if (kin_lfpc_sim_execution_)
                {
                    std::lock_guard<std::mutex> lock(dynObsMutex_);
                    if (!have_target_)
                        return;
                    const Eigen::Vector2d odom_pt(odom_pos_(0), odom_pos_(1));
                    if ((odom_pt - end_pt_).norm() <= global_wp_arrival_radius_)
                    {
                        finishKinArrivalLocked();
                        return;
                    }
                    if (!execution_active_)
                    {
                        if (kin_control_idx_ < kin_control_seq_.size())
                        {
                            startNextKinStepLocked(ros::Time::now());
                        }
                        else
                        {
                            publishSimOdom(true);
                            changeFSMExecState(REPLAN_TRAJ);
                        }
                    }
                    break;
                }
                // 仿真模式下沿路径推进odom (planner=2,3由LFPC执行器处理, planner=4由MPC_STEP处理)
                if (simulation_ && planner_ != 3 && planner_ != 4)
                    stepSimMotion();

                Eigen::Vector2d odom_pt(odom_pos_(0), odom_pos_(1));

                double dis2end = (odom_pt - end_pt_).norm();
                double dis2start = (odom_pt - start_pt_).norm();
                const bool path_exhausted =
                    simulation_ && (sim_path_.empty() || sim_path_idx_ >= sim_path_.size());
                if (dis2end <= global_wp_arrival_radius_)
                {
                    have_target_ = false;
                    sim_path_.clear();
                    ROS_WARN("Reach the destination");
                    changeFSMExecState(WAIT_TARGET);
                }
                else if (path_exhausted)
                {
                    changeFSMExecState(REPLAN_TRAJ);
                }
                else if (dis2end < no_replan_thresh_)
                {
                    return;
                }
                else if (dis2start < replan_thresh_)
                {
                    return;
                }
                else
                {
                    changeFSMExecState(REPLAN_TRAJ);
                }
                break;
            }
        }
        return;
    }
    // --------------------------- Collision replan ----------------------------
    void PlannerManager::checkCollisionCallback(const ros::TimerEvent &e)
    {
        // end pos is in Collision,change end pos in 0.5 range
        if (have_target_)
        {
            double dist = collision_->getCollisionDistance(end_pt_);
            if (dist <= 0.2)
            {
                /* try to find a max distance goal around */
                const double dr = 0.5, dtheta = 30;
                double new_x, new_y, new_z, max_dist = -1.0;
                Eigen::Vector3d goal(-1, -1, -1);
                for (double r = dr; r <= 5 * dr + 1e-3; r += dr)
                {
                    for (double theta = -90; theta <= 270; theta += dtheta)
                    {
                        new_x = end_pt_(0) + r * cos(theta / 57.3);
                        new_y = end_pt_(1) + r * sin(theta / 57.3);
                        new_z = 1.0;
                        Eigen::Vector2d new_pt(new_x, new_y);
                        dist = collision_->getCollisionDistance(new_pt);
                        if (dist > max_dist)
                        {
                            /* reset end_pt_ */
                            goal(0) = new_x;
                            goal(1) = new_y;
                            goal(2) = new_z;
                            max_dist = dist;
                        }
                    }
                }
                if (max_dist > 0.2)
                {
                    end_pt_ << goal(0), goal(1);
                    end_state_(0) = goal(0);
                    end_state_(1) = goal(1);
                    have_target_ = true;
                    if (exec_state_ == EXEC_TRAJ)
                    {
                        ROS_WARN("goal near collision,change end");
                        changeFSMExecState(REPLAN_TRAJ);
                    }
                }
                else
                {
                    have_target_ = false;
                    cout << "Goal near collision, stop." << endl;
                    changeFSMExecState(WAIT_TARGET);
                }
            }
        }
        // Collision replan
        if (exec_state_ == EXEC_TRAJ)
        {
            vector<Eigen::Vector3d> list;
            list = kin_finder_->getPath();
            for (size_t i = 0; i < list.size(); i++)
            {
                // Eigen::Vector2d temp(list[i](0), list[i](1));
                // double dist = collision_->getCollisionDistance(temp);
                // if (dist < 0.1)
                Eigen::Vector3d pro_pos = list[i];
                if (collision_->sdf_map_->getInflateOccupancy(pro_pos) == 1)
                {
                    ROS_WARN("current traj in collision.");
                    changeFSMExecState(REPLAN_TRAJ);
                }
            }
        }
        return;
    }

    // ------------------------- helper function -------------------------------------
    void PlannerManager::changeFSMExecState(FSM_STATE new_state)
    {
        string state_str[6] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "EXEC_TRAJ", "REPLAN_TRAJ", "MPC_STEP"};
        // int pre_s = int(exec_state_);
        exec_state_ = new_state;
        // cout << "[now]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
    }
    void PlannerManager::activatePlanner3Route()
    {
        std::lock_guard<std::mutex> lock(dynObsMutex_);
        // Search, route materialization, LFPC initialization and activation all
        // belong to this goal. Queued goals are accepted only after commit.
        if(exec_state_!=GEN_NEW_TRAJ && exec_state_!=REPLAN_TRAJ)return;
        if (measured_guidance_ && !guidanceReadyLocked(ros::Time::now())) return;
        const bool found=callAstarPlan();
#ifdef CANE_MANAGER_INTERLEAVING_TEST
        if(after_initial_search_test_hook_)after_initial_search_test_hook_();
#endif
        if(!found) {
            if(gazebo_sim_) {geometry_msgs::Twist cmd;cmd_vel_pub_.publish(cmd);}
            changeFSMExecState(REPLAN_TRAJ);
            return; // retry next existing FSM cycle, never sleep under this lock
        }
        if(!astar_sando_heatmap_)generateGlobalWaypoints();
        if(global_waypoints_.size()<2) {changeFSMExecState(REPLAN_TRAJ);return;}
        mpcSimInit();
        initial_route_active_=true;
        changeFSMExecState(MPC_STEP);
    }

    bool PlannerManager::callAstarPlan()
    {
        static int num = 0;
        astar_finder_->reset();
        start_pt_(0) = odom_pos_(0);
        start_pt_(1) = odom_pos_(1);
        start_state_(0) = odom_pos_(0);
        start_state_(1) = odom_pos_(1);
        if(planner_==3 && astar_sando_heatmap_) {
            const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(200);
            Astar::GlobalReferenceQuery query;
            query.start=start_pt_;
            query.goal=end_pt_;
            if(!snapshotGlobalReference(query))return false;
            const auto epoch=ros::Time::now();
            populateGlobalReferenceForecastLocked(query,epoch);
            auto result=Astar::evaluateGlobalReference(query,deadline);
            if(auto marker=makeSandoHeatmapMarker(query,std::move(result.heatmap),epoch))
                sando_heatmap_pub_.publish(marker);
            if(result.status!=Astar::RecoveryStatus::FOUND) {
                ROS_WARN_THROTTLE(1., "[SANDO A*] Initial route unavailable (status=%d, %.1f ms)",
                                  int(result.status), 1e3*(query.grid_seconds+result.seconds));
                return false;
            }
            global_waypoints_=std::move(result.path);
            global_wp_idx_=0;
            ROS_INFO("[SANDO A*] Initial route: %zu points, %zu pedestrians, %.1f ms",
                     global_waypoints_.size(),query.obstacles.size(),1e3*(query.grid_seconds+result.seconds));
            publishAstarPath();
            return true;
        }
        num++;
        std::cout << "astar"
                  << "," << num << ",";
        ros::Time time_1 = ros::Time::now();
        bool plan_success = astar_finder_->search(start_pt_, end_pt_);
        ros::Time time_2 = ros::Time::now();
        if (plan_success)
        {
            std::cout << (time_2 - time_1).toSec() << ",";
            // vector<Eigen::Vector2d> list;
            // list = astar_finder_->getPath();
            // double len = getPathLen(list);
            // std::cout << len << ",1" << std::endl;
            if(planner_==3) {global_waypoints_=astar_finder_->getPath();global_wp_idx_=0;}
            publishAstarPath();
        }

        return plan_success;
    }
    bool PlannerManager::callKinodynamicAstarPlan()
    {
        static int num = 0;

        const auto wall_t0 = std::chrono::steady_clock::now();
        kin_finder_->reset();
        kin_finder_->setGoalTolerance(global_wp_arrival_radius_);
        num++;

        Eigen::Vector3d plan_start_state = Eigen::Vector3d::Zero();
        Eigen::Vector3d input = Eigen::Vector3d::Zero();
        Eigen::Vector3d plan_end_state = Eigen::Vector3d::Zero();
        char fixed_next_leg = 0;
        int start_step_num = 0;
        bool starting_from_rest = true;
        double obs_age_sec = 0.0;
        bool obs_valid = true;
        double plan_delay_est_sec = 0.0;

        const ros::Time plan_epoch = ros::Time::now();
        {
            std::lock_guard<std::mutex> lock(dynObsMutex_);
            // 将缓存的动态障碍物信息与观测时效传给 kinodynamic_astar
            kin_finder_->setDynamicObstacles(dynObsPos_, dynObsVel_, dynObsSize_);
            if (kin_use_pedestrians_)
            {
                const double stamp_age = (!plan_epoch.isZero() && !dynObsStamp_.isZero())
                                             ? (plan_epoch - dynObsStamp_).toSec()
                                             : -1.0;
                const double receipt_age = (!plan_epoch.isZero() && !dynObsReceipt_.isZero())
                                               ? (plan_epoch - dynObsReceipt_).toSec()
                                               : -1.0;
                obs_valid = dynObsReceived_ && dynObsFrameValid_ &&
                            !plan_epoch.isZero() && !dynObsStamp_.isZero() &&
                            stamp_age >= 0.0 && receipt_age >= 0.0 &&
                            stamp_age <= kin_pedestrian_max_age_ &&
                            receipt_age <= kin_pedestrian_max_age_;
                obs_age_sec = obs_valid ? stamp_age : -1.0;
            }
            if (kin_finder_->pedestrianPredictionEnabled())
            {
                // Causal latency estimate from the previous completed search (bounded to one step).
                plan_delay_est_sec = std::max(0.0, std::min(0.35, kin_last_search_delay_sec_));
            }
            kin_finder_->setDynamicObstacleTiming(
                obs_age_sec, obs_valid, kin_use_pedestrians_, plan_delay_est_sec);
            if (kin_use_pedestrians_ && !obs_valid)
            {
                const double wall_ms = std::chrono::duration<double, std::milli>(
                                           std::chrono::steady_clock::now() - wall_t0).count();
                std::cout << "[Kin-Astar-Diag] call=" << num
                          << " success=0 status=WAIT_DYNAMIC_OBS"
                          << " wall_ms=" << wall_ms << " sim_ms=0"
                          << " delay_est_ms=" << (plan_delay_est_sec * 1000.0)
                          << " nodes=0 iters=0 obs_age_ms=-1000 obs_valid=0" << std::endl;
                if (kin_lfpc_sim_execution_ && lfpc_model_)
                {
                    clearKinExecutionLocked();
                    publishSimOdom(true);
                }
                return false;
            }
            plan_end_state = end_state_;
            if (kin_lfpc_sim_execution_ && lfpc_model_)
            {
                if (!kin_lfpc_initialized_)
                {
                    lfpc_model_->reset(Eigen::Vector3d(0.0, 0.0, start_state_(2)),
                                       Eigen::Vector3d(odom_pos_(0), odom_pos_(1), 0.0),
                                       LEFT_LEG, 0);
                    kin_lfpc_initialized_ = true;
                }
                const Eigen::Vector3d com = lfpc_model_->getCOMPos();
                const Eigen::Matrix<double, 6, 1> st = lfpc_model_->getState();
                const double vx0 = st(0);
                const double vy0 = st(1);
                const double yaw = st(4);
                start_pt_(0) = com(0);
                start_pt_(1) = com(1);
                start_state_(0) = com(0);
                start_state_(1) = com(1);
                start_state_(2) = yaw;
                odom_pos_ = com;
                plan_start_state = start_state_;
                input << vx0, vy0, yaw;
                start_step_num = lfpc_model_->getStepNum();
                starting_from_rest = (start_step_num == 0 && std::hypot(vx0, vy0) < 1e-6);
                fixed_next_leg = starting_from_rest ? 0 : lfpc_model_->getSupportFeet();
            }
            else
            {
                start_pt_(0) = odom_pos_(0);
                start_pt_(1) = odom_pos_(1);
                start_state_(0) = odom_pos_(0);
                start_state_(1) = odom_pos_(1);
                plan_start_state = start_state_;
                input << 0.0, 0.0, start_state_(2); // vx, vy, theta
            }
        }

        ros::Time time_1 = ros::Time::now();
        cout<<"end_state_: "<<plan_end_state.transpose()<<endl;
        bool plan_success = kin_finder_->search(
            plan_start_state, input, plan_end_state, fixed_next_leg, start_step_num);

        auto fail_stop_kin = [&]() {
            if (kin_lfpc_sim_execution_ && lfpc_model_)
            {
                std::lock_guard<std::mutex> lock(dynObsMutex_);
                clearKinExecutionLocked();
                const Eigen::Vector3d com = lfpc_model_->getCOMPos();
                const double yaw = lfpc_model_->getNextIterState()(2);
                const char next_leg = lfpc_model_->getSupportFeet();
                const char prev_leg = (next_leg == LEFT_LEG) ? RIGHT_LEG : LEFT_LEG;
                lfpc_model_->reset(Eigen::Vector3d(0.0, 0.0, yaw), com, prev_leg, 0);
                odom_pos_ = lfpc_model_->getCOMPos();
                odom_vel_ = Eigen::Vector3d(0.0, 0.0, yaw);
                start_state_(0) = odom_pos_(0);
                start_state_(1) = odom_pos_(1);
                start_state_(2) = yaw;
                publishSimOdom(true);
            }
        };

        if (!plan_success) {
            const double wall_ms = std::chrono::duration<double, std::milli>(
                                       std::chrono::steady_clock::now() - wall_t0).count();
            const double sim_ms = (ros::Time::now() - time_1).toSec() * 1000.0;
            std::cout << "[Kin-Astar-Diag] call=" << num
                      << " success=0 status=" << kin_finder_->getLastSearchStatusName()
                      << " wall_ms=" << wall_ms << " sim_ms=" << sim_ms
                      << " delay_est_ms=" << (plan_delay_est_sec * 1000.0)
                      << " nodes=" << kin_finder_->getLastUsedNodeNum()
                      << " iters=" << kin_finder_->getLastIterNum()
                      << " obs_age_ms=" << (obs_age_sec * 1000.0)
                      << " obs_valid=" << (obs_valid ? 1 : 0) << std::endl;
            if (kin_finder_->humanCaneFootprintEnabled())
            {
                std::cout << "[Kin-Astar-4D] call=" << num
                          << " close_hits=" << kin_finder_->getLast4DCloseHits()
                          << " close_yaw15=" << kin_finder_->getLast4DCloseYaw15()
                          << " close_yaw30=" << kin_finder_->getLast4DCloseYaw30()
                          << " open_hits=" << kin_finder_->getLast4DOpenHits()
                          << " open_yaw15=" << kin_finder_->getLast4DOpenYaw15()
                          << " open_yaw30=" << kin_finder_->getLast4DOpenYaw30() << std::endl;
            }
            ROS_WARN("[Planner Manager]: Kinodynamic A* failed to find a path!");
            fail_stop_kin();
            return false;
        }

        // Update causal search-duration estimate from the real completed search time.
        const double search_sim_sec = std::max(0.0, (ros::Time::now() - plan_epoch).toSec());
        const double search_wall_sec =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_t0).count();

        if (kin_lfpc_sim_execution_ && lfpc_model_)
        {
            const auto controls = kin_finder_->getControlSequence();
            const char first_leg = kin_finder_->getFirstSupportLeg();
            if (controls.empty())
            {
                const double wall_ms = std::chrono::duration<double, std::milli>(
                                           std::chrono::steady_clock::now() - wall_t0).count();
                const double sim_ms = (ros::Time::now() - time_1).toSec() * 1000.0;
                std::cout << "[Kin-Astar-Diag] call=" << num
                          << " success=0 status=EMPTY_CONTROLS"
                          << " wall_ms=" << wall_ms << " sim_ms=" << sim_ms
                          << " delay_est_ms=" << (plan_delay_est_sec * 1000.0)
                          << " nodes=" << kin_finder_->getLastUsedNodeNum()
                          << " iters=" << kin_finder_->getLastIterNum()
                          << " obs_age_ms=" << (obs_age_sec * 1000.0)
                          << " obs_valid=" << (obs_valid ? 1 : 0) << std::endl;
                std::lock_guard<std::mutex> lock(dynObsMutex_);
                clearKinExecutionLocked();
                publishSimOdom(true);
                ROS_WARN("[Planner Manager]: Kinodynamic A* returned an empty control sequence.");
                return false;
            }
            std::lock_guard<std::mutex> lock(dynObsMutex_);
            kin_last_search_delay_sec_ = std::max(0.0, std::min(0.35, std::max(search_sim_sec, search_wall_sec)));

            // Post-search execution-epoch re-validation for WPG-P:
            // re-check the planned first step against the latest fresh observation at actual t_exec.
            const ros::Time exec_epoch = ros::Time::now();
            if (kin_finder_->pedestrianPredictionEnabled() && kin_use_pedestrians_)
            {
                const double exec_stamp_age = (!exec_epoch.isZero() && !dynObsStamp_.isZero())
                                                  ? (exec_epoch - dynObsStamp_).toSec()
                                                  : -1.0;
                const double exec_receipt_age = (!exec_epoch.isZero() && !dynObsReceipt_.isZero())
                                                    ? (exec_epoch - dynObsReceipt_).toSec()
                                                    : -1.0;
                const bool exec_obs_valid = dynObsReceived_ && dynObsFrameValid_ &&
                                            !exec_epoch.isZero() && !dynObsStamp_.isZero() &&
                                            exec_stamp_age >= 0.0 && exec_receipt_age >= 0.0 &&
                                            exec_stamp_age <= kin_pedestrian_max_age_ &&
                                            exec_receipt_age <= kin_pedestrian_max_age_;
                kin_finder_->setDynamicObstacles(dynObsPos_, dynObsVel_, dynObsSize_);
                kin_finder_->setDynamicObstacleTiming(
                    exec_obs_valid ? exec_stamp_age : -1.0, exec_obs_valid, true, 0.0);
                if (!exec_obs_valid || !kin_finder_->validateFirstStepAtExecution(exec_stamp_age))
                {
                    const double wall_ms = std::chrono::duration<double, std::milli>(
                                               std::chrono::steady_clock::now() - wall_t0).count();
                    const double sim_ms = (exec_epoch - time_1).toSec() * 1000.0;
                    std::cout << "[Kin-Astar-Diag] call=" << num
                              << " success=0 status=" << (exec_obs_valid ? "POST_SEARCH_COLLISION" : "POST_SEARCH_STALE_OBS")
                              << " wall_ms=" << wall_ms << " sim_ms=" << sim_ms
                              << " delay_est_ms=" << (plan_delay_est_sec * 1000.0)
                              << " nodes=" << kin_finder_->getLastUsedNodeNum()
                              << " iters=" << kin_finder_->getLastIterNum()
                              << " obs_age_ms=" << (exec_obs_valid ? exec_stamp_age * 1000.0 : -1000.0)
                              << " obs_valid=" << (exec_obs_valid ? 1 : 0) << std::endl;
                    clearKinExecutionLocked();
                    const Eigen::Vector3d com = lfpc_model_->getCOMPos();
                    const double yaw = lfpc_model_->getNextIterState()(2);
                    const char next_leg = lfpc_model_->getSupportFeet();
                    const char prev_leg = (next_leg == LEFT_LEG) ? RIGHT_LEG : LEFT_LEG;
                    lfpc_model_->reset(Eigen::Vector3d(0.0, 0.0, yaw), com, prev_leg, 0);
                    odom_pos_ = lfpc_model_->getCOMPos();
                    odom_vel_ = Eigen::Vector3d(0.0, 0.0, yaw);
                    start_state_(0) = odom_pos_(0);
                    start_state_(1) = odom_pos_(1);
                    start_state_(2) = yaw;
                    publishSimOdom(true);
                    ROS_WARN("[Planner Manager]: WPG-P rejected first step at execution epoch (lag=%.1fms).",
                             (exec_epoch - plan_epoch).toSec() * 1000.0);
                    return false;
                }
            }

            if (starting_from_rest)
            {
                const char prev_leg = (first_leg == LEFT_LEG) ? RIGHT_LEG : LEFT_LEG;
                lfpc_model_->reset(input, lfpc_model_->getCOMPos(), prev_leg, 0);
            }
            kin_control_seq_ = controls;
            kin_control_idx_ = 0;
            kin_first_support_leg_ = first_leg;
            startNextKinStepLocked(exec_epoch);
            publishSimOdom(starting_from_rest);
        }

        // B-spline fitting disabled (not needed for front-end validation)
        displayKinastar();
        publishKinodynamicAstarPath();

        ros::Time time_2 = ros::Time::now();
        const double wall_ms = std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - wall_t0).count();
        const double sim_ms = (time_2 - time_1).toSec() * 1000.0;
        std::cout << "[Kin-Astar-Diag] call=" << num
                  << " success=1 status=" << kin_finder_->getLastSearchStatusName()
                  << " wall_ms=" << wall_ms << " sim_ms=" << sim_ms
                  << " delay_est_ms=" << (plan_delay_est_sec * 1000.0)
                  << " nodes=" << kin_finder_->getLastUsedNodeNum()
                  << " iters=" << kin_finder_->getLastIterNum()
                  << " obs_age_ms=" << (obs_age_sec * 1000.0)
                  << " obs_valid=" << (obs_valid ? 1 : 0) << std::endl;
        if (kin_finder_->humanCaneFootprintEnabled())
        {
            std::cout << "[Kin-Astar-4D] call=" << num
                      << " close_hits=" << kin_finder_->getLast4DCloseHits()
                      << " close_yaw15=" << kin_finder_->getLast4DCloseYaw15()
                      << " close_yaw30=" << kin_finder_->getLast4DCloseYaw30()
                      << " open_hits=" << kin_finder_->getLast4DOpenHits()
                      << " open_yaw15=" << kin_finder_->getLast4DOpenYaw15()
                      << " open_yaw30=" << kin_finder_->getLast4DOpenYaw30() << std::endl;
        }
        if (plan_success)
        {
            std::cout << "kin：" << num << "，usedtime：" <<(time_2 - time_1).toSec() << endl;
        }
        return plan_success;
    }
    // ==================== 通用仿真路径推进 ====================

    void PlannerManager::loadSimPath()
    {
        sim_path_.clear();
        sim_path_idx_ = 0;

        if (planner_ == 1)
        {
            auto path = astar_finder_->getPath();
            for (const auto& p : path)
                sim_path_.push_back(p);
        }
        else if (planner_ == 2)
        {
            auto path = kin_finder_->getPath();  // vector<Eigen::Vector3d>
            for (const auto& p : path)
                sim_path_.push_back(Eigen::Vector2d(p(0), p(1)));
        }
        // planner=3: MPC handles its own odom stepping, no load needed
    }

    void PlannerManager::stepSimMotion()
    {
        if (sim_path_.empty() || sim_path_idx_ >= sim_path_.size())
        {
            nav_msgs::Odometry odom;
            odom.header.frame_id = "world";
            odom.header.stamp = ros::Time::now();
            odom.pose.pose.position.x = odom_pos_(0);
            odom.pose.pose.position.y = odom_pos_(1);
            odom.pose.pose.position.z = 0.0;
            odom.pose.pose.orientation = tf::createQuaternionMsgFromYaw(start_state_(2));
            sim_odom_pub_.publish(odom);
            return;
        }

        double step = sim_speed_ * 0.1;  // 0.1s timer interval
        Eigen::Vector2d cur(odom_pos_(0), odom_pos_(1));
        Eigen::Vector2d prev = cur;

        // Advance along path
        while (step > 0 && sim_path_idx_ < sim_path_.size())
        {
            Eigen::Vector2d wp = sim_path_[sim_path_idx_];
            double dist = (wp - cur).norm();
            if (dist <= step)
            {
                cur = wp;
                step -= dist;
                sim_path_idx_++;
            }
            else
            {
                cur += (wp - cur).normalized() * step;
                step = 0;
            }
        }

        odom_pos_(0) = cur(0);
        odom_pos_(1) = cur(1);

        // Publish generic sim odom for rviz
        nav_msgs::Odometry odom;
        odom.header.frame_id = "world";
        odom.header.stamp = ros::Time::now();
        odom.pose.pose.position.x = cur(0);
        odom.pose.pose.position.y = cur(1);
        odom.pose.pose.position.z = 0.0;
        odom.pose.pose.orientation.w = 1.0;
        double vx = (cur(0) - prev(0)) / 0.1;
        double vy = (cur(1) - prev(1)) / 0.1;
        odom.twist.twist.linear.x = vx;
        odom.twist.twist.linear.y = vy;
        sim_odom_pub_.publish(odom);
    }

    // ==================== 全局路径层 (A* → waypoints) ====================

    void PlannerManager::generateGlobalWaypoints()
    {
        global_waypoints_.clear();
        global_wp_idx_ = 0;

        auto path = astar_finder_->getPath();  // vector<Eigen::Vector2d>
        if (path.size() < 2)
        {
            ROS_WARN("[MPC global] A* path too short; refusing a direct-goal fallback");
            return;
        }

        if (planner_ == 3)
        {
            // Planner 3 uses one authoritative A* polyline for projection,
            // local targets, visualization, and corridor references.
            global_waypoints_ = path;
        }
        else
        {
            global_waypoints_.push_back(path.front());

            // Keep the legacy sparse waypoint adapter for planner 4.
            double accum = 0.0;
            for (size_t i = 1; i < path.size(); ++i)
            {
                Eigen::Vector2d seg = path[i] - path[i - 1];
                double seg_len = seg.norm();
                accum += seg_len;
                if (accum >= global_wp_spacing_)
                {
                    global_waypoints_.push_back(path[i]);
                    accum = 0.0;
                }
            }

            double dist_last_to_end = (end_pt_ - global_waypoints_.back()).norm();
            if (dist_last_to_end > global_wp_spacing_ * 0.3)
                global_waypoints_.push_back(end_pt_);
            else
                global_waypoints_.back() = end_pt_;
        }

        if (planner_ != 3 && global_wp_smoothing_enable_ && global_waypoints_.size() >= 3)
        {
            const size_t before_count = global_waypoints_.size();
            PathSmoother::Config cfg;
            cfg.enable = true;
            cfg.corner_radius = global_wp_smoothing_radius_;
            cfg.min_turn_angle = global_wp_smoothing_min_turn_angle_;
            cfg.samples_per_corner = global_wp_smoothing_samples_;
            auto traversable = [this](double x, double y) {
                return !collision_ || collision_->isTraversable(x, y);
            };
            global_waypoints_ = PathSmoother::smoothCorners(global_waypoints_, cfg, traversable);
            if (global_waypoints_.size() != before_count)
            {
                ROS_INFO("[MPC global] Smoothed waypoints %zu -> %zu (radius=%.2fm)",
                         before_count, global_waypoints_.size(), cfg.corner_radius);
            }
        }

        ROS_INFO("[MPC global] Generated %zu tracking points from %zu A* points%s",
                 global_waypoints_.size(), path.size(),
                 planner_ == 3 ? " (authoritative polyline)" : " (legacy sparse adapter)");

        publishWaypointsList();
    }

    // ==================== 步进式MPC仿真 ====================

    void PlannerManager::mpcSimInit()
    {
        // 重置MPC warm-start
        if (planner_ == 3 && mpc_controller_)
            mpc_controller_->reset();
        else if (planner_ == 4 && kinematic_mppi_controller_)
            kinematic_mppi_controller_->reset();

        // 从里程计设置起点 (startCallback 已写入 start_state_)
        start_pt_(0) = odom_pos_(0);
        start_pt_(1) = odom_pos_(1);
        start_state_(0) = odom_pos_(0);
        start_state_(1) = odom_pos_(1);

        // 初始化LFPC状态
        Eigen::Vector3d init_v_state(0.0, 0.0, start_state_(2)); // vx, vy, theta
        Eigen::Vector3d com_init_pos(odom_pos_(0), odom_pos_(1), 0.0);
        if (planner_ == 3)
            lfpc_model_->reset(init_v_state, com_init_pos, LEFT_LEG, 0);
        if (planner_ == 3) resetHumanResponseLocked(init_v_state.z());

        // Cache the first forward A* point; reanchorWaypoint() selects the
        // actual lookahead target before the first planning step.
        global_wp_idx_ = 0;
        if (global_waypoints_.size() >= 2)
            mpc_sim_goal_ << global_waypoints_[1](0), global_waypoints_[1](1), 0.0;
        else
            mpc_sim_goal_ << end_state_(0), end_state_(1), 0.0;

        // 清空路径缓存
        mpc_com_path_.clear();
        mpc_feet_path_.clear();
        mpc_step_path_.clear();

        // 初始化计数器
        mpc_step_count_ = 0;
        mpc_stuck_steps_ = 0;
        mpc_reached_goal_ = false;
        mpc_stop_active_ = false;
        mpc_stop_recovery_count_ = 0;
        mpc_stop_trigger_reason_ = "OK";
        mpc_interaction_scene_ = SCENE_NONE;
        mpc_interaction_mode_ = MODE_CONTINUE;
        mpc_interaction_debug_ = InteractionDebug();
        mpc_interaction_st_yield_latched_ = false;
        mpc_interaction_st_latched_obs_idx_ = -1;
        last_theta_ = start_state_(2);
        last_com_pos_ = com_init_pos.head(2);

        // 更新odom初始位置
        if (!measured_guidance_) odom_pos_ = com_init_pos;
        if(timed_sim_execution_)odom_vel_=init_v_state;
    }

    // 正交投影 + 动态截断：找到路径上最近投影点，重锚定索引，前向截断 L 距离
    void PlannerManager::reanchorWaypoint(const Eigen::Vector2d& robot_pos)
    {
        if (global_waypoints_.size() < 2) return;

        size_t old_idx = global_wp_idx_;

        // Step 1: 遍历所有线段，找到全局最近投影点
        if (global_wp_idx_ + 1 >= global_waypoints_.size())
        {
            mpc_sim_goal_ << end_pt_(0), end_pt_(1), 0.0;
            return;
        }

        // Search only from the current anchor forward. Searching old segments
        // can produce a projection behind the robot while the index is clamped
        // forward, which makes the MPC chase a backward local target.
        double best_dist = std::numeric_limits<double>::max();
        size_t best_seg = global_wp_idx_;
        Eigen::Vector2d best_proj = global_waypoints_[global_wp_idx_];

        for (size_t i = global_wp_idx_; i + 1 < global_waypoints_.size(); ++i)
        {
            const Eigen::Vector2d& a = global_waypoints_[i];
            const Eigen::Vector2d& b = global_waypoints_[i + 1];
            Eigen::Vector2d ab = b - a;
            double seg_len_sq = ab.squaredNorm();
            if (seg_len_sq < 1e-9) continue;

            double t = (robot_pos - a).dot(ab) / seg_len_sq;
            t = std::max(0.0, std::min(1.0, t));  // clamp to segment
            Eigen::Vector2d proj = a + t * ab;
            double dist = (robot_pos - proj).squaredNorm();
            if (dist < best_dist)
            {
                best_dist = dist;
                best_seg = i;
                best_proj = proj;
            }
        }

        // Step 2: 重锚定索引，只进不退
        global_wp_idx_ = std::max(global_wp_idx_, best_seg);

        // Step 3: 从投影点出发，沿路径向前截断 L 距离
        double accum = 0.0;
        Eigen::Vector2d target = best_proj;

        // 第一条线段从投影点到 W_{idx+1}，而非从 W_{idx} 开始
        {
            Eigen::Vector2d first_seg = global_waypoints_[global_wp_idx_ + 1] - best_proj;
            double first_len = first_seg.norm();
            if (first_len >= lookahead_dist_)
            {
                target = best_proj + (lookahead_dist_ / first_len) * first_seg;
                accum = lookahead_dist_;
            }
            else
            {
                accum = first_len;
                target = global_waypoints_[global_wp_idx_ + 1];
            }
        }

        // 后续完整线段
        for (size_t i = global_wp_idx_ + 1; i + 1 < global_waypoints_.size() && accum < lookahead_dist_; ++i)
        {
            Eigen::Vector2d seg = global_waypoints_[i + 1] - global_waypoints_[i];
            double seg_len = seg.norm();
            if (seg_len < 1e-6) continue;

            if (accum + seg_len >= lookahead_dist_)
            {
                double remain = lookahead_dist_ - accum;
                target = global_waypoints_[i] + (remain / seg_len) * seg;
                accum = lookahead_dist_;
                break;
            }
            accum += seg_len;
            target = global_waypoints_[i + 1];
        }

        // 剩余路径不足 lookahead，直接瞄准终点
        if (accum < lookahead_dist_)
            target = end_pt_;

        mpc_sim_goal_ << target(0), target(1), 0.0;

        if (global_wp_idx_ != old_idx)
        {
            mpc_stuck_steps_ = 0;
            ROS_INFO("[MPC] Reanchored wp_idx %zu -> %zu, target (%.2f, %.2f)",
                     old_idx, global_wp_idx_, target(0), target(1));
        }
    }

    bool PlannerManager::mpcSimStep()
    {
        if (planner_ == 4)
            return kinematicMppiSimStep();

        const auto transaction_started=std::chrono::steady_clock::now();
        const double entry_ros=ros::Time::now().toSec();
        // Scope-local message survives unlock; no shared diagnostic reads afterward.
        struct PublishTransaction {
            ros::Publisher publisher;
            std_msgs::Float64MultiArray message;
            std::chrono::steady_clock::time_point started;
            double ros_started;
            ~PublishTransaction() {
                if(message.data.empty())return;
                message.data[19]=std::chrono::duration<double>(std::chrono::steady_clock::now()-started).count();
                message.data[20]=ros::Time::now().toSec()-ros_started;
                if(publisher)publisher.publish(message);
            }
        } diagnostic{transaction_diag_pub_,{},transaction_started,entry_ros};
        // Serialize goal/path reads as well as recovery with accepted observations.
        std::unique_lock<std::mutex> execution_lock(dynObsMutex_);
        const ros::Time schedule_epoch=ros::Time::now();
        transaction_diag_.fill(std::numeric_limits<double>::quiet_NaN());
        transaction_diag_[0]=1.;transaction_diag_[1]=entry_ros;
        transaction_diag_[2]=std::chrono::duration<double>(transaction_started.time_since_epoch()).count();
        transaction_diag_[3]=entry_ros-last_transaction_ros_;
        if(std::isfinite(last_transaction_ros_))transaction_diag_[4]=std::chrono::duration<double>(transaction_started-last_transaction_steady_).count();
        last_transaction_ros_=entry_ros;last_transaction_steady_=transaction_started;
        transaction_diag_[5]=pedestrians_enabled_?1.:0.;
        transaction_diag_[6]=pedestrian_generation_;
        if(pedestrians_enabled_ && !pedestrian_receipt_.isZero()) {
            transaction_diag_[7]=pedestrian_header_.stamp.toSec();transaction_diag_[8]=pedestrian_receipt_.toSec();
            transaction_diag_[9]=entry_ros-transaction_diag_[7];transaction_diag_[10]=entry_ros-transaction_diag_[8];
            transaction_diag_[11]=pedestrian_callback_wait_seconds_;
            transaction_diag_[29]=pedestrian_observations_.size();transaction_diag_[30]=pedestrian_frame_valid_?1.:0.;
        }
        transaction_diag_[12]=std::chrono::duration<double>(std::chrono::steady_clock::now()-transaction_started).count();
        transaction_diag_[21]=1.; // no integration unless explicitly recorded below
        std_msgs::MultiArrayDimension schema;
        schema.label="planner3_transaction_v1;seconds;source_frame="+(pedestrians_enabled_?pedestrian_header_.frame_id:std::string("DISABLED"));
        schema.size=schema.stride=33;diagnostic.message.layout.dim.push_back(schema);
        auto capture_diagnostic=[&] {
            transaction_diag_[18]=std::chrono::duration<double>(std::chrono::steady_clock::now()-transaction_started).count();
            diagnostic.message.data.assign(transaction_diag_.begin(),transaction_diag_.end());
        };
        struct CaptureOnReturn {decltype(capture_diagnostic)& capture;bool active=true;~CaptureOnReturn(){if(active)capture();}} capture_guard{capture_diagnostic};
        if(!initial_route_active_)return false; // a newly accepted goal requires its own initial search
        // 从缓存获取动态障碍物
        Eigen::Vector3d current_com = lfpc_model_->getCOMPos();
        if (measured_guidance_) {
            if (!guidanceReadyLocked(schedule_epoch)) {
                publishHeadingLocked(false);
                return false;
            }
            // Independent nominal rollout at every observation. No step counter,
            // foot alternation or accumulated predicted displacement on the plant.
            lfpc_model_->reset(Eigen::Vector3d(0., 0., start_state_(2)),
                               Eigen::Vector3d(odom_pos_.x(), odom_pos_.y(), 0.), LEFT_LEG, 0);
            current_com = lfpc_model_->getCOMPos();
            mpc_controller_->resetWarmStart("MEASURED_ROOT");
        }
        if (gazebo_sim_)
        {
            Eigen::Vector3d actual_com(odom_pos_(0), odom_pos_(1), 0.0);
            const double model_err = (current_com.head(2) - actual_com.head(2)).norm();
            if (model_err > 0.3)
            {
                ROS_WARN_THROTTLE(1.0,
                                  "[MPC] Syncing LFPC model to localization, drift=%.2fm",
                                  model_err);
                mpc_controller_->resetWarmStart("LOCALIZATION_DRIFT");
            }

            // Gazebo/localization is the ground truth for the next MPC cycle.
            // Keep the LFPC phase, but re-anchor its CoM/yaw to the real robot pose
            // so the visual MPC path cannot run ahead of the physical cane.
            char support = lfpc_model_->getSupportFeet();
            char reset_arg = (support == LEFT_LEG) ? RIGHT_LEG : LEFT_LEG;
            Eigen::Vector3d init_v_state(0.0, 0.0, start_state_(2));
            lfpc_model_->reset(init_v_state, actual_com, reset_arg, lfpc_model_->getStepNum());
            current_com = lfpc_model_->getCOMPos();
        }
        if(timed_sim_execution_ && execution_active_) {
            Eigen::Vector3d pose=current_com;pose.z()=lfpc_model_->getNextIterState()(2);
            // Refresh source geometry for spatial global guidance. Execution has
            // its own admitted corridor, rebuilt when the selected map changes.
            updateAndPublishConvexCorridorLocked(pose);
            if(!pedestrians_enabled_ || pedestrianDataValid(ros::Time::now())) {
                std::vector<Eigen::Vector2d> unused;
                refreshGlobalRouteLocked(pose,unused,schedule_epoch,false);
            }
            updateCorridorPreviewLocked(pose,true,schedule_epoch);
            return false;
        }
        if (measured_guidance_) {
            // No foot sensor. Retain a bounded trace of distinct measured poses
            // even when the user stays at a goal or pauses for several minutes.
            if (mpc_com_path_.empty() ||
                (current_com - mpc_com_path_.back()).head<2>().norm() >= .02) {
                if (mpc_com_path_.size() >= 2000) {
                    mpc_com_path_.erase(mpc_com_path_.begin());
                    mpc_step_path_.erase(mpc_step_path_.begin());
                }
                mpc_com_path_.push_back(current_com);
                mpc_step_path_.push_back(current_com);
            }
        } else {
            const auto foot_pos = lfpc_model_->getFootPosition();
            mpc_com_path_.push_back(current_com);
            mpc_feet_path_.push_back(Eigen::Vector3d(foot_pos(0), foot_pos(1), 0.0));
        }

        // 正交投影重锚定 + 前向截断
        reanchorWaypoint(current_com.head(2));

        // 检查是否到达最终目标
        double dist_to_final = (current_com.head(2) - end_pt_).norm();
        // 只在物理上靠近最终目标时才宣布到达
        if (dist_to_final < global_wp_arrival_radius_)
        {
            publishHeadingLocked(false);
            mpc_controller_->clearTimedPedestrians();
            publishTimedCollisionLocked(ros::Time::now(), false);
            publishSelectedFootstepsLocked(ros::Time::now(), false);
            mpc_reached_goal_ = true;
            mpc_stop_active_ = false;
            mpc_stop_recovery_count_ = 0;
            mpc_stop_trigger_reason_ = "OK";
            if(human_response_enabled_) {
                human_response_.reset(lfpc_model_->getNextIterState().z());
                publishHumanResponseLocked("OK");
            }
            if (simulation_ && !gazebo_sim_) publishSimOdom(true);
            ROS_WARN("[MPC] Reached final goal at (%.2f, %.2f), %d steps",
                     current_com(0), current_com(1), mpc_step_count_);
            if (gazebo_sim_)
            {
                geometry_msgs::Twist cmd;
                cmd_vel_pub_.publish(cmd);  // zero stop
            }
            return true;
        }

        // 卡住检测：基于实际位移而非 waypoint 索引切换
        // (waypoint 间距可能较大，索引不变但机器人仍在前进)
        double moved = (current_com.head(2) - last_com_pos_).norm();
        const double progress_eps = gazebo_sim_ ? 0.01 : 0.03;
        if (measured_guidance_ || moved > progress_eps)
            mpc_stuck_steps_ = 0;
        else
            mpc_stuck_steps_++;
        last_com_pos_ = current_com.head(2);

        if (mpc_stuck_steps_ > STUCK_THRESHOLD)
        {
            mpc_controller_->clearTimedPedestrians();
            publishTimedCollisionLocked(ros::Time::now(), false);
            publishSelectedFootstepsLocked(ros::Time::now(), false);
            ROS_WARN("[MPC] Stuck for %d steps, triggering replan", STUCK_THRESHOLD);
            mpc_reached_goal_ = false;
            mpc_stop_active_ = false;
            mpc_stop_recovery_count_ = 0;
            mpc_stop_trigger_reason_ = "OK";
            if (gazebo_sim_) { geometry_msgs::Twist cmd; cmd_vel_pub_.publish(cmd); }
            return true;
        }

        // MPC规划一步
        // Bind spatial and time-synchronized geometry to one observation transaction.
        // No replacement gap during MPPI optimization or execution authorization.
        // Waiting callbacks are ordered after commit, not checked by this cycle.
        PedestrianFrameToken captured_frame;
        std::vector<Eigen::Vector2d> pending_route;
        std::unique_ptr<GlobalRouteResult> popped_candidate;
        Eigen::Vector3d corridor_pose=current_com;corridor_pose.z()=lfpc_model_->getNextIterState()(2);
        ConvexCorridor::Result convex_corridor_result;
        CorridorPreview planning_preview;
        Eigen::Vector3d control=Eigen::Vector3d::Zero();
        ros::Time prediction_epoch;
        double total_firi_seconds=std::numeric_limits<double>::quiet_NaN(),total_mppi_seconds=0.,candidate_search_seconds=0.;
        std::string rejected_candidate;
        ConvexCorridor::Polygon observed_reference;
        const auto route_checks_started=std::chrono::steady_clock::now();
        astar_switch_diag_.active = false;
        for(int attempt=0;attempt<2;++attempt) {
            double original_budget=0.;
            if(attempt==1) {
                auto config=convex_corridor_->getConfig();original_budget=config.max_seconds;
                config.max_seconds-=std::chrono::duration<double>(std::chrono::steady_clock::now()-route_checks_started).count();
                if(config.max_seconds<=0.) {
                    break;
                }
                convex_corridor_->setConfig(config);
            }
            transaction_diag_[13]=std::numeric_limits<double>::quiet_NaN();
            convex_corridor_result=updateAndPublishConvexCorridorLocked(corridor_pose,&captured_frame,
                attempt==0?&pending_route:nullptr,schedule_epoch,
                mpc_timed_corridor_enabled_?&planning_preview.timed:nullptr,
                sim_local_observation_?&observed_reference:nullptr,
                attempt==0?&popped_candidate:nullptr);
            if(attempt==1) {
                auto config=convex_corridor_->getConfig();config.max_seconds=original_budget;convex_corridor_->setConfig(config);
            }
            if(std::isfinite(transaction_diag_[13]))
                total_firi_seconds=(std::isfinite(total_firi_seconds)?total_firi_seconds:0.)+transaction_diag_[13];
            if(convex_corridor_ && convex_corridor_result.feasible) {
                mpc_controller_->setConvexCorridor(convex_corridor_result.segments);
                if(mpc_timed_corridor_enabled_) {
                    mpc_controller_->setTimedCorridor(planning_preview.timed);
                    mpc_controller_->setTimedGoalSection(planning_preview.timed,
                                                        lookahead_dist_,end_pt_,global_wp_arrival_radius_,
                                                        !mpc_timed_goal_section_enabled_);
                }
            } else mpc_controller_->clearConvexCorridor();
            prediction_epoch=mpc_timed_corridor_enabled_?corridor_geometry_epoch_:ros::Time::now();
            std::vector<TimedPedestrianCollision::Obstacle> timed_obstacles;
            if(pedestrians_enabled_ && convex_corridor_result.feasible)
                for(size_t i=0;i<pedestrian_geometry_.size();++i)
                    timed_obstacles.push_back({pedestrian_geometry_[i].hull,pedestrian_observations_[i].velocity,
                                               pedestrian_observations_[i].position});
            if(!mpc_controller_->setTimedPedestrians(timed_obstacles,
                    pedestrians_enabled_?(prediction_epoch-captured_frame.stamp).toSec():0.)) {
                convex_corridor_result=ConvexCorridor::Result();
                convex_corridor_result.failure_reason=ConvexCorridor::FailureReason::DYNAMIC_DATA_INVALID;
                mpc_controller_->clearConvexCorridor();publishConvexCorridorLocked(convex_corridor_result);
            }
            const auto mppi_started=std::chrono::steady_clock::now();
            Eigen::Vector3d planning_goal=mpc_sim_goal_;
            if (!observed_reference.empty() || !pending_route.empty()) {
                const auto& reference = observed_reference.empty() ? pending_route : observed_reference;
                const auto target=ConvexCorridor::referencePath(reference,0,current_com.head<2>(),lookahead_dist_);
                if (!target.empty()) planning_goal=Eigen::Vector3d(target.back().x(),target.back().y(),0.);
            }
            // An existing shifted sequence is only a proposal. plan() evaluates
            // it against the new corridor and goal before committing any step.
            mpc_controller_->clearSecondaryReferenceSeed();
            if (!pending_route.empty() && !mpc_keep_warm_start_on_replan_)
                mpc_controller_->resetWarmStart("NEW_REFERENCE");
            std::vector<Eigen::Vector2d> seed_reference;
            if (convex_corridor_result.feasible) {
                seed_reference = !observed_reference.empty() ? std::move(observed_reference) :
                    ConvexCorridor::referencePath(pending_route.empty()?global_waypoints_:pending_route,
                        pending_route.empty()?global_wp_idx_:0,current_com.head<2>(),corridor_planning_length_);
                static const bool loop_diag = (std::getenv("CANE_MPPI_LOOP_DIAG") != nullptr &&
                                               std::string(std::getenv("CANE_MPPI_LOOP_DIAG")) == "1");
                if (loop_diag) {
                    auto fmt_pts = [](const std::vector<Eigen::Vector2d>& pts, size_t start, size_t max_n) {
                        std::ostringstream o; o << std::fixed << std::setprecision(2) << "[";
                        for (size_t i = start, c = 0; i < pts.size() && c < max_n; ++i, ++c) {
                            if (c) o << ",";
                            o << "[" << pts[i].x() << "," << pts[i].y() << "]";
                        }
                        o << "]"; return o.str();
                    };
                    const double gb_deg = std::atan2(end_pt_.y() - current_com.y(), end_pt_.x() - current_com.x()) * 180.0 / M_PI;
                    ROS_INFO("[LOOP_DIAG_REF] {\"attempt\":%d,\"pos\":[%.3f,%.3f],\"yaw\":%.2f,\"goal_b\":%.2f,"
                             "\"has_pending\":%d,\"wp_idx\":%zu,\"ret_n\":%zu,\"pend_n\":%zu,\"seed_n\":%zu,"
                             "\"ret\":%s,\"pend\":%s,\"seed\":%s}",
                             attempt, current_com.x(), current_com.y(), lfpc_model_->getNextIterState()(2) * 180.0 / M_PI, gb_deg,
                             pending_route.empty() ? 0 : 1, static_cast<size_t>(global_wp_idx_), global_waypoints_.size(), pending_route.size(), seed_reference.size(),
                             fmt_pts(global_waypoints_, static_cast<size_t>(global_wp_idx_), 10).c_str(),
                             fmt_pts(pending_route, 0, 12).c_str(),
                             fmt_pts(seed_reference, 0, 16).c_str());
                }
                if (!pending_route.empty() && mpc_controller_->hasWarmStart() &&
                    mpc_controller_->dualCenterSamplingEnabled()) {
                    mpc_controller_->setSecondaryReferenceSeed(*lfpc_model_, seed_reference);
                } else {
                    mpc_controller_->seedReference(*lfpc_model_, seed_reference);
                }
            }
            std::unique_ptr<plan_manage::MppiReplayInput> snapshot;
            // The existing replay message carries a single spatial corridor.
            if (!mpc_timed_corridor_enabled_ && mppi_replay_pub_ && mppi_replay_pub_.getNumSubscribers() && convex_corridor_result.feasible) {
                snapshot = std::make_unique<plan_manage::MppiReplayInput>();
                MppiReplayAccess::captureSampler(*mpc_controller_, *snapshot);
            }
            control=mpc_controller_->plan(lfpc_model_,planning_goal,&end_pt_,global_wp_arrival_radius_);
            if (attempt == 0 && astar_switch_diag_.active) {
                const auto d0 = mpc_controller_->getDebugMetrics();
                astar_switch_diag_.attempt0_corr_ok = convex_corridor_result.feasible;
                astar_switch_diag_.attempt0_mppi_ok = mpc_controller_->lastPlanValid();
                astar_switch_diag_.attempt0_valid_samples = d0.valid_trajectory_count;
                astar_switch_diag_.attempt0_valid_ratio = d0.valid_sample_ratio;
            }
            if (snapshot) publishReplayInput(mppi_replay_pub_, *snapshot, *lfpc_model_, *mpc_controller_,
                prediction_epoch, planning_goal, end_pt_, global_wp_arrival_radius_, seed_reference, convex_corridor_result.segments);
            total_mppi_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-mppi_started).count();
            if (convex_corridor_result.feasible && collision_->getStaticMapRevision()!=corridor_map_revision_) {
                convex_corridor_result=ConvexCorridor::Result();
                convex_corridor_result.failure_reason=ConvexCorridor::FailureReason::MAP_CHANGED;
                planning_preview.timed.layers.clear();
                mpc_controller_->clearConvexCorridor();publishConvexCorridorLocked(convex_corridor_result);
            }
            if(pending_route.empty() || (convex_corridor_result.feasible && mpc_controller_->lastPlanValid()) ||
               convex_corridor_result.failure_reason==ConvexCorridor::FailureReason::DYNAMIC_DATA_INVALID ||
               convex_corridor_result.failure_reason==ConvexCorridor::FailureReason::MAP_CHANGED)break;
            rejected_candidate=convex_corridor_result.feasible?"MPPI_REJECTED":"REBUILD_FAILED";
            candidate_search_seconds=global_replan_seconds_;
            ROS_INFO_THROTTLE(1.,"[MPC global] Candidate rejected: %s; rechecking retained route",
                rejected_candidate.c_str());
            // Reject the candidate, then rebuild and optimize the RETAINED
            // route using this current observation. Never reuse old geometry,
            // controls or plant state, and never schedule another search here.
            pending_route.clear();popped_candidate.reset();mpc_controller_->resetWarmStart("CANDIDATE_REJECTED");
        }
        if(!rejected_candidate.empty()) {
            global_replan_seconds_=candidate_search_seconds;
            global_replan_reason_=convex_corridor_result.feasible && mpc_controller_->lastPlanValid()?
                "RETAINED_AFTER_"+rejected_candidate:rejected_candidate;
            publishConvexCorridorLocked(convex_corridor_result);
        }
        transaction_diag_[13]=total_firi_seconds;transaction_diag_[16]=total_mppi_seconds;
        const PedestrianFrameToken planned_frame=captured_frame;
#ifdef CANE_MANAGER_INTERLEAVING_TEST
        if (after_mppi_test_hook_) after_mppi_test_hook_();
#endif
        // Original snapshot must still be fresh even though replacement is queued.
        const auto authorization_started=std::chrono::steady_clock::now();
        if(convex_corridor_result.feasible && collision_->getStaticMapRevision()!=corridor_map_revision_) {
            convex_corridor_result=ConvexCorridor::Result();
            convex_corridor_result.failure_reason=ConvexCorridor::FailureReason::MAP_CHANGED;
            planning_preview.timed.layers.clear();
            mpc_controller_->clearConvexCorridor();publishConvexCorridorLocked(convex_corridor_result);
        }
        const ros::Time execution_epoch = ros::Time::now();
        if (!authorizePedestrianFrameLocked(planned_frame, execution_epoch)) {
            convex_corridor_result=ConvexCorridor::Result();
            convex_corridor_result.failure_reason=ConvexCorridor::FailureReason::DYNAMIC_DATA_INVALID;
            mpc_controller_->clearConvexCorridor();
            clearPedestrianMarkersLocked();
            publishConvexCorridorLocked(convex_corridor_result);
        }
        transaction_diag_[31]=static_cast<double>(convex_corridor_result.failure_reason);
        bool timed_execution_blocked = false;
        bool recovery_overlap = false;
        if (convex_corridor_result.feasible && mpc_controller_->lastPlanValid()) {
            timed_execution_blocked = !mpc_controller_->revalidateTimedPath(
                pedestrians_enabled_ ? (execution_epoch-planned_frame.stamp).toSec() : 0.,
                mpc_stop_active_ ? MpcController::AdmissionMode::StopRecovery : MpcController::AdmissionMode::Walking);
            const auto& hit = mpc_controller_->collisionWitness();
            // A predicted overlap resets the STOP recovery streak.
            recovery_overlap = mpc_stop_active_ && hit.valid;
            if(hit.valid) {
                ROS_WARN_THROTTLE(.5,"[MPC admission] TIMED_EXECUTION_COLLISION future=%.3f s",
                                  hit.future_time);
            }
            if(!mpc_timed_corridor_enabled_)prediction_epoch=execution_epoch;
        }
        const bool corridor_ok = convex_corridor_result.feasible;
        const bool plan_valid = corridor_ok && !timed_execution_blocked && mpc_controller_->lastPlanValid();
        const bool no_feasible_trajectory = corridor_ok && !timed_execution_blocked && !mpc_controller_->lastPlanValid();
        const double first_step_turn_deg = plan_valid ? std::abs(control.z()) * 180.0 / M_PI : 0.0;
        const bool time_layer_blocked = plan_valid && !mpc_controller_->nextStepsFitTimeLayers();
        const bool plan_safe_to_walk = plan_valid && !time_layer_blocked && !recovery_overlap;

        bool stop_recovery_holding = false;
        std::string stop_reason = "OK";
        if (time_layer_blocked || no_feasible_trajectory) {
            stop_reason = time_layer_blocked ? "TIME_LAYER_INFEASIBLE" :
                (mpc_timed_corridor_enabled_ ? "NO_FEASIBLE_TIMED_TRAJECTORY" : "NO_FEASIBLE_TRAJECTORY");
            mpc_stop_active_ = true;
            mpc_stop_recovery_count_ = 0;
            mpc_stop_trigger_reason_ = stop_reason;
        } else if (!corridor_ok || timed_execution_blocked) {
            if (mpc_stop_active_) {
                mpc_stop_recovery_count_ = 0;
                stop_reason = mpc_stop_trigger_reason_;
            }
        } else if (recovery_overlap) {
            mpc_stop_recovery_count_ = 0;
            stop_reason = "STOP_RECOVERY_OVERLAP";
        } else if (mpc_stop_active_) {
            ++mpc_stop_recovery_count_;
            const int required_recovery = std::max(1, mpc_stop_recovery_cycles_);
            if (mpc_stop_recovery_count_ >= required_recovery) {
                mpc_stop_active_ = false;
                mpc_stop_recovery_count_ = 0;
                mpc_stop_trigger_reason_ = "OK";
            } else {
                stop_recovery_holding = true;
                stop_reason = "STOP_RECOVERY_WAIT";
            }
        }
        const bool stop_advice = stop_reason != "OK";
        const bool refreshed = !pending_route.empty() && plan_safe_to_walk;
        if(!pending_route.empty() && !refreshed) {
            if(convex_corridor_result.failure_reason==ConvexCorridor::FailureReason::MAP_CHANGED &&
               popped_candidate && popped_candidate->revision==global_route_revision_ &&
               popped_candidate->dynamic==pedestrians_enabled_) {
                if(!global_route_ready_) {
                    const size_t retained_pts = popped_candidate->search.path.size();
                    global_route_ready_ = std::move(popped_candidate);
                    global_replan_reason_ = "DEFERRED_MAP_CHANGED";
                    ROS_INFO("[MPC global] Retained uncommitted A* candidate after MAP_CHANGED (%zu pts) for next cycle",
                             retained_pts);
                }
            } else if(time_layer_blocked || recovery_overlap)global_replan_reason_=stop_reason;
            else if(timed_execution_blocked)global_replan_reason_="EXECUTION_REJECTED";
            else if(convex_corridor_result.failure_reason==ConvexCorridor::FailureReason::DYNAMIC_DATA_INVALID)
                global_replan_reason_="EXPIRED";
        }
        transaction_diag_[17]=std::chrono::duration<double>(std::chrono::steady_clock::now()-authorization_started).count();
        Eigen::Vector3d new_com = current_com;
        bool response_execution_blocked=false;
        if(refreshed) {
            global_waypoints_=std::move(pending_route);global_wp_idx_=0;++corridor_preview_revision_;
            reanchorWaypoint(current_com.head<2>());global_replan_reason_="SUCCESS";
        }
        if (!measured_guidance_ && plan_safe_to_walk && !stop_recovery_holding) {
            // Admit lightweight execution, or integrate the other plant adapter,
            // immediately after authorization and before debug/visual output.
            const auto integration_started=std::chrono::steady_clock::now();
            if(timed_sim_execution_) {
                execution_root_.copyState(*lfpc_model_);execution_control_=control;
                execution_phase_=0.;execution_clock_=ros::Time::now();
                execution_corridor_=convex_corridor_result;execution_active_=true;
                execution_map_revision_=corridor_map_revision_;
                execution_rebuild_corridor_=false;
                if(human_response_enabled_) {
                    // Cues are absolute headings, issued after nominal planning.
                    // A pending cue holds the previous heading while walking.
                    if(!human_response_.command(execution_clock_.toSec(),corridor_pose.z(),control.z(),execution_control_.z())) {
                        execution_stop_reason_="HUMAN_RESPONSE_CLOCK_INVALID";
                        human_response_.reset(corridor_pose.z());
                        response_execution_blocked=true;
                    } else {
                        execution_rebuild_corridor_=std::abs(execution_control_.z()-control.z())>1e-9;
                        // Certify the actual delayed action before publishing OK;
                        // this shares the executor's corridor and timed checks.
                        response_execution_blocked=!advanceExecutionLocked(execution_clock_,true);
                    }
                    if(response_execution_blocked)execution_active_=false;
                }
            } else {
                lfpc_model_->SetCtrlParams(control);
                lfpc_model_->updateOneStep();
                const auto step_path = lfpc_model_->getStepCOMPath();
                for (const auto& pt : step_path) mpc_step_path_.push_back(pt);
                lfpc_model_->prepareNextStep();new_com=lfpc_model_->getCOMPos();
                transaction_diag_[21]=0.;
            }
            transaction_diag_[32]=std::chrono::duration<double>(std::chrono::steady_clock::now()-integration_started).count();
        }
        if(global_replan_reason_!="NOT_NEEDED")publishConvexCorridorLocked(convex_corridor_result);
        if(refreshed) {
            ROS_INFO("[MPC route_accepted] t=%.4f pts=%zu search_ms=%.2f heat_ms=%.3f",
                execution_epoch.toSec(), global_waypoints_.size(), global_replan_seconds_*1000.,
                global_replan_heatmap_seconds_*1000.);
            ROS_INFO_THROTTLE(.5,"[MPC global] Accepted periodic full A* route: %zu points, search %.1f ms",
                global_waypoints_.size(),global_replan_seconds_*1000.);
            publishAstarPath();publishWaypointsList();publishCurrentWaypoint();
        }
        if (astar_switch_diag_.active) {
            const auto& d = astar_switch_diag_;
            const double eta = (d.old_eval.valid && d.new_eval.valid && d.old_eval.total_cost > 1e-9)
                ? (d.old_eval.total_cost - d.new_eval.total_cost) / d.old_eval.total_cost : 0.0;
            ROS_INFO("[ASTAR_SWITCH_DIAG] {\"seq\":%llu,\"t\":%.4f,\"pos\":[%.3f,%.3f],\"yaw\":%.2f,"
                     "\"old_len\":%.3f,\"new_len\":%.3f,\"old_conn\":%.3f,\"new_conn\":%.3f,"
                     "\"old_heat\":%.3f,\"new_heat\":%.3f,\"old_tot\":%.3f,\"new_tot\":%.3f,\"eta\":%.5f,"
                     "\"ang_on_08\":%.2f,\"ang_oy_08\":%.2f,\"ang_ny_08\":%.2f,"
                     "\"ang_on_12\":%.2f,\"ang_oy_12\":%.2f,\"ang_ny_12\":%.2f,"
                     "\"old_astar_ok\":%d,\"old_astar_rsn\":\"%s\",\"new_astar_ok\":%d,"
                     "\"old_corr_ok\":%d,\"old_corr_rsn\":\"%s\","
                     "\"att0_corr\":%d,\"att0_mppi\":%d,\"att0_val\":%d,\"att0_vrat\":%.4f,"
                     "\"accepted\":%d,\"reason\":\"%s\"}",
                     static_cast<unsigned long long>(d.seq), d.stamp_s, d.pos.x(), d.pos.y(), d.yaw_deg,
                     d.old_eval.length_cost, d.new_eval.length_cost, d.old_eval.connector_length, d.new_eval.connector_length,
                     d.old_eval.heat_cost, d.new_eval.heat_cost, d.old_eval.total_cost, d.new_eval.total_cost, eta,
                     d.ang_old_new_08, d.ang_old_yaw_08, d.ang_new_yaw_08,
                     d.ang_old_new_12, d.ang_old_yaw_12, d.ang_new_yaw_12,
                     d.old_eval.feasible ? 1 : 0, d.old_eval.infeasible_reason.c_str(), d.new_eval.feasible ? 1 : 0,
                     d.old_corr_feasible ? 1 : 0, d.old_corr_reason.c_str(),
                     d.attempt0_corr_ok ? 1 : 0, d.attempt0_mppi_ok ? 1 : 0, d.attempt0_valid_samples, d.attempt0_valid_ratio,
                     refreshed ? 1 : 0, global_replan_reason_.c_str());
            astar_switch_diag_.active = false;
        }
        if (mpc_debug_enable_)
        {
            const auto dbg = mpc_controller_->getDebugMetrics();
            std_msgs::Float64MultiArray metrics;
            metrics.data.reserve(30);
            // Preserve positions 0-25; index 5 now counts timed SAT rejects.
            // Distance/CPA metrics remain unavailable: SAT is an intersection test.
            std_msgs::MultiArrayDimension mode;
            mode.label = "planner3_lfpc_mppi_v1;1=valid_sample_ratio,6=model_invalid,7=sampled_sequences,12=convex_corridor_rejects,16=valid_sampled_sequences;19=spatial_only,20=weighted_checked,21=weighted_fallback,22=executed_cost;23=pedestrian_source_enabled,24=active_corridor_feasible,25=corridor_failure_reason;26=timed_active,27=timed_checks,28=execution_checked,29=execution_safe";
            mode.size = 30;
            mode.stride = 30;
            metrics.layout.dim.push_back(mode);
            metrics.data.push_back(dbg.plan_time_ms);
            metrics.data.push_back(dbg.valid_sample_ratio);
            metrics.data.push_back(std::isfinite(dbg.best_total_cost) ? dbg.best_total_cost : -1.0);
            metrics.data.push_back(std::isfinite(dbg.min_dynamic_clearance) ? dbg.min_dynamic_clearance : -1.0);
            metrics.data.push_back(std::isfinite(dbg.min_cpa_time) ? dbg.min_cpa_time : -1.0);
            metrics.data.push_back((double)dbg.dynamic_reject_count);
            metrics.data.push_back((double)dbg.static_reject_count);
            metrics.data.push_back((double)dbg.num_samples);
            metrics.data.push_back(dbg.plan_valid ? 1.0 : 0.0);
            metrics.data.push_back(std::isfinite(dbg.best_min_dynamic_clearance) ? dbg.best_min_dynamic_clearance : -1.0);
            metrics.data.push_back(std::isfinite(dbg.best_min_cpa_time) ? dbg.best_min_cpa_time : -1.0);
            metrics.data.push_back((double)dbg.corridor_reject_count);
            metrics.data.push_back((double)dbg.convex_corridor_reject_count);
            metrics.data.push_back(dbg.max_convex_corridor_violation);
            metrics.data.push_back((double)dbg.convex_corridor_segments);
            metrics.data.push_back(dbg.candidate_inside_corridor_ratio);
            metrics.data.push_back((double)dbg.valid_trajectory_count);
            metrics.data.push_back((double)dbg.corridor_feasible_trajectory_count);
            metrics.data.push_back(dbg.corridor_evaluated ? 1.0 : 0.0);
            metrics.data.push_back(dbg.timed_collision_active ? 0.0 : 1.0);  // spatial-only mode
            metrics.data.push_back(dbg.weighted_checked ? 1.0 : 0.0);
            metrics.data.push_back(dbg.weighted_fallback ? 1.0 : 0.0);
            metrics.data.push_back(std::isfinite(dbg.executed_total_cost) ? dbg.executed_total_cost : -1.0);
            metrics.data.push_back(pedestrians_enabled_ ? 1.0 : 0.0);
            metrics.data.push_back(convex_corridor_result.feasible ? 1.0 : 0.0);
            metrics.data.push_back(static_cast<double>(convex_corridor_result.failure_reason));
            metrics.data.push_back(dbg.timed_collision_active ? 1.0 : 0.0);
            metrics.data.push_back(dbg.timed_collision_checks);
            metrics.data.push_back(dbg.timed_execution_checked ? 1.0 : 0.0);
            metrics.data.push_back(dbg.timed_execution_safe ? 1.0 : 0.0);
            mpc_debug_metrics_pub_.publish(metrics);
        }

        const auto dbg = mpc_controller_->getDebugMetrics();
        const bool step_unavailable = stop_advice || response_execution_blocked ||
                                      !convex_corridor_result.feasible || timed_execution_blocked;
        const std::string step_reason = response_execution_blocked ? execution_stop_reason_ :
            timed_execution_blocked ? "EXECUTION_MODEL_INVALID" : !convex_corridor_result.feasible ?
            ConvexCorridor::failureReasonName(convex_corridor_result.failure_reason) : stop_reason;
        if(mpc_timed_corridor_enabled_) {
            planning_preview.epoch=prediction_epoch;
            planning_preview.dynamic=planned_frame.enabled;
            planning_preview.stamp=planned_frame.enabled?planned_frame.stamp:prediction_epoch;
            planning_preview.receipt=planned_frame.enabled?planned_frame.receipt:prediction_epoch;
            publishCorridorPreviewLocked(&planning_preview);
            if(timed_corridor_diag_pub_ && timed_corridor_diag_pub_.getNumSubscribers()>0) {
                const auto& tl=planning_preview.timed;
                int total_reg=0, comp_layers=0, no_prog=0, dyn_blk=0, oth_fail=0;
                int l_reg[4]={0,0,0,0};
                for(size_t li=0;li<tl.layers.size();++li) {
                    const auto& ly=tl.layers[li];
                    const int rcnt=static_cast<int>(ly.regions.size());
                    total_reg+=rcnt;
                    if(li<4)l_reg[li]=rcnt;
                    if(ly.complete) {
                        ++comp_layers;
                    } else if(ly.failure_reason==ConvexCorridor::FailureReason::NO_PROGRESS) {
                        ++no_prog;
                    } else if(ly.failure_reason==ConvexCorridor::FailureReason::DYNAMIC_REFERENCE_BLOCKED) {
                        ++dyn_blk;
                    } else if(ly.failure_reason!=ConvexCorridor::FailureReason::NONE) {
                        ++oth_fail;
                    }
                }
                const auto hc_rel=HumanCaneFootprint::relative(mpc_controller_->footprintConfig(),corridor_pose.z());
                const bool l0_cont=tl.layer0ContainsFootprint(corridor_pose.head<2>(),hc_rel);
                const bool full_ok=convex_corridor_result.feasible && tl.allLayersComplete();
                const auto& tv=mpc_controller_->timedViolationStats();
                std_msgs::Float64MultiArray td;
                td.data={
                    1., ros::Time::now().toSec(), double(total_reg),
                    tl.elapsed_seconds*1000., dbg.plan_time_ms,
                    convex_corridor_result.feasible?1.:0., l0_cont?1.:0.,
                    double(comp_layers), full_ok?1.:0.,
                    mpc_controller_->hasTimedGoalSection()?1.:0.,
                    double(mpc_controller_->validTimedGoalSectionLayers()),
                    double(no_prog), double(dyn_blk), double(oth_fail),
                    double(l_reg[0]), double(l_reg[1]), double(l_reg[2]), double(l_reg[3]),
                    first_step_turn_deg, mpc_controller_->collisionWitness().valid?1.:0.,
                    plan_valid?1.:0.,
                    std::isfinite(dbg.executed_total_cost)?dbg.executed_total_cost:-1.,
                    double(tv.steps), double(tv.violated_steps),
                    std::isfinite(tv.penalty_sum)?tv.penalty_sum:0.,
                    std::isfinite(tv.max_step_penalty)?tv.max_step_penalty:0.,
                    std::isfinite(tv.first_step_penalty)?tv.first_step_penalty:0.
                };
                timed_corridor_diag_pub_.publish(td);
            }
        }
        const double display_age=mpc_timed_corridor_enabled_ && planned_frame.enabled?
            (prediction_epoch-planned_frame.stamp).toSec():-1.;
        publishTimedCollisionLocked(prediction_epoch, !step_unavailable, display_age);
        publishSelectedFootstepsLocked(prediction_epoch, !step_unavailable);
        if (measured_guidance_)
            publishHeadingLocked(plan_safe_to_walk && !step_unavailable, corridor_pose.z() + control.z());
        publishMpcStopAdvice(stop_reason);
        publishHumanResponseLocked(step_reason);
        if (step_unavailable)
        {
            mpc_controller_->resetWarmStart(stop_advice ? stop_reason.c_str() : step_reason.c_str());
            if(stop_recovery_holding) {
                ROS_INFO_THROTTLE(0.2, "[MPC] STOP reason=%s trigger=%s recovery=%d/%d valid=%.2f",
                                  stop_reason.c_str(), mpc_stop_trigger_reason_.c_str(),
                                  mpc_stop_recovery_count_, std::max(1, mpc_stop_recovery_cycles_),
                                  dbg.valid_sample_ratio);
            } else if(stop_advice) {
                ROS_WARN_THROTTLE(0.5, "[MPC] STOP reason=%s valid=%.2f",
                                  stop_reason.c_str(), dbg.valid_sample_ratio);
            } else {
                ROS_WARN_THROTTLE(0.5, "[MPC] Step unavailable reason=%s valid=%.2f",
                                  step_reason.c_str(), dbg.valid_sample_ratio);
            }
            // Withdraw the previous prediction when no step can be issued.
            visualization_msgs::Marker clear;
            clear.header.frame_id = "world";
            clear.header.stamp = ros::Time::now();
            clear.ns = "mpc_best";
            clear.id = 0;
            clear.action = visualization_msgs::Marker::DELETE;
            mpc_best_traj_pub_.publish(clear);
            mpc_stuck_steps_ = 0;
            publishFovRange();
            publishCurrentWaypoint();
            publishWaypointsList();
            mpc_step_count_++;
            if (gazebo_sim_) { geometry_msgs::Twist cmd; cmd_vel_pub_.publish(cmd); }
            // Keep the map's simulated pose override fresh without advancing LFPC.
            if (simulation_ && !gazebo_sim_)
                publishSimOdom(true);
            publishHumanCaneLocked(corridor_pose,false);
            updateCorridorPreviewLocked(corridor_pose,timed_corridor_preview_ || mpc_timed_corridor_enabled_,schedule_epoch);
            return false;
        }

        // 发布MPC最优预测轨迹
        {
            const auto& best_path = mpc_controller_->getBestPath();
            if (!best_path.empty())
            {
                visualization_msgs::Marker traj_mk;
                traj_mk.header.frame_id = "world";
                traj_mk.header.stamp = ros::Time::now();
                traj_mk.ns = "mpc_best";
                traj_mk.id = 0;
                traj_mk.type = visualization_msgs::Marker::LINE_STRIP;
                traj_mk.action = visualization_msgs::Marker::ADD;
                traj_mk.pose.orientation.w = 1.0;
                traj_mk.scale.x = 0.04;
                traj_mk.color.a = 0.9;
                traj_mk.color.r = 0.0;
                traj_mk.color.g = 1.0;
                traj_mk.color.b = 1.0;
                for (const auto& pt : best_path)
                {
                    geometry_msgs::Point p;
                    p.x = pt(0); p.y = pt(1); p.z = 0.2;
                    traj_mk.points.push_back(p);
                }
                mpc_best_traj_pub_.publish(traj_mk);
            }
        }

        // Gazebo: virtual human push. The cane has no lateral drive; we command
        // forward speed plus yaw rate, and use the steering joint only for the
        // bottom wheel visual.
        if (gazebo_sim_)
        {
            double dx = new_com(0) - last_com_pos_(0);
            double dy = new_com(1) - last_com_pos_(1);
            const double dt = 0.35;  // LFPC support duration used by this sim step
            double v = std::hypot(dx, dy) / dt;
            double theta_new = lfpc_model_->getNextIterState()(2);
            double theta_err = std::atan2(std::sin(theta_new - start_state_(2)),
                                          std::cos(theta_new - start_state_(2)));
            double yaw_rate = theta_err / dt;
            yaw_rate = std::max(-1.2, std::min(1.2, yaw_rate));

            geometry_msgs::Twist cmd;
            cmd.linear.x = v;
            cmd.linear.y = 0.0;
            cmd.angular.z = yaw_rate;
            cmd_vel_pub_.publish(cmd);

            // Visual wheel steering angle relative to the body.
            std_msgs::Float64 steer;
            steer.data = std::max(-0.9, std::min(0.9, theta_err));
            steer_pub_.publish(steer);

            last_theta_ = theta_new;
        }

        // LFPC advances the lightweight simulation only.
        if (simulation_ && !gazebo_sim_)
        {
            odom_pos_(0) = new_com(0);
            odom_pos_(1) = new_com(1);
            odom_pos_(2) = new_com(2);
        }

        // 发布模拟里程计
        if (!measured_guidance_) publishSimOdom();

        // 发布 FOV 范围和当前 waypoint 可视化
        publishFovRange();
        publishCurrentWaypoint();
        publishWaypointsList();

        // 增量发布可视化（每步更新）
        capture_diagnostic();capture_guard.active=false;
        Eigen::Vector3d display_pose=new_com;display_pose.z()=lfpc_model_->getNextIterState()(2);
        publishHumanCaneLocked(display_pose,!timed_sim_execution_);updateCorridorPreviewLocked(display_pose,true,schedule_epoch);
        execution_lock.unlock(); // no pedestrian state below; do not hold over ROS sleep
        displayMpcPlan();
        publishMpcPath();

        mpc_step_count_++;
        return false;  // 继续
    }

    bool PlannerManager::kinematicMppiSimStep()
    {
        std::vector<Eigen::Vector3d> obs_pos, obs_vel, obs_size;
        {
            std::lock_guard<std::mutex> lock(dynObsMutex_);
            obs_pos = dynObsPos_;
            obs_vel = dynObsVel_;
            obs_size = dynObsSize_;
        }

        Eigen::Vector3d current_pose(odom_pos_(0), odom_pos_(1), start_state_(2));
        mpc_com_path_.push_back(current_pose);
        mpc_feet_path_.push_back(current_pose);
        reanchorWaypoint(current_pose.head(2));

        if ((current_pose.head(2) - end_pt_).norm() < global_wp_arrival_radius_)
        {
            mpc_reached_goal_ = true;
            mpc_stop_active_ = false;
            mpc_stop_recovery_count_ = 0;
            mpc_stop_trigger_reason_ = "OK";
            ROS_WARN("[Kinematic MPPI] Reached final goal at (%.2f, %.2f), %d steps",
                     current_pose(0), current_pose(1), mpc_step_count_);
            if (gazebo_sim_)
            {
                geometry_msgs::Twist cmd;
                cmd_vel_pub_.publish(cmd);
            }
            return true;
        }

        const double moved = (current_pose.head(2) - last_com_pos_).norm();
        const double progress_eps = gazebo_sim_ ? 0.01 : 0.02;
        if (moved > progress_eps)
            mpc_stuck_steps_ = 0;
        else
            mpc_stuck_steps_++;
        last_com_pos_ = current_pose.head(2);

        if (mpc_stuck_steps_ > STUCK_THRESHOLD)
        {
            ROS_WARN("[Kinematic MPPI] Stuck for %d steps, triggering replan", STUCK_THRESHOLD);
            mpc_reached_goal_ = false;
            if (gazebo_sim_) { geometry_msgs::Twist cmd; cmd_vel_pub_.publish(cmd); }
            return true;
        }

        updateInteractionDebug(current_pose, obs_pos, obs_vel, obs_size);
        publishInteractionState();
        updateAndPublishWalkingCorridor(current_pose, obs_pos, obs_vel, obs_size);

        Eigen::Vector2d control = kinematic_mppi_controller_->plan(
            current_pose, mpc_sim_goal_, obs_pos, obs_vel, obs_size);
        const auto dbg = kinematic_mppi_controller_->getDebugMetrics();
        if (mpc_debug_enable_)
        {
            std_msgs::Float64MultiArray metrics;
            metrics.data.reserve(11);
            metrics.data.push_back(dbg.plan_time_ms);
            metrics.data.push_back(dbg.valid_sample_ratio);
            metrics.data.push_back(std::isfinite(dbg.best_total_cost) ? dbg.best_total_cost : -1.0);
            metrics.data.push_back(std::isfinite(dbg.min_dynamic_clearance) ? dbg.min_dynamic_clearance : -1.0);
            metrics.data.push_back(std::isfinite(dbg.min_cpa_time) ? dbg.min_cpa_time : -1.0);
            metrics.data.push_back((double)dbg.dynamic_reject_count);
            metrics.data.push_back((double)dbg.static_reject_count);
            metrics.data.push_back((double)dbg.num_samples);
            metrics.data.push_back(dbg.plan_valid ? 1.0 : 0.0);
            metrics.data.push_back(std::isfinite(dbg.best_min_dynamic_clearance) ? dbg.best_min_dynamic_clearance : -1.0);
            metrics.data.push_back(std::isfinite(dbg.best_min_cpa_time) ? dbg.best_min_cpa_time : -1.0);
            mpc_debug_metrics_pub_.publish(metrics);
        }

        const bool interaction_yield_stop_active =
            mpc_interaction_enable_ &&
            mpc_interaction_enable_yield_ &&
            mpc_interaction_scene_ == SCENE_CROSSING &&
            (mpc_interaction_mode_ == MODE_YIELD || mpc_interaction_debug_.yield_required);
        const bool stop_advice = mpc_stop_advice_enable_ && interaction_yield_stop_active;
        const std::string stop_reason = stop_advice ? "INTERACTION_YIELD_CONFLICT" : "OK";
        if (mpc_stop_advice_enable_)
        {
            std_msgs::Bool msg;
            msg.data = stop_advice;
            mpc_stop_advice_pub_.publish(msg);
            std_msgs::String reason_msg;
            reason_msg.data = stop_reason;
            mpc_stop_reason_pub_.publish(reason_msg);
        }
        if (stop_advice && mpc_stop_advice_enforce_)
        {
            kinematic_mppi_controller_->resetWarmStart();
            mpc_stuck_steps_ = 0;
            publishFovRange();
            publishCurrentWaypoint();
            publishWaypointsList();
            mpc_step_count_++;
            if (gazebo_sim_) { geometry_msgs::Twist cmd; cmd_vel_pub_.publish(cmd); }
            return false;
        }

        if (!kinematic_mppi_controller_->lastPlanValid())
        {
            if (!obs_pos.empty())
                mpc_stuck_steps_ = 0;
            ROS_WARN_THROTTLE(0.5, "[Kinematic MPPI] STOP reason=NO_VALID_PLAN valid=%.2f",
                              dbg.valid_sample_ratio);
            publishFovRange();
            publishCurrentWaypoint();
            mpc_step_count_++;
            if (gazebo_sim_) { geometry_msgs::Twist cmd; cmd_vel_pub_.publish(cmd); }
            return false;
        }

        const auto& best_path = kinematic_mppi_controller_->getBestPath();
        if (!best_path.empty())
        {
            visualization_msgs::Marker traj_mk;
            traj_mk.header.frame_id = "world";
            traj_mk.header.stamp = ros::Time::now();
            traj_mk.ns = "kinematic_mppi_best";
            traj_mk.id = 0;
            traj_mk.type = visualization_msgs::Marker::LINE_STRIP;
            traj_mk.action = visualization_msgs::Marker::ADD;
            traj_mk.pose.orientation.w = 1.0;
            traj_mk.scale.x = 0.04;
            traj_mk.color.a = 0.9;
            traj_mk.color.r = 1.0;
            traj_mk.color.g = 0.4;
            traj_mk.color.b = 0.0;
            for (const auto& pt : best_path)
            {
                geometry_msgs::Point p;
                p.x = pt(0); p.y = pt(1); p.z = 0.2;
                traj_mk.points.push_back(p);
            }
            mpc_best_traj_pub_.publish(traj_mk);
        }

        const double dt = std::max(1e-3, kinematic_mppi_controller_->getDt());
        const double v = control(0);
        const double omega = control(1);
        const double theta_new = std::atan2(std::sin(start_state_(2) + omega * dt),
                                            std::cos(start_state_(2) + omega * dt));
        odom_pos_(0) += v * std::cos(theta_new) * dt;
        odom_pos_(1) += v * std::sin(theta_new) * dt;
        start_state_(0) = odom_pos_(0);
        start_state_(1) = odom_pos_(1);
        start_state_(2) = theta_new;
        odom_vel_(0) = v * std::cos(theta_new);
        odom_vel_(1) = v * std::sin(theta_new);
        odom_vel_(2) = 0.0;
        mpc_step_path_.push_back(Eigen::Vector3d(odom_pos_(0), odom_pos_(1), theta_new));

        if (gazebo_sim_)
        {
            geometry_msgs::Twist cmd;
            cmd.linear.x = v;
            cmd.angular.z = std::max(-1.2, std::min(1.2, omega));
            cmd_vel_pub_.publish(cmd);
            std_msgs::Float64 steer;
            steer.data = std::max(-0.9, std::min(0.9, omega * dt));
            steer_pub_.publish(steer);
        }

        publishSimOdom();
        publishFovRange();
        publishCurrentWaypoint();
        publishWaypointsList();
        displayMpcPlan();
        publishMpcPath();
        mpc_step_count_++;
        return false;
    }

    void PlannerManager::publishSimOdom(bool stopped)
    {
        const ros::Time stamp=ros::Time::now();
        // ROS simulation time is discrete. FSM and execution callbacks can
        // share a tick; publish one authoritative plant pose for that stamp.
        if((planner_==3 || kin_lfpc_sim_execution_) && simulation_ && !gazebo_sim_ && ros::Time::isSimTime() &&
           stamp==last_sim_odom_stamp_)return;
        last_sim_odom_stamp_=stamp;
        Eigen::Vector3d com = (gazebo_sim_ || planner_ == 4) ? odom_pos_ : lfpc_model_->getCOMPos();
        Eigen::Vector3d vel = (planner_ == 4 || timed_sim_execution_ || kin_lfpc_sim_execution_) ? odom_vel_ : lfpc_model_->getNextIterState();
        double theta = (gazebo_sim_ || planner_ == 4) ? start_state_(2) : lfpc_model_->getNextIterState()(2);

        nav_msgs::Odometry odom;
        odom.header.frame_id = "world";
        odom.header.stamp = stamp;
        odom.pose.pose.position.x = com(0);
        odom.pose.pose.position.y = com(1);
        odom.pose.pose.position.z = 0.0;
        odom.pose.pose.orientation = tf::createQuaternionMsgFromYaw(theta);
        odom.twist.twist.linear.x = stopped ? 0.0 : vel(0);
        odom.twist.twist.linear.y = stopped ? 0.0 : vel(1);
        odom.twist.twist.angular.z = 0.0;

        sim_odom_pub_.publish(odom);
    }

    void PlannerManager::publishFovRange()
    {
        // 绿色半透明 FOV 圆圈
        visualization_msgs::Marker mk;
        mk.header.frame_id = "world";
        mk.header.stamp = ros::Time::now();
        mk.ns = "mpc_fov";
        mk.id = 0;
        mk.type = visualization_msgs::Marker::LINE_STRIP;
        mk.action = visualization_msgs::Marker::ADD;
        mk.pose.orientation.w = 1.0;
        mk.scale.x = 0.05;  // 线宽
        mk.color.a = 0.4;
        mk.color.r = 0.2;
        mk.color.g = 0.8;
        mk.color.b = 0.2;

        double cx = odom_pos_(0);
        double cy = odom_pos_(1);
        int n_segments = 48;
        for (int i = 0; i <= n_segments; ++i)
        {
            double angle = 2.0 * M_PI * i / n_segments;
            geometry_msgs::Point pt;
            pt.x = cx + mpc_fov_range_ * std::cos(angle);
            pt.y = cy + mpc_fov_range_ * std::sin(angle);
            pt.z = 0.05;
            mk.points.push_back(pt);
        }
        mpc_fov_pub_.publish(mk);
    }

    void PlannerManager::publishCurrentWaypoint()
    {
        // 亮黄色当前追踪 waypoint 球
        visualization_msgs::Marker mk;
        mk.header.frame_id = "world";
        mk.header.stamp = ros::Time::now();
        mk.ns = "mpc_curr_wp";
        mk.id = 0;
        mk.type = visualization_msgs::Marker::SPHERE;
        mk.action = visualization_msgs::Marker::ADD;
        mk.pose.position.x = mpc_sim_goal_(0);
        mk.pose.position.y = mpc_sim_goal_(1);
        mk.pose.position.z = 0.3;
        mk.pose.orientation.w = 1.0;
        mk.scale.x = 0.25;
        mk.scale.y = 0.25;
        mk.scale.z = 0.25;
        mk.color.a = 0.9;
        mk.color.r = 1.0;
        mk.color.g = 0.9;
        mk.color.b = 0.0;
        mpc_wp_pub_.publish(mk);
    }

    void PlannerManager::publishWaypointsList()
    {
        // 全部 waypoints 小球列表
        visualization_msgs::Marker mk;
        mk.header.frame_id = "world";
        mk.header.stamp = ros::Time::now();
        mk.ns = "mpc_waypoints";
        mk.id = 0;
        mk.type = visualization_msgs::Marker::SPHERE_LIST;
        mk.action = visualization_msgs::Marker::ADD;
        mk.pose.orientation.w = 1.0;
        mk.scale.x = 0.12;
        mk.scale.y = 0.12;
        mk.scale.z = 0.12;
        mk.color.a = 0.7;
        mk.color.r = 1.0;
        mk.color.g = 0.6;
        mk.color.b = 0.0;

        for (size_t i = 0; i < global_waypoints_.size(); ++i)
        {
            geometry_msgs::Point pt;
            pt.x = global_waypoints_[i](0);
            pt.y = global_waypoints_[i](1);
            pt.z = collision_->getSliceHeight();
            mk.points.push_back(pt);
        }
        mpc_wps_pub_.publish(mk);

        visualization_msgs::Marker line;
        line.header.frame_id = "world";
        line.header.stamp = mk.header.stamp;
        line.ns = "mpc_waypoint_polyline";
        line.id = 1;
        line.type = visualization_msgs::Marker::LINE_STRIP;
        line.action = visualization_msgs::Marker::ADD;
        line.pose.orientation.w = 1.0;
        line.scale.x = 0.045;
        line.color.a = 0.95;
        line.color.r = 1.0;
        line.color.g = 0.72;
        line.color.b = 0.05;

        for (size_t i = 0; i < global_waypoints_.size(); ++i)
        {
            geometry_msgs::Point pt;
            pt.x = global_waypoints_[i](0);
            pt.y = global_waypoints_[i](1);
            pt.z = collision_->getSliceHeight() + 0.08;
            line.points.push_back(pt);
        }
        mpc_wps_pub_.publish(line);
    }

    void PlannerManager::publishRiskField(const std::vector<Eigen::Vector3d>& obs_pos,
                                          const std::vector<Eigen::Vector3d>& obs_vel)
    {
        if (obs_pos.empty()) return;
        if (planner_ != 4 || !kinematic_mppi_controller_) return;

        // Hard threshold = A * ratio (points at or above this risk = INF in MPC)
        double A, ratio;
        nh_.param("mpc/risk_A", A, 5.0);
        nh_.param("mpc/risk_hard_threshold_ratio", ratio, 0.25);
        double hard_thresh = A * ratio;

        pcl::PointCloud<pcl::PointXYZI> cloud_hard, cloud_halo;
        cloud_hard.header.frame_id = "world";
        cloud_hard.header.stamp = pcl_conversions::toPCL(ros::Time::now());
        cloud_halo.header = cloud_hard.header;

        const auto& rf = kinematic_mppi_controller_->getRiskField();
        double cx = odom_pos_(0);
        double cy = odom_pos_(1);
        double range = mpc_fov_range_ + 2.0;
        double res = 0.2;

        for (double x = cx - range; x <= cx + range; x += res)
        {
            for (double y = cy - range; y <= cy + range; y += res)
            {
                double dx = x - cx;
                double dy = y - cy;
                if (dx*dx + dy*dy > range*range) continue;

                double risk_sum = 0.0, halo_sum = 0.0;
                for (size_t oi = 0; oi < obs_pos.size(); ++oi)
                {
                    risk_sum += rf.getIndividualCostFast(
                        x, y,
                        obs_pos[oi](0), obs_pos[oi](1),
                        obs_vel[oi](0), obs_vel[oi](1));
                    halo_sum += rf.getHaloCostFast(
                        x, y,
                        obs_pos[oi](0), obs_pos[oi](1),
                        obs_vel[oi](0), obs_vel[oi](1));
                }

                // Hard zone: risk above hard threshold (red in Rviz)
                if (risk_sum >= hard_thresh)
                {
                    pcl::PointXYZI pt;
                    pt.x = x; pt.y = y; pt.z = 0.12;
                    pt.intensity = std::min(risk_sum, 15.0);
                    cloud_hard.points.push_back(pt);
                }
                // Halo zone: halo component only, for soft gradient visualization (green in Rviz)
                if (halo_sum > 0.1)
                {
                    pcl::PointXYZI pt;
                    pt.x = x; pt.y = y; pt.z = 0.08;
                    pt.intensity = std::min(halo_sum, 10.0);
                    cloud_halo.points.push_back(pt);
                }
            }
        }
        sensor_msgs::PointCloud2 output;
        pcl::toROSMsg(cloud_hard, output);
        risk_field_pub_.publish(output);
        pcl::toROSMsg(cloud_halo, output);
        risk_halo_pub_.publish(output);
    }

    void PlannerManager::displayMpcPlan()
    {
        // 发布MPC CoM路径点 (蓝色)
        visualization_msgs::Marker mk;
        mk.header.frame_id = "world";
        mk.header.stamp = ros::Time::now();
        mk.type = visualization_msgs::Marker::SPHERE_LIST;
        mk.action = visualization_msgs::Marker::DELETE;
        mk.id = 0;
        mk.action = visualization_msgs::Marker::ADD;
        mk.pose.orientation.x = 0.0;
        mk.pose.orientation.y = 0.0;
        mk.pose.orientation.z = 0.0;
        mk.pose.orientation.w = 1.0;
        mk.color.r = 0.0;
        mk.color.g = 0.0;
        mk.color.b = 1.0;
        mk.color.a = 0.5;
        mk.scale.x = 0.1;
        mk.scale.y = 0.1;
        mk.scale.z = 0.1;

        geometry_msgs::Point pt;
        for (size_t i = 0; i < mpc_com_path_.size(); i++)
        {
            pt.x = mpc_com_path_[i](0);
            pt.y = mpc_com_path_[i](1);
            pt.z = collision_->getSliceHeight();
            mk.points.push_back(pt);
        }
        mpc_vis_pub_.publish(mk);

        // 发布MPC足迹 (绿色)
        mk.points.clear();
        mk.color.r = 0.0;
        mk.color.g = 1.0;
        mk.color.b = 0.0;
        mk.color.a = 0.8;
        mk.scale.x = 0.2;
        mk.scale.y = 0.2;
        mk.scale.z = 0.2;
        for (size_t i = 0; i < mpc_feet_path_.size(); i++)
        {
            pt.x = mpc_feet_path_[i](0);
            pt.y = mpc_feet_path_[i](1);
            pt.z = collision_->getSliceHeight();
            mk.points.push_back(pt);
        }
        mpc_foot_pub_.publish(mk);

        // Publishing must not wait for the ROS clock inside a control callback.
        if(planner_!=3)ros::Duration(0.001).sleep();
    }

    void PlannerManager::publishMpcPath()
    {
        nav_msgs::Path path;
        path.header.frame_id = "world";
        path.header.stamp = ros::Time::now();
        for (size_t i = 0; i < mpc_step_path_.size(); i++)
        {
            geometry_msgs::PoseStamped this_pose_stamped;
            this_pose_stamped.pose.position.x = mpc_step_path_[i](0);
            this_pose_stamped.pose.position.y = mpc_step_path_[i](1);
            this_pose_stamped.pose.position.z = collision_->getSliceHeight();
            this_pose_stamped.pose.orientation.x = 0.0;
            this_pose_stamped.pose.orientation.y = 0.0;
            this_pose_stamped.pose.orientation.z = 0.0;
            this_pose_stamped.pose.orientation.w = 1.0;
            this_pose_stamped.header.frame_id = "world";
            this_pose_stamped.header.stamp = ros::Time::now();
            path.poses.push_back(this_pose_stamped);
        }
        mpc_path_pub_.publish(path);
    }

    // publish traj to L1-control
    void PlannerManager::publishKinodynamicAstarPath()
    {
        vector<Eigen::Vector3d> list;
        list = kin_finder_->getPath();
        nav_msgs::Path path;
        path.header.frame_id = "world";
        path.header.stamp = ros::Time::now();
        for (size_t i = 0; i < list.size(); i++)
        {
            geometry_msgs::PoseStamped this_pose_stamped;
            this_pose_stamped.pose.position.x = list[i](0);
            this_pose_stamped.pose.position.y = list[i](1);
            this_pose_stamped.pose.position.z = collision_->getSliceHeight();
            this_pose_stamped.pose.orientation.x = 0.0;
            this_pose_stamped.pose.orientation.y = 0.0;
            this_pose_stamped.pose.orientation.z = 0.0;
            this_pose_stamped.pose.orientation.w = 1.0;
            this_pose_stamped.header.frame_id = "world";
            this_pose_stamped.header.stamp = ros::Time::now();
            path.poses.push_back(this_pose_stamped);
        }
        kin_path_pub_.publish(path);
    }
    // publish astar traj to L1-control
    void PlannerManager::publishAstarPath()
    {
        vector<Eigen::Vector2d> list;
        list = planner_==3 ? global_waypoints_ : astar_finder_->getPath();
        nav_msgs::Path path;
        path.header.frame_id = "world";
        path.header.stamp = ros::Time::now();
        for (size_t i = 0; i < list.size(); i++)
        {
            geometry_msgs::PoseStamped this_pose_stamped;
            this_pose_stamped.pose.position.x = list[i](0);
            this_pose_stamped.pose.position.y = list[i](1);
            this_pose_stamped.pose.position.z = collision_->getSliceHeight();
            this_pose_stamped.pose.orientation.x = 0.0;
            this_pose_stamped.pose.orientation.y = 0.0;
            this_pose_stamped.pose.orientation.z = 0.0;
            this_pose_stamped.pose.orientation.w = 1.0;
            this_pose_stamped.header.frame_id = "world";
            this_pose_stamped.header.stamp = ros::Time::now();
            path.poses.push_back(this_pose_stamped);
        }
        a_path_pub_.publish(path);
    }

    // visial
    void PlannerManager::displayAstar()
    {
        visualization_msgs::Marker mk;
        mk.header.frame_id = "world";
        mk.header.stamp = ros::Time::now();
        mk.type = visualization_msgs::Marker::SPHERE_LIST;
        mk.action = visualization_msgs::Marker::DELETE;
        mk.id = 0;

        mk.action = visualization_msgs::Marker::ADD;
        mk.pose.orientation.x = 0.0;
        mk.pose.orientation.y = 0.0;
        mk.pose.orientation.z = 0.0;
        mk.pose.orientation.w = 1.0;
        mk.color.r = 1.0;
        mk.color.g = 0.0;
        mk.color.b = 0.0;
        mk.color.a = 1;
        mk.scale.x = 0.1;
        mk.scale.y = 0.1;
        mk.scale.z = 0.1;

        geometry_msgs::Point pt;
        vector<Eigen::Vector2d> list;
        list = planner_==3 ? global_waypoints_ : astar_finder_->getPath();
        for (int i = 0; i < int(list.size()); i++)
        {
            pt.x = list[i](0);
            pt.y = list[i](1);
            pt.z = 0.0;
            mk.points.push_back(pt);
        }

        // astar_pub_.publish(mk);
        ros::Duration(0.001).sleep();
    }

    void PlannerManager::displayKinastar()
    {
        // marker set
        visualization_msgs::Marker mk;
        mk.header.frame_id = "world";
        mk.header.stamp = ros::Time::now();
        mk.type = visualization_msgs::Marker::SPHERE_LIST;
        mk.action = visualization_msgs::Marker::DELETE;
        mk.id = 0;
        mk.action = visualization_msgs::Marker::ADD;
        mk.pose.orientation.x = 0.0;
        mk.pose.orientation.y = 0.0;
        mk.pose.orientation.z = 0.0;
        mk.pose.orientation.w = 1.0;
        mk.color.r = 0.0;
        mk.color.g = 0.0;
        mk.color.b = 1.0;
        mk.color.a = 0.5;
        mk.scale.x = 1.0;
        mk.scale.y = 1.0;
        mk.scale.z = 1.0;
        // give point
        geometry_msgs::Point pt;
        vector<Eigen::Vector3d> list;
        list = kin_finder_->getComPos();
        for (int i = 0; i < int(list.size()); i++)
        {
            pt.x = list[i](0);
            pt.y = list[i](1);
            pt.z = collision_->getSliceHeight();
            mk.points.push_back(pt);
        }
        // publish traj
        kin_vis_pub_.publish(mk);

        mk.color.r = 0.0;
        mk.color.g = 0.0;
        mk.color.b = 1.0;
        mk.color.a = 1;
        mk.scale.x = 0.1;
        mk.scale.y = 0.1;
        mk.scale.z = 0.1;
        astar_pub_.publish(mk);

        // set feet pos publisher
        mk.points.clear();
        mk.color.r = 0.0;
        mk.color.g = 1.0;
        mk.color.b = 0.0;
        mk.color.a = 0.8;
        mk.scale.x = 0.2;
        mk.scale.y = 0.2;
        mk.scale.z = 0.2;
        list.clear();
        list = kin_finder_->getFeetPos();
        for (int i = 0; i < int(list.size()); i++)
        {
            pt.x = list[i](0);
            pt.y = list[i](1);
            pt.z = collision_->getSliceHeight();
            mk.points.push_back(pt);
        }
        // publish feet
        kin_foot_pub_.publish(mk);

        // ros::Duration(0.001).sleep();
    }
    // calculate YAW by different function
    double PlannerManager::QuatenionToYaw(geometry_msgs::Quaternion ori)
    {
        tf::Quaternion quat;
        tf::quaternionMsgToTF(ori, quat);
        double roll, pitch, yaw;
        tf::Matrix3x3(quat).getRPY(roll, pitch, yaw);
        return yaw;
    }
    // yaw
    double PlannerManager::QuatenionToYaw(Eigen::Quaterniond ori)
    {
        Eigen::Matrix3d oRx = ori.toRotationMatrix();
        // roll world to body is
        double yaw = 0, pitch = -M_PI / 2, roll = M_PI / 2;
        Eigen::Matrix3d Rx;
        Rx = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
        oRx = oRx * Rx;
        Eigen::Vector3d ea = oRx.eulerAngles(2, 1, 0);
        // ZYX ,yaw is ea(0)
        return ea(0);
    }
    //  calculate path len
    double PlannerManager::getPathLen(vector<Eigen::Vector2d> list)
    {
        Eigen::Vector2d cur;
        Eigen::Vector2d last;
        double len = 0.0;
        last << list[0](0), list[0](1);
        for (size_t i = 0; i < list.size(); i++)
        {
            cur << list[i](0), list[i](1);
            len = len + (cur - last).norm();
            last = cur;
        }
        return len;
    }
    double PlannerManager::getPathLen(vector<Eigen::Vector3d> list)
    {
        Eigen::Vector3d cur;
        Eigen::Vector3d last;
        double len = 0.0;
        last << list[0](0), list[0](1), list[0](2);
        for (size_t i = 0; i < list.size(); i++)
        {
            cur << list[i](0), list[i](1), list[i](2);
            len = len + (cur - last).norm();
            last = cur;
        }
        return len;
    }


    void PlannerManager::drawBspline(NonUniformBspline& bspline, double size,
                                        const Eigen::Vector4d& color, bool show_ctrl_pts, double size2,
                                        const Eigen::Vector4d& color2, int id1, int id2) {
        if (bspline.getControlPoint().size() == 0) return;

        vector<Eigen::Vector3d> traj_pts;
        double                  tm, tmp;
        bspline.getTimeSpan(tm, tmp);

        for (double t = tm; t <= tmp; t += 0.35) {
            Eigen::Vector3d pt = bspline.evaluateDeBoor(t);
            traj_pts.push_back(pt);
        }
        displaySphereList(traj_pts);
        // displaySphereList(traj_pts, size, color, BSPLINE + id1 % 100);

        // draw the control point
        // if (!show_ctrl_pts) return;

        // Eigen::MatrixXd         ctrl_pts = bspline.getControlPoint();
        // vector<Eigen::Vector3d> ctp;

        // for (int i = 0; i < int(ctrl_pts.rows()); ++i) {
        //     Eigen::Vector3d pt = ctrl_pts.row(i).transpose();
        //     ctp.push_back(pt);
        // }

        // displaySphereList(ctp, size2, color2, BSPLINE_CTRL_PT + id2 % 100);
    }
    
    
    void PlannerManager::displaySphereList(const vector<Eigen::Vector3d>& list) {
 
        nav_msgs::Path path;
        path.header.frame_id = "world";
        path.header.stamp = ros::Time::now();
        for (size_t i = 0; i < list.size(); i++)
        {
            geometry_msgs::PoseStamped this_pose_stamped;
            this_pose_stamped.pose.position.x = list[i](0);
            this_pose_stamped.pose.position.y = list[i](1);
            this_pose_stamped.pose.position.z = collision_->getSliceHeight();
            this_pose_stamped.pose.orientation.x = 0.0;
            this_pose_stamped.pose.orientation.y = 0.0;
            this_pose_stamped.pose.orientation.z = 0.0;
            this_pose_stamped.pose.orientation.w = 1.0;
            this_pose_stamped.header.frame_id = "world";
            this_pose_stamped.header.stamp = ros::Time::now();
            path.poses.push_back(this_pose_stamped);
        }
        traj_pub_.publish(path);
        ros::Duration(0.001).sleep();


        // visualization_msgs::Marker mk;
        // mk.header.frame_id = "world";
        // mk.header.stamp    = ros::Time::now();
        // mk.type            = visualization_msgs::Marker::SPHERE_LIST;
        // mk.action          = visualization_msgs::Marker::DELETE;
        // mk.id              = id;
        // traj_pub_.publish(mk);

        // mk.action             = visualization_msgs::Marker::ADD;
        // mk.pose.orientation.x = 0.0;
        // mk.pose.orientation.y = 0.0;
        // mk.pose.orientation.z = 0.0;
        // mk.pose.orientation.w = 1.0;

        // mk.color.r = color(0);
        // mk.color.g = color(1);
        // mk.color.b = color(2);
        // mk.color.a = color(3);

        // mk.scale.x = resolution;
        // mk.scale.y = resolution;
        // mk.scale.z = resolution;

        // geometry_msgs::Point pt;
        // for (int i = 0; i < int(list.size()); i++) {
        //     pt.x = list[i](0);
        //     pt.y = list[i](1);
        //     pt.z = list[i](2);
        //     mk.points.push_back(pt);
        // }
        // traj_pub_.publish(mk);
        // ros::Duration(0.001).sleep();
    }

} // namespace cane_planner
