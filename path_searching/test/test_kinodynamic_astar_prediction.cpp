#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <limits>
#include <path_searching/kinodynamic_astar.h>
#include <plan_env/sdf_map.h>

namespace fast_planner
{
class SdfProducerTestAccess
{
public:
    static void update(SDFMap& m)
    {
        m.clearAndInflateLocalMap();
        m.updateESDF3d();
    }

    static void setRawOccupiedBox(SDFMap& m,
                                  const Eigen::Vector3d& lo,
                                  const Eigen::Vector3d& hi)
    {
        Eigen::Vector3i id0, id1;
        m.posToIndex(lo, id0);
        m.posToIndex(hi, id1);
        m.boundIndex(id0);
        m.boundIndex(id1);
        for (int x = id0.x(); x <= id1.x(); ++x)
            for (int y = id0.y(); y <= id1.y(); ++y)
                for (int z = id0.z(); z <= id1.z(); ++z)
                    m.md_->occupancy_buffer_[m.toAddress(x, y, z)] = m.mp_->clamp_max_log_;
        m.md_->local_bound_min_ = Eigen::Vector3i::Zero();
        m.md_->local_bound_max_ = m.mp_->map_voxel_num_ - Eigen::Vector3i::Ones();
        update(m);
    }
};
} // namespace fast_planner

namespace cane_planner
{
class StaticMpcTestAccess
{
public:
    static LFPC::Ptr makeLfpc()
    {
        auto m = std::make_shared<LFPC>();
        m->t_sup_ = 0.35;
        m->delta_t_ = 0.07;
        m->h_ = 1.0;
        m->t_c_ = std::sqrt(m->h_ / 10.0);
        m->b_ = m->t_c_ / std::tanh(m->t_sup_ / m->t_c_);
        m->reset(Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), LEFT_LEG, 0);
        return m;
    }

    static CollisionDetection::Ptr makeOpenCollision(ros::NodeHandle& nh,
                                                     double half_x = 12.0,
                                                     double half_y = 6.0)
    {
        nh.setParam("sdf_map/resolution", 0.1);
        nh.setParam("sdf_map/signed_dist", false);
        nh.setParam("sdf_map/map_size_x", 2.0 * half_x);
        nh.setParam("sdf_map/map_size_y", 2.0 * half_y);
        nh.setParam("sdf_map/map_size_z", 4.0);
        nh.setParam("sdf_map/ground_height", -1.0);
        nh.setParam("sdf_map/default_dist", 5.0);
        nh.setParam("sdf_map/local_update_range_x", half_x);
        nh.setParam("sdf_map/local_update_range_y", half_y);
        nh.setParam("sdf_map/local_update_range_z", 3.0);
        nh.setParam("sdf_map/max_ray_length", 5.0);
        nh.setParam("sdf_map/input_min_height", 0.15);
        nh.setParam("sdf_map/input_max_height", 2.6);
        nh.setParam("sdf_map/virtual_ceil_height", 3.2);
        nh.setParam("sdf_map/obstacles_inflation", 0.2);
        nh.setParam("map_ros/is_simulation", false);
        nh.setParam("map_ros/skip_pixel", 2);

        auto c = std::make_shared<CollisionDetection>();
        c->sdf_map_.reset(new fast_planner::SDFMap);
        c->sdf_map_->initMap(nh, true, false);
        c->static_global_map_ready_ = false;
        c->static_global_esdf_ready_ = false;
        c->occupancy_only_ = false;
        c->slice_height_ = 0.0;
        c->margin_ = 0.0;
        return c;
    }
};

class KinodynamicAstarTestAccess
{
public:
    static std::shared_ptr<KinodynamicAstar> makePlanner(
        ros::NodeHandle& nh,
        const CollisionDetection::Ptr& col,
        const LFPC::Ptr& lfpc,
        bool prediction_enable,
        double pred_horizon = 2.8,
        double max_age = 0.5,
        bool human_cane_enable = false)
    {
        nh.setParam("kinastar/lambda_heu", 0.2);
        nh.setParam("kinastar/resolution_astar", 0.1);
        nh.setParam("kinastar/allocate_num", 50000);
        nh.setParam("kinastar/horizon", 200.0);
        nh.setParam("kinastar/fixed_gait", true);
        nh.setParam("kinastar/max_al", 0.40);
        nh.setParam("kinastar/max_aw", 0.10);
        nh.setParam("kinastar/max_theta", 0.7);
        nh.setParam("kinastar/weight_dyn_obs", 0.5);
        nh.setParam("kinastar/weight_steering", 0.3);
        nh.setParam("kinastar/pred_horizon", 2.0);
        nh.setParam("kinastar/ts", 0.1);
        nh.setParam("kinastar/distThresh_Dynamic", 2.2);
        nh.setParam("kinastar/dynamic_risk_enable", false);
        nh.setParam("kinastar/current_pedestrian_occupancy_enable", true);
        nh.setParam("kinastar/pedestrian_prediction_enable", prediction_enable);
        nh.setParam("kinastar/human_cane_footprint_enable", human_cane_enable);
        nh.setParam("kinastar/pedestrian_prediction_horizon", pred_horizon);
        nh.setParam("kinastar/pedestrian_max_age", max_age);
        nh.setParam("kinastar/current_pedestrian_margin", 0.03);
        nh.setParam("kinastar/robot_radius", 0.25);
        nh.setParam("human_cane/body_radius", 0.25);
        nh.setParam("human_cane/cane_length", 0.65);
        nh.setParam("human_cane/front_radius", 0.12);
        nh.setParam("manager/global_wp_arrival_radius", 0.25);
        nh.setParam("kinastar/ts_sample", 0.5);

        auto p = std::make_shared<KinodynamicAstar>();
        p->setParam(nh);
        p->setCollision(col);
        p->setModel(lfpc);
        p->init();
        return p;
    }

    static bool checkStepFootprint(const KinodynamicAstar& p,
                                   const Eigen::Vector2d& start_com,
                                   double yaw_prev,
                                   double delta_yaw,
                                   const std::vector<Eigen::Vector3d>& com_path,
                                   const std::vector<double>& step_times,
                                   const Eigen::Vector2d& end_com,
                                   double step_dur,
                                   double step_start_dt,
                                   bool check_static,
                                   bool use_pred)
    {
        return p.checkStepFootprintSafety(start_com, yaw_prev, delta_yaw, com_path, step_times,
                                          end_com, step_dur, step_start_dt, check_static, use_pred, false);
    }

    static int timeIndex(const KinodynamicAstar& p, double t)
    {
        return p.timeToIndex(t);
    }
};

class KinodynamicAstarPredictionTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        nh_ = std::make_unique<ros::NodeHandle>("/test_kin_astar_pred");
        col_ = StaticMpcTestAccess::makeOpenCollision(*nh_);
        lfpc_ = StaticMpcTestAccess::makeLfpc();
    }

    std::unique_ptr<ros::NodeHandle> nh_;
    CollisionDetection::Ptr col_;
    LFPC::Ptr lfpc_;
};

// 1. Stationary pedestrian: predicted occupancy equals current position across all future times.
TEST_F(KinodynamicAstarPredictionTest, StationaryPedestrianMatchesCurrentPosition)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5);
    planner->setDynamicObstacles(
        {Eigen::Vector3d(2.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    planner->setDynamicObstacleTiming(0.1, true, true);

    // Pedestrian half-size = 0.25 m, human radius + margin = 0.28 m -> occupied x in [1.47, 2.53]
    for (double dt : {0.0, 0.35, 1.4, 2.8, 5.0})
    {
        EXPECT_FALSE(planner->predictedPedestrianFree(Eigen::Vector2d(2.0, 0.0), dt));
        EXPECT_FALSE(planner->predictedPedestrianFree(Eigen::Vector2d(1.48, 0.0), dt));
        EXPECT_TRUE(planner->predictedPedestrianFree(Eigen::Vector2d(1.45, 0.0), dt));
        EXPECT_TRUE(planner->predictedPedestrianFree(Eigen::Vector2d(2.55, 0.0), dt));
    }
}

// 2. Constant-velocity pedestrian: exact linear prediction p(t0) + v*(t-t0) and horizon cutoff.
TEST_F(KinodynamicAstarPredictionTest, ConstantVelocityLinearPredictionAndHorizonCutoff)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5);
    // Ped starts at (0, 0), moves at (+1.0, +0.5) m/s
    planner->setDynamicObstacles(
        {Eigen::Vector3d(0.0, 0.0, 0.0)},
        {Eigen::Vector3d(1.0, 0.5, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});

    // At dt = 1.0 s -> predicted center (1.0, 0.5)
    EXPECT_TRUE(planner->predictedPedestrianFree(Eigen::Vector2d(0.0, 0.0), 1.0));
    EXPECT_FALSE(planner->predictedPedestrianFree(Eigen::Vector2d(1.0, 0.5), 1.0));
    EXPECT_FALSE(planner->predictedPedestrianFree(Eigen::Vector2d(1.52, 0.5), 1.0));
    EXPECT_TRUE(planner->predictedPedestrianFree(Eigen::Vector2d(1.55, 0.5), 1.0));

    // At dt = 2.8 s (boundary of prediction horizon) -> predicted center (2.8, 1.4)
    EXPECT_FALSE(planner->predictedPedestrianFree(Eigen::Vector2d(2.8, 1.4), 2.8));
    EXPECT_TRUE(planner->predictedPedestrianFree(Eigen::Vector2d(1.0, 0.5), 2.8));

    // Beyond prediction horizon (dt = 3.15 s > 2.8 s): moving pedestrian not extrapolated indefinitely
    EXPECT_TRUE(planner->predictedPedestrianFree(Eigen::Vector2d(3.15, 1.575), 3.15));
    EXPECT_TRUE(planner->predictedPedestrianFree(Eigen::Vector2d(2.8, 1.4), 3.15));
}

// 3. Same spatial location at different arrival times yields different dynamic judgments,
//    and 4D time indexing distinguishes states within the prediction horizon.
TEST_F(KinodynamicAstarPredictionTest, SameSpatialLocationDifferentArrivalTimes)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5);
    // Ped crosses y=0 at x=1.5 around t=1.0 s: starts at (1.5, -1.2), vy = +1.2 m/s
    planner->setDynamicObstacles(
        {Eigen::Vector3d(1.5, -1.2, 0.0)},
        {Eigen::Vector3d(0.0, 1.2, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});

    const Eigen::Vector2d query_pt(1.5, 0.0);
    // Early (t = 0.0 s): ped at y = -1.2 -> free
    EXPECT_TRUE(planner->predictedPedestrianFree(query_pt, 0.0));
    // Encounter (t = 1.0 s): ped at y = 0.0 -> occupied
    EXPECT_FALSE(planner->predictedPedestrianFree(query_pt, 1.0));
    // Late (t = 2.0 s): ped at y = +1.2 -> free again
    EXPECT_TRUE(planner->predictedPedestrianFree(query_pt, 2.0));

    // Verify 4D time bucket distinctness across dynamic steps and collapse after horizon
    EXPECT_EQ(KinodynamicAstarTestAccess::timeIndex(*planner, 0.0), 0);
    EXPECT_EQ(KinodynamicAstarTestAccess::timeIndex(*planner, 0.35), 1);
    EXPECT_EQ(KinodynamicAstarTestAccess::timeIndex(*planner, 1.05), 3);
    EXPECT_EQ(KinodynamicAstarTestAccess::timeIndex(*planner, 2.80), 8);
    EXPECT_EQ(KinodynamicAstarTestAccess::timeIndex(*planner, 3.15), 9);
    EXPECT_EQ(KinodynamicAstarTestAccess::timeIndex(*planner, 6.30), 9);
}

// 4. Mid-step collision inside a motion primitive is detected even when step endpoint is clear.
TEST_F(KinodynamicAstarPredictionTest, IntermediatePrimitiveCollisionIsDetected)
{
    // Compute exact straight first step trajectory from rest at (0,0), yaw=0
    auto ref_lfpc = StaticMpcTestAccess::makeLfpc();
    ref_lfpc->reset(Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0), RIGHT_LEG, 0);
    ref_lfpc->SetCtrlParams(Eigen::Vector3d(0.40, 0.10, 0.0));
    ref_lfpc->updateOneStep();
    const auto com_path = ref_lfpc->getStepCOMPath();
    const auto com_times = ref_lfpc->getStepCOMTimes();
    ASSERT_EQ(com_path.size(), 5u);
    ASSERT_EQ(com_times.size(), 5u);

    // Place a fast crossing pedestrian that hits sample k=2 (tau=0.21 s) dead-on,
    // while being > 0.65 m away at step endpoint k=4 (tau=0.35 s)!
    // vy = 6.0 m/s -> in 0.14 s it moves 0.84 m (> 0.25 + 0.28 = 0.53 m).
    const Eigen::Vector2d mid_pt = com_path[2].head<2>();
    const double mid_t = com_times[2];
    const Eigen::Vector2d vel(0.0, 6.0);
    const Eigen::Vector2d p0 = mid_pt - vel * mid_t;

    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5);
    planner->setDynamicObstacles(
        {Eigen::Vector3d(p0.x(), p0.y(), 0.0)},
        {Eigen::Vector3d(vel.x(), vel.y(), 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    planner->setDynamicObstacleTiming(0.0, true, true);

    // Confirm endpoint (tau=0.35 s) is collision-free while mid-step (tau=0.21 s) collides
    EXPECT_TRUE(planner->predictedPedestrianFree(com_path[4].head<2>(), com_times[4]));
    EXPECT_FALSE(planner->predictedPedestrianFree(com_path[2].head<2>(), com_times[2]));

    // Run actual search from (0,0) to straight-step endpoint: straight primitive (api=0) must NOT be chosen!
    planner->reset();
    const Eigen::Vector3d end_pos(com_path[4].x(), com_path[4].y(), 0.0);
    bool ok = planner->search(Eigen::Vector3d(0.0, 0.0, 0.0),
                              Eigen::Vector3d(0.0, 0.0, 0.0),
                              end_pos, LEFT_LEG, 0);
    if (ok)
    {
        const auto controls = planner->getControlSequence();
        ASSERT_FALSE(controls.empty());
        // If it took only 1 step with api=0, it would have hit sample k=2!
        const bool took_forbidden_straight_one_step =
            (controls.size() == 1 && std::abs(controls[0].z()) < 1e-6);
        EXPECT_FALSE(took_forbidden_straight_one_step);
    }
}

// 5. Multi-depth cumulative walking time is exact and matches LFPC stepDuration.
TEST_F(KinodynamicAstarPredictionTest, MultiDepthCumulativeTimeIsExact)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5);
    // Moving pedestrian ahead on path: starts at (3.0, 0.0), vx = -1.0 m/s
    planner->setDynamicObstacles(
        {Eigen::Vector3d(3.0, 0.0, 0.0)},
        {Eigen::Vector3d(-1.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    planner->setDynamicObstacleTiming(0.05, true, true);

    planner->reset();
    ASSERT_TRUE(planner->search(
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(3.5, 0.0, 0.0), 0, 0));
    EXPECT_EQ(planner->getLastSearchStatus(), KinodynamicAstar::STATUS_REACH_END);

    const auto node_times = planner->getNodeElapsedTimes();
    ASSERT_GE(node_times.size(), 5u);
    for (size_t d = 0; d < node_times.size(); ++d)
    {
        EXPECT_NEAR(node_times[d], static_cast<double>(d) * 0.35, 1e-9);
    }

    // Verify every CoM sample along the returned path is collision-free against predicted ped
    // within the prediction horizon (including obs_age = 0.05 s)
    const auto full_path = planner->getPath();
    ASSERT_EQ(full_path.size(), (node_times.size() - 1) * 5u);
    for (size_t idx = 0; idx < full_path.size(); ++idx)
    {
        const size_t step_idx = idx / 5;
        const size_t sub_idx = idx % 5;
        const double pred_dt = 0.05 + static_cast<double>(step_idx) * 0.35 + static_cast<double>(sub_idx + 1) * 0.07;
        EXPECT_TRUE(planner->predictedPedestrianFree(full_path[idx].head<2>(), pred_dt))
            << "Collision at path sample " << idx << " pred_dt=" << pred_dt;
    }
}

// 6. Turning prediction OFF reproduces identical legacy WPG behavior regardless of velocity.
TEST_F(KinodynamicAstarPredictionTest, LegacyModeUnchangedWhenPredictionDisabled)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, false, 2.8, 0.5);

    // Run A: zero velocity
    planner->setDynamicObstacles(
        {Eigen::Vector3d(2.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    planner->reset();
    ASSERT_TRUE(planner->search(
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(4.0, 0.0, 0.0), 0, 0));
    const auto path_a = planner->getPath();
    const auto ctrl_a = planner->getControlSequence();
    const int nodes_a = planner->getLastUsedNodeNum();

    // Run B: large velocity & stale timing should be completely ignored when prediction is off
    planner->setDynamicObstacles(
        {Eigen::Vector3d(2.0, 0.0, 0.0)},
        {Eigen::Vector3d(-1.5, 0.4, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    planner->setDynamicObstacleTiming(5.0, false, true);
    planner->reset();
    ASSERT_TRUE(planner->search(
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(4.0, 0.0, 0.0), 0, 0));
    const auto path_b = planner->getPath();
    const auto ctrl_b = planner->getControlSequence();
    const int nodes_b = planner->getLastUsedNodeNum();

    EXPECT_EQ(nodes_a, nodes_b);
    ASSERT_EQ(ctrl_a.size(), ctrl_b.size());
    ASSERT_EQ(path_a.size(), path_b.size());
    for (size_t i = 0; i < ctrl_a.size(); ++i)
        EXPECT_TRUE(ctrl_a[i].isApprox(ctrl_b[i], 1e-12));
}

// 7. Invalid / stale / future observation timestamps and malformed vectors are rejected cleanly.
TEST_F(KinodynamicAstarPredictionTest, InvalidAndStaleObservationsRejectedCleanly)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5);
    const std::vector<Eigen::Vector3d> pos{Eigen::Vector3d(2.0, 1.5, 0.0)};
    const std::vector<Eigen::Vector3d> vel{Eigen::Vector3d(-1.0, 0.0, 0.0)};
    const std::vector<Eigen::Vector3d> sz{Eigen::Vector3d(0.5, 0.5, 1.7)};

    // Stale observation (0.8 s > 0.5 s)
    planner->setDynamicObstacles(pos, vel, sz);
    planner->setDynamicObstacleTiming(0.8, true, true);
    planner->reset();
    EXPECT_FALSE(planner->search(Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(2, 0, 0)));
    EXPECT_EQ(planner->getLastSearchStatus(), KinodynamicAstar::STATUS_INVALID_DYNAMIC_OBS);

    // Future observation timestamp (negative age)
    planner->setDynamicObstacleTiming(-0.05, true, true);
    planner->reset();
    EXPECT_FALSE(planner->search(Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(2, 0, 0)));
    EXPECT_EQ(planner->getLastSearchStatus(), KinodynamicAstar::STATUS_INVALID_DYNAMIC_OBS);

    // Explicitly invalid frame flag
    planner->setDynamicObstacleTiming(0.05, false, true);
    planner->reset();
    EXPECT_FALSE(planner->search(Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(2, 0, 0)));
    EXPECT_EQ(planner->getLastSearchStatus(), KinodynamicAstar::STATUS_INVALID_DYNAMIC_OBS);

    // Non-finite velocity
    planner->setDynamicObstacles(pos, {Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0)}, sz);
    planner->setDynamicObstacleTiming(0.05, true, true);
    planner->reset();
    EXPECT_FALSE(planner->search(Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(2, 0, 0)));
    EXPECT_EQ(planner->getLastSearchStatus(), KinodynamicAstar::STATUS_INVALID_DYNAMIC_OBS);

    // Fresh valid observation succeeds
    planner->setDynamicObstacles(pos, vel, sz);
    planner->setDynamicObstacleTiming(0.10, true, true);
    planner->reset();
    EXPECT_TRUE(planner->search(Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(2, 0, 0)));
    EXPECT_EQ(planner->getLastSearchStatus(), KinodynamicAstar::STATUS_REACH_END);
}

// 8. Causal latency compensation shifts prediction origin without falsely invalidating obs age,
//    and post-search execution-epoch validation catches a step that turns colliding after delay.
TEST_F(KinodynamicAstarPredictionTest, LatencyCompensationAndPostSearchValidation)
{
    auto ref_lfpc = StaticMpcTestAccess::makeLfpc();
    ref_lfpc->reset(Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0), RIGHT_LEG, 0);
    ref_lfpc->SetCtrlParams(Eigen::Vector3d(0.40, 0.10, 0.0));
    ref_lfpc->updateOneStep();
    const auto com_path = ref_lfpc->getStepCOMPath();
    const Eigen::Vector2d step1_end = com_path.back().head<2>();

    // Pedestrian arrives at step1_end at t = 0.55 s (vy = +3.0 m/s):
    // - At t_plan (delay=0), step1 spans [0.07, 0.35] s -> ped is at y <= step1_end.y - 0.60 (FREE!)
    // - At t_exec = t_plan + 0.20 s, step1 spans [0.27, 0.55] s -> ped hits step1_end at t=0.55 s (COLLISION!)
    const Eigen::Vector2d vel(0.0, 3.0);
    const Eigen::Vector2d p0 = step1_end - vel * 0.55;

    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5);
    planner->setDynamicObstacles(
        {Eigen::Vector3d(p0.x(), p0.y(), 0.0)},
        {Eigen::Vector3d(vel.x(), vel.y(), 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});

    // (a) Plan with zero latency compensation: straight 1-step plan succeeds at t_plan
    planner->setDynamicObstacleTiming(0.0, true, true, 0.0);
    planner->reset();
    ASSERT_TRUE(planner->search(
        Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(step1_end.x(), step1_end.y(), 0.0), LEFT_LEG, 0));
    EXPECT_TRUE(planner->validateFirstStepAtExecution(0.0));
    // Post-search execution-epoch re-check at t_exec = +0.20 s MUST reject the stale step!
    EXPECT_FALSE(planner->validateFirstStepAtExecution(0.20));

    // (b) Plan with causal latency compensation = 0.20 s (and obs_age = 0.05 s):
    // obs_age = 0.05 <= 0.50 stays valid, while straight 1-step colliding at 0.25+0.35=0.60s is avoided.
    planner->setDynamicObstacleTiming(0.05, true, true, 0.20);
    EXPECT_TRUE(planner->isDynamicObservationValid());
    planner->reset();
    bool ok = planner->search(
        Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(step1_end.x(), step1_end.y(), 0.0), LEFT_LEG, 0);
    if (ok)
    {
        const auto ctrl = planner->getControlSequence();
        const bool took_colliding_straight = (ctrl.size() == 1 && std::abs(ctrl[0].z()) < 1e-6);
        EXPECT_FALSE(took_colliding_straight);
    }
}

// 9. WPG-P-H: body circle is free, but forward-extended cane tip collides with pedestrian.
TEST_F(KinodynamicAstarPredictionTest, WpgPhBodyFreeTipCollides)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5, true);
    // Robot at (0, 0), yaw = 0 -> cane tip at (0.65, 0) with radius+margin = 0.15 m.
    // Pedestrian 0.5x0.5 box at (1.00, 0.0) spans x in [0.75, 1.25]:
    // - Body circle (r=0.28) reaches x=0.28 -> clearly free!
    // - Cane tip (center 0.65, r=0.15) reaches x=0.80 -> collides!
    planner->setDynamicObstacles(
        {Eigen::Vector3d(1.00, 0.0, 0.0)},
        {Eigen::Vector3d(0.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    EXPECT_TRUE(planner->predictedPedestrianFree(Eigen::Vector2d(0.0, 0.0), 0.0));
    EXPECT_FALSE(planner->predictedPedestrianFootprintFree(Eigen::Vector2d(0.0, 0.0), 0.0, 0.0));
    // Rotating 90 deg left points cane to (0, 0.65) -> completely clear!
    EXPECT_TRUE(planner->predictedPedestrianFootprintFree(Eigen::Vector2d(0.0, 0.0), M_PI / 2.0, 0.0));
}

// 10. WPG-P-H: both body disk and tip disk are free, ONLY the connecting joint hull middle collides.
TEST_F(KinodynamicAstarPredictionTest, WpgPhBodyAndTipFreeJointMiddleCollides)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5, true);
    // Robot at (0, 0), yaw = 0. Body center=(0,0) r=0.28; tip center=(0.65,0) r=0.15.
    // Small obstacle box (0.08 x 0.08, half=0.04) at (0.38, 0.21):
    // - Distance to body center (0,0): hypot(0.34, 0.17) = 0.380 > 0.303 (body octagon max) -> body free!
    // - Distance to tip center (0.65,0): hypot(0.23, 0.17) = 0.286 > 0.162 (tip octagon max) -> tip free!
    // - Joint hull tangent from body (y~0.28 at x=0) to tip (y~0.15 at x=0.65) has y~0.204 at x=0.38,
    //   and box bottom edge is y=0.17 -> intersects joint middle hull!
    planner->setDynamicObstacles(
        {Eigen::Vector3d(0.38, 0.21, 0.0)},
        {Eigen::Vector3d(0.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.08, 0.08, 1.7)});
    // Verify both body disk and tip disk individually are outside the box:
    const Eigen::Vector2d box_c(0.38, 0.21), box_h(0.04, 0.04);
    const double body_d = ((Eigen::Vector2d(0.0, 0.0) - box_c).cwiseAbs() - box_h).cwiseMax(0.0).norm();
    const double tip_d = ((Eigen::Vector2d(0.65, 0.0) - box_c).cwiseAbs() - box_h).cwiseMax(0.0).norm();
    EXPECT_GT(body_d, 0.28 / std::cos(M_PI / 8.0));
    EXPECT_GT(tip_d, 0.15 / std::cos(M_PI / 8.0));
    EXPECT_FALSE(planner->predictedPedestrianFootprintFree(Eigen::Vector2d(0.0, 0.0), 0.0, 0.0));
}

// 11. WPG-P-H: start and end yaw poses are collision-free, but turning sweep hits pedestrian.
TEST_F(KinodynamicAstarPredictionTest, WpgPhTurnSweepCollisionDetected)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5, true);
    // Robot at (0, 0) turns from yaw = 0 to yaw = +0.7 rad (~40.1 deg).
    // Place compact obstacle at mid-arc angle 0.35 rad, distance 0.72 m: (0.676, 0.247), size 0.10 x 0.10.
    // Check that yaw=0 and yaw=0.7 are both free, while mid-arc yaw=0.35 collides!
    const double mid_ang = 0.35;
    const Eigen::Vector2d obs_pt(0.72 * std::cos(mid_ang), 0.72 * std::sin(mid_ang));
    planner->setDynamicObstacles(
        {Eigen::Vector3d(obs_pt.x(), obs_pt.y(), 0.0)},
        {Eigen::Vector3d(0.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.10, 0.10, 1.7)});
    planner->setDynamicObstacleTiming(0.0, true, true);

    EXPECT_TRUE(planner->predictedPedestrianFootprintFree(Eigen::Vector2d(0.0, 0.0), 0.0, 0.0));
    EXPECT_TRUE(planner->predictedPedestrianFootprintFree(Eigen::Vector2d(0.0, 0.0), 0.7, 0.0));
    EXPECT_FALSE(planner->predictedPedestrianFootprintFree(Eigen::Vector2d(0.0, 0.0), mid_ang, 0.0));

    // Boundary turn sweep from yaw=0 by +0.7 MUST be rejected even with empty/clear post-turn path.
    const std::vector<Eigen::Vector3d> clear_path{Eigen::Vector3d(0.0, 0.0, 0.0)};
    const std::vector<double> times{0.35};
    EXPECT_FALSE(KinodynamicAstarTestAccess::checkStepFootprint(
        *planner, Eigen::Vector2d(0.0, 0.0), 0.0, 0.7, clear_path, times,
        Eigen::Vector2d(0.0, 0.0), 0.35, 0.0, false, true));
    // Turning the opposite way (-0.7 rad) stays completely clear!
    EXPECT_TRUE(KinodynamicAstarTestAccess::checkStepFootprint(
        *planner, Eigen::Vector2d(0.0, 0.0), 0.0, -0.7, clear_path, times,
        Eigen::Vector2d(0.0, 0.0), 0.35, 0.0, false, true));
}

// 12. WPG-P-H: same spatial pose at different times produces different pedestrian collision outcomes.
TEST_F(KinodynamicAstarPredictionTest, WpgPhSameLocationDifferentTimes)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5, true);
    // Pedestrian crosses cane tip (0.65, 0.0) at t = 1.0 s with vy = +1.2 m/s.
    planner->setDynamicObstacles(
        {Eigen::Vector3d(0.85, -1.2, 0.0)},
        {Eigen::Vector3d(0.0, 1.2, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    const Eigen::Vector2d com(0.0, 0.0);
    EXPECT_TRUE(planner->predictedPedestrianFootprintFree(com, 0.0, 0.0));
    EXPECT_FALSE(planner->predictedPedestrianFootprintFree(com, 0.0, 1.0));
    EXPECT_TRUE(planner->predictedPedestrianFootprintFree(com, 0.0, 2.0));
    // Beyond 2.8 s prediction horizon, moving pedestrian is not extrapolated.
    EXPECT_TRUE(planner->predictedPedestrianFootprintFree(Eigen::Vector2d(0.0, 2.6), 0.0, 3.15));
}

// 13. WPG-P-H: static wall vs cane tip collision AND no double inflation against inflated SDFMap.
TEST_F(KinodynamicAstarPredictionTest, WpgPhStaticWallTipCollisionAndNoDoubleInflation)
{
    // Build a raw wall along y in [1.50, 1.60] (matching S4 corridor wall at y=1.55, thickness 0.1 m)
    // in an SDFMap configured with obstacles_inflation = 0.20 m.
    fast_planner::SdfProducerTestAccess::setRawOccupiedBox(
        *col_->sdf_map_, Eigen::Vector3d(-5.0, 1.52, 0.2), Eigen::Vector3d(5.0, 1.58, 1.8));
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5, true);

    // (a) Verify SDFMap inflated wall blocks legacy isTraversable at y=1.35 (within 0.20 m inflation of 1.50),
    //     while raw wall surface is at y=1.50.
    EXPECT_FALSE(col_->isTraversable(0.0, 1.35));

    // (b) Robot facing wall (yaw = +pi/2) at y = 0.80: body is 0.70 m from wall (safe for body!),
    //     but cane tip reaches y = 0.80 + 0.65 + 0.15/cos(pi/8) = 1.612 > 1.50 -> MUST collide!
    EXPECT_TRUE(col_->isTraversable(0.0, 0.80));
    EXPECT_FALSE(planner->isStaticFootprintFree(Eigen::Vector2d(0.0, 0.80), M_PI / 2.0));
    // Same position facing along corridor (yaw = 0): body max y = 0.80 + 0.303 = 1.103 < 1.50 -> SAFE!
    EXPECT_TRUE(planner->isStaticFootprintFree(Eigen::Vector2d(0.0, 0.80), 0.0));

    // (c) Verify NO double inflation:
    //     At y = 1.14, yaw = 0: body octagon reaches y = 1.14 + 0.28/cos(pi/8) = 1.443 < 1.50 (raw wall).
    //     If 0.20 m map inflation were doubly stacked, inflated wall at y=1.30 would falsely reject y=1.14!
    EXPECT_TRUE(planner->isStaticFootprintFree(Eigen::Vector2d(0.0, 1.14), 0.0));
    //     At y = 1.24, yaw = 0: body octagon reaches y = 1.543 > 1.50 (hits raw wall) -> MUST reject!
    EXPECT_FALSE(planner->isStaticFootprintFree(Eigen::Vector2d(0.0, 1.24), 0.0));
}

// 14. WPG-P-H: post-search execution-epoch re-validation rejects when latest obs causes tip collision.
TEST_F(KinodynamicAstarPredictionTest, WpgPhPostSearchValidationRejectsTipCollision)
{
    auto ref_lfpc = StaticMpcTestAccess::makeLfpc();
    ref_lfpc->reset(Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0), RIGHT_LEG, 0);
    ref_lfpc->SetCtrlParams(Eigen::Vector3d(0.40, 0.10, 0.0));
    ref_lfpc->updateOneStep();
    const Eigen::Vector2d step1_end = ref_lfpc->getStepCOMPath().back().head<2>();

    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5, true);
    // First search in clear environment -> selects straight first step to step1_end.
    planner->setDynamicObstacles({}, {}, {});
    planner->setDynamicObstacleTiming(0.0, true, true, 0.0);
    planner->reset();
    ASSERT_TRUE(planner->search(
        Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(step1_end.x(), step1_end.y(), 0.0), LEFT_LEG, 0));
    EXPECT_TRUE(planner->validateFirstStepAtExecution(0.0));

    // Latest fresh observation places pedestrian 0.90 m ahead of step1_end (hits cane tip at +0.65..+0.81,
    // while body circle at step1_end stays completely free!).
    planner->setDynamicObstacles(
        {Eigen::Vector3d(step1_end.x() + 0.90, step1_end.y(), 0.0)},
        {Eigen::Vector3d(0.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    planner->setDynamicObstacleTiming(0.02, true, true, 0.0);
    EXPECT_TRUE(planner->predictedPedestrianFree(step1_end, 0.37));
    EXPECT_FALSE(planner->validateFirstStepAtExecution(0.02));
}

// 15. WPG-P-H: active avoidance during search & safe trajectory passes with reasonable runtime.
TEST_F(KinodynamicAstarPredictionTest, WpgPhActiveAvoidanceAndPerformance)
{
    auto planner = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5, true);
    // Crossing pedestrian ahead on straight line
    planner->setDynamicObstacles(
        {Eigen::Vector3d(2.0, -1.0, 0.0)},
        {Eigen::Vector3d(0.0, 1.0, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    planner->setDynamicObstacleTiming(0.02, true, true, 0.0);

    planner->reset();
    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_TRUE(planner->search(
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(4.0, 0.0, 0.0), 0, 0));
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    EXPECT_EQ(planner->getLastSearchStatus(), KinodynamicAstar::STATUS_REACH_END);
    EXPECT_LT(ms, 500.0);

    // Every sample along returned path must satisfy full human-cane footprint clearance!
    const auto full_path = planner->getPath();
    const auto ctrls = planner->getControlSequence();
    ASSERT_EQ(full_path.size(), ctrls.size() * 5u);
    double yaw = 0.0;
    for (size_t s = 0; s < ctrls.size(); ++s)
    {
        yaw += ctrls[s].z();
        for (size_t k = 0; k < 5; ++k)
        {
            const double pred_dt = 0.02 + static_cast<double>(s) * 0.35 + static_cast<double>(k + 1) * 0.07;
            EXPECT_TRUE(planner->predictedPedestrianFootprintFree(full_path[s * 5 + k].head<2>(), yaw, pred_dt))
                << "Footprint collision at step=" << s << " k=" << k;
        }
    }
}

// 16. Regression: when human_cane_footprint_enable is OFF (default), WPG-P behavior is unchanged.
TEST_F(KinodynamicAstarPredictionTest, WpgPRegressionWhenFootprintDisabled)
{
    auto p_default = KinodynamicAstarTestAccess::makePlanner(*nh_, col_, lfpc_, true, 2.8, 0.5, false);
    EXPECT_FALSE(p_default->humanCaneFootprintEnabled());

    // Place pedestrian at (1.00, 0.0) so cane tip would collide, but body circle at (0,0) is free.
    p_default->setDynamicObstacles(
        {Eigen::Vector3d(2.5, 0.0, 0.0)},
        {Eigen::Vector3d(-1.0, 0.0, 0.0)},
        {Eigen::Vector3d(0.5, 0.5, 1.7)});
    p_default->setDynamicObstacleTiming(0.05, true, true, 0.0);
    p_default->reset();
    ASSERT_TRUE(p_default->search(
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(3.5, 0.0, 0.0), 0, 0));
    const auto path_off = p_default->getPath();
    const auto ctrl_off = p_default->getControlSequence();
    const int nodes_off = p_default->getLastUsedNodeNum();
    EXPECT_GT(nodes_off, 0);
    EXPECT_FALSE(ctrl_off.empty());
    // Re-running with explicit config OFF produces bit-exact results.
    p_default->setHumanCaneFootprintConfig(false, HumanCaneFootprint::Config{});
    p_default->reset();
    ASSERT_TRUE(p_default->search(
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(0.0, 0.0, 0.0),
        Eigen::Vector3d(3.5, 0.0, 0.0), 0, 0));
    EXPECT_EQ(nodes_off, p_default->getLastUsedNodeNum());
    ASSERT_EQ(ctrl_off.size(), p_default->getControlSequence().size());
    for (size_t i = 0; i < ctrl_off.size(); ++i)
        EXPECT_TRUE(ctrl_off[i].isApprox(p_default->getControlSequence()[i], 1e-12));
    ASSERT_EQ(path_off.size(), p_default->getPath().size());
}

} // namespace cane_planner

int main(int argc, char** argv)
{
    ros::init(argc, argv, "test_kinodynamic_astar_prediction");
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
