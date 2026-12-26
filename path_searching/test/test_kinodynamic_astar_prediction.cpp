#include <gtest/gtest.h>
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
        double max_age = 0.5)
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
        nh.setParam("kinastar/pedestrian_prediction_horizon", pred_horizon);
        nh.setParam("kinastar/pedestrian_max_age", max_age);
        nh.setParam("kinastar/current_pedestrian_margin", 0.03);
        nh.setParam("kinastar/robot_radius", 0.25);
        nh.setParam("manager/global_wp_arrival_radius", 0.25);
        nh.setParam("kinastar/ts_sample", 0.5);

        auto p = std::make_shared<KinodynamicAstar>();
        p->setParam(nh);
        p->setCollision(col);
        p->setModel(lfpc);
        p->init();
        return p;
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

} // namespace cane_planner

int main(int argc, char** argv)
{
    ros::init(argc, argv, "test_kinodynamic_astar_prediction");
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
