#include <gtest/gtest.h>
#include <chrono>
#include <array>
#include <iostream>
#include <path_searching/mpc_controller.h>

namespace fast_planner {
class SdfProducerTestAccess { public: static void update(SDFMap& m) { m.clearAndInflateLocalMap(); m.updateESDF3d(); } };
}

namespace cane_planner
{
// Fixture access initializes domain state without a ROS parameter server. All
// decisions below run the production plan(), sampling, LFPC and map queries.
class StaticMpcTestAccess
{
public:
    static LFPC::Ptr model()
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

    static CollisionDetection::Ptr map(bool block_foot = false, bool block_com = false)
    {
        auto c = std::make_shared<CollisionDetection>();
        c->static_global_map_ready_ = true;
        c->static_map_resolution_ = 0.005;
        c->static_map_inv_resolution_ = 200.0;
        c->static_origin_ = Eigen::Vector2d(-2.0, -2.0);
        c->static_size_ = Eigen::Vector2i(800, 800);
        c->static_require_known_region_ = false;
        c->static_inflated_.assign(800 * 800, 0);
        for (int x = 0; x < 800; ++x)
            for (int y = 0; y < 800; ++y)
            {
                const Eigen::Vector2d p = c->static_origin_ +
                    0.005 * Eigen::Vector2d(x + 0.5, y + 0.5);
                if ((block_foot && (p - Eigen::Vector2d(-0.25, 0.0)).norm() < 0.045) ||
                    (block_com && p.x() > 0.01))
                    c->static_inflated_[c->staticToAddress(Eigen::Vector2i(x, y))] = 1;
            }
        return c;
    }

    static void configure(MpcController &c)
    {
        c.cfg_.horizon_steps = 1;
        c.cfg_.nominal_al = 0.25;
        c.cfg_.nominal_aw = 0.0; // Existing obstacle fixtures assume zero lateral gait.
        c.cfg_.num_samples = 64;c.cfg_.mpc_iters = 2;
        c.rng_.seed(17);c.normal_dist_.reset();
        c.cfg_.w_goal = c.cfg_.w_steer = c.cfg_.w_dapi = 0.0;
    }

    static void horizon(MpcController& c,int horizon) {c.cfg_.horizon_steps=horizon;c.cfg_.w_goal=10.;c.cfg_.goal_arrival_threshold=0.;}
    static void setWarm(MpcController& c, const std::vector<double>& w) {c.warm_start_=w;}
    static void sampling(MpcController& c,int count,int iterations,double sigma=.15) {c.cfg_.num_samples=count;c.cfg_.mpc_iters=iterations;c.cfg_.sigma_api=sigma;}
    static void seed(MpcController& c,int value) {c.rng_.seed(value);c.normal_dist_.reset();c.uniform_dist_.reset();}
    static void horizonTurnLimit(MpcController& c, bool enable, double limit_deg = 45.0) {
        c.cfg_.horizon_turn_limit_enable = enable;
        c.cfg_.max_turn_deg = limit_deg;
    }
    static void dualCenterSampling(MpcController& c, bool enable) {
        c.cfg_.dual_center_sampling_enable = enable;
    }
    static void unifiedCorridorPenalty(MpcController& c, bool enable, double w = 3.0, double eps = 0.02) {
        c.cfg_.unified_corridor_penalty_enable = enable;
        c.cfg_.unified_corridor_penalty_weight = w;
        c.cfg_.unified_corridor_penalty_eps = eps;
    }
    static void prepareBoundary(MpcController& c) { c.prepareCorridorBoundary(); }
    static MpcController::Rollout rolloutFull(
        MpcController& c, const LFPC& base, const std::vector<double>& u,
        const Eigen::Vector3d& goal, bool allow_spatial_violation) {
        return c.rolloutSequence(base, u, goal, nullptr, 0., nullptr, allow_spatial_violation);
    }
    static const std::vector<double>& secondary(const MpcController& c) { return c.secondary_center_; }
    static std::vector<MpcController::ControlSequence> sampleDual(
        MpcController& c, const MpcController::ControlSequence& a,
        const MpcController::ControlSequence& b, size_t& split_a) {
        return c.sampleDualCenterSequences(a, b, split_a);
    }
    static std::vector<double> weighted(MpcController& c, const std::vector<MpcController::ControlSequence>& s,
                                        const std::vector<double>& w) { return c.weightedUpdate(s, w); }
    static const std::vector<double>& warm(MpcController& c) {return c.warm_start_;}
    static std::vector<double> weights(MpcController& c,const std::vector<double>& costs) {return c.computeWeights(costs);}
    static double rolloutCost(MpcController& c,const LFPC& base,const std::vector<double>& u,const Eigen::Vector3d& goal) {return c.rolloutSequence(base,u,goal,nullptr,0.).cost;}
    static bool inCorridorAt(const MpcController& c,const Eigen::Vector2d& position,double time) {return c.corridorFree(position,time);}
    static double timedCorridorPenalty(const MpcController& c,const Eigen::Vector2d& position,double time,
                                       bool require_spatial_union = true) {
        return c.timedCorridorPenalty(position,time,require_spatial_union ?
            MpcController::TimedPoint::Com : MpcController::TimedPoint::CaneTip);
    }
    static void timedPenaltyOnly(MpcController& c,double weight = 6.) {
        c.cfg_.w_goal=0.;c.cfg_.w_steer=0.;c.cfg_.w_dapi=0.;
        c.cfg_.timed_corridor_violation_weight=weight;
    }
    static auto goalSectionScore(const MpcController& c, const std::vector<Eigen::Vector3d>& points,
                                 const std::vector<double>& times) {
        MpcController::Rollout rollout;
        rollout.path=points;
        rollout.times=times;
        return c.goalSectionScore(Eigen::Vector2d::Zero(),rollout);
    }
    static auto samples(MpcController& c,const std::vector<double>& mean,const std::vector<double>& incumbent) {return c.sampleSequences(mean,incumbent);}
    static void temperature(MpcController& c,double value) {c.cfg_.temperature=value;}
    static void coldStartBudget(MpcController& c) {
        c.cfg_.horizon_steps=8;c.cfg_.num_samples=256;c.cfg_.mpc_iters=2;
        c.cfg_.nominal_al=.4;c.cfg_.w_goal=25.;c.cfg_.w_steer=.5;c.cfg_.w_dapi=.2;
        c.cfg_.goal_arrival_threshold=.2;seed(c,0);
    }
    static void timedEnable(MpcController& c,bool value) {c.cfg_.timed_collision_enable=value;}
    static void timedRolloutReject(MpcController& c) {c.cfg_.timed_rollout_reject=true;}
    static void passingMode(MpcController& c,bool enabled) {c.cfg_.passing_mode_enable=enabled;}
    static MpcController::PassingIteration passingGroup(const MpcController& c,
            const std::vector<double>& costs, const std::vector<int>& modes) {
        return c.selectPassingGroup(costs,modes);
    }
    static int classifyPassingPath(MpcController& c, const std::vector<Eigen::Vector2d>& points,
                                   const TimedPedestrianCollision::Obstacle& obstacle, double age) {
        MpcController::Rollout rollout;
        c.timed_root_=points.front();
        c.timed_observation_age_=age;
        for (size_t i=1; i<points.size(); ++i) {
            rollout.path.emplace_back(points[i].x(),points[i].y(),0.);
            rollout.times.push_back(double(i));
        }
        return c.passingMode(rollout,obstacle);
    }
    static void marginCost(MpcController& c, bool enable, double corridor_weight=6.) {
        c.cfg_.margin_cost_enable=enable;
        c.cfg_.w_corridor_margin=corridor_weight;
    }
    static void footprint(MpcController& c,bool value) {c.cfg_.footprint.enabled=value;}
    static void straightSampling(MpcController& c) {c.cfg_.sigma_api=0.;}
    static void nominalWidth(MpcController& c,double width) {c.cfg_.nominal_aw=width;}
    static CollisionDetection::Ptr wideMap() {auto c=map();c->static_origin_=Eigen::Vector2d(-10,-10);c->static_map_resolution_=.025;c->static_map_inv_resolution_=40.;return c;}
    static void suffixCost(MpcController& c) {c.cfg_.horizon_steps=10;c.cfg_.w_steer=.5;c.cfg_.w_dapi=.7;c.cfg_.w_goal=10.;c.cfg_.goal_arrival_threshold=.2;}
    static void steeringCost(MpcController &c) { c.cfg_.w_steer = 0.5; }

    static void corridorGrid(CollisionDetection& c)
    {
        c.static_global_map_ready_ = true;
        c.static_global_esdf_ready_ = false;
        c.static_origin_ = Eigen::Vector2d::Zero();
        c.static_size_ = Eigen::Vector2i(4,4);
        c.static_map_resolution_ = .25;
        c.static_map_inv_resolution_ = 4.;
        c.static_inflated_.assign(16,0);
        c.static_known_inflated_.assign(16,1);
        c.static_inflated_[c.staticToAddress(Eigen::Vector2i(1,1))] = 1;
        c.static_known_inflated_[c.staticToAddress(Eigen::Vector2i(2,1))] = 0;
        c.static_require_known_region_ = false; // Preserve the backend's optional known-region policy.
        Eigen::Vector2d origin; Eigen::Vector2i size; double res;
        std::vector<uint8_t> blocked; std::string reason;
        ASSERT_TRUE(c.getStaticCorridorGrid(Eigen::Vector2d(-1,-1),Eigen::Vector2d(2,2),origin,res,size,blocked,reason));
        EXPECT_TRUE(origin.isZero()); EXPECT_EQ(size,Eigen::Vector2i(4,4));
        EXPECT_DOUBLE_EQ(res,.25); EXPECT_EQ(blocked[1*4+1],1); EXPECT_EQ(blocked[1*4+2],0); EXPECT_EQ(blocked[0],0);
        c.static_require_known_region_ = true;
        ASSERT_TRUE(c.getStaticCorridorGrid(Eigen::Vector2d(0,0),Eigen::Vector2d(1,1),origin,res,size,blocked,reason));
        EXPECT_EQ(blocked[1*4+2],1);

        c.static_origin_ = Eigen::Vector2d(-5., -2.);
        c.static_map_resolution_ = .1;
        c.static_map_inv_resolution_ = 10.;
        CollisionDetection::MapRevision revision{99, 99};
        ASSERT_TRUE(c.getStaticCorridorGrid({-4.86, -1.88}, {-4.5, -1.72}, origin, res, size, blocked, reason, &revision));
        EXPECT_EQ(origin, Eigen::Vector2d(-4.9, -1.9));
        EXPECT_EQ(size, Eigen::Vector2i(4, 2));
        EXPECT_EQ(blocked, (std::vector<uint8_t>{1, 1, 0, 1, 0, 0, 0, 1}));
        EXPECT_EQ(revision, c.getStaticMapRevision());

        c.static_global_esdf_ready_ = true;
        c.global_esdf_origin_ = Eigen::Vector3d(0,0,-1);
        c.global_esdf_size_ = Eigen::Vector3i(4,4,12);
        c.global_esdf_resolution_ = .25; c.global_esdf_inv_resolution_ = 4.;
        c.global_esdf_distance_.assign(4*4*12,2.);
        for(int z=0;z<12;++z)c.global_esdf_distance_[c.globalToAddress(Eigen::Vector3i(3,2,z))]=0.;
        ASSERT_TRUE(c.getStaticCorridorGrid(Eigen::Vector2d(0,0),Eigen::Vector2d(1,1),origin,res,size,blocked,reason));
        for(int y=0;y<4;++y)for(int x=0;x<4;++x)
            EXPECT_EQ(blocked[y*4+x],!c.isStaticTraversable((x+.5)*.25,(y+.5)*.25));
        EXPECT_EQ(blocked[2*4+3],1); EXPECT_EQ(blocked[1*4+1],0); // ESDF precedence
        c.static_global_esdf_ready_ = c.static_global_map_ready_ = false;
        EXPECT_FALSE(c.getStaticCorridorGrid(Eigen::Vector2d(0,0),Eigen::Vector2d(1,1),origin,res,size,blocked,reason));
        EXPECT_EQ(reason,"MAP_UNAVAILABLE");
    }

    static void localProducer(CollisionDetection& c,bool signed_distance=false)
    {
        ros::NodeHandle nh("/firi_local_producer_test");
        nh.setParam("sdf_map/resolution", .1);
        nh.setParam("sdf_map/signed_dist", signed_distance);
        nh.setParam("sdf_map/map_size_x", 6.); nh.setParam("sdf_map/map_size_y", 6.); nh.setParam("sdf_map/map_size_z", 4.);
        nh.setParam("sdf_map/ground_height", -1.);
        nh.setParam("sdf_map/local_update_range_x", 5.5); nh.setParam("sdf_map/local_update_range_y", 5.5); nh.setParam("sdf_map/local_update_range_z", 4.5);
        nh.setParam("sdf_map/max_ray_length", 5.); nh.setParam("sdf_map/input_min_height", .15); nh.setParam("sdf_map/input_max_height", 2.6);
        nh.setParam("sdf_map/obstacles_inflation", .1); nh.setParam("map_ros/is_simulation", false);
        nh.setParam("map_ros/skip_pixel", 2);
        c.sdf_map_.reset(new SDFMap); c.sdf_map_->initMap(nh);
        c.static_global_map_ready_=c.static_global_esdf_ready_=false;
        c.slice_height_=0.; c.margin_=.1;
        pcl::PointCloud<pcl::PointXYZ> cloud;
        cloud.push_back(pcl::PointXYZ(1.05,.05,.45));
        cloud.push_back(pcl::PointXYZ(1.05,1.05,.05)); // filtered before ray fusion
        for(int i=0;i<3;++i)c.sdf_map_->inputPointCloud(cloud,cloud.size(),Eigen::Vector3d(.05,.05,.45));
        fast_planner::SdfProducerTestAccess::update(*c.sdf_map_);
        EXPECT_EQ(c.sdf_map_->getOccupancy(Eigen::Vector3d(1.05,1.05,.05)),SDFMap::UNKNOWN);
        EXPECT_EQ(c.sdf_map_->getOccupancy(Eigen::Vector3d(1.05,.05,.45)),SDFMap::OCCUPIED);
        EXPECT_FALSE(c.isTraversable(1.05,.05));
        EXPECT_TRUE(c.isTraversable(-1.05,-1.05)); // existing optimistic unknown semantics
        const auto first_revision=c.getStaticMapRevision();
        fast_planner::SdfProducerTestAccess::update(*c.sdf_map_);
        EXPECT_EQ(first_revision,c.getStaticMapRevision()); // identical ESDF values keep the certificate
        c.sdf_map_->setOccupied(Eigen::Vector3d(.55,.05,.45));
        c.sdf_map_->updateESDF3d();
        EXPECT_NE(first_revision,c.getStaticMapRevision());
        EXPECT_FALSE(c.isTraversable(.55,.05));
        Eigen::Vector2d origin; Eigen::Vector2i size; double res;std::vector<uint8_t> blocked;std::string reason;
        ASSERT_TRUE(c.getStaticCorridorGrid(Eigen::Vector2d(-2,-2),Eigen::Vector2d(2,2),origin,res,size,blocked,reason));
        int free_count=0;
        for(int y=0;y<size.y();++y)for(int x=0;x<size.x();++x){
            Eigen::Vector2d p=origin+res*Eigen::Vector2d(x+.5,y+.5);
            EXPECT_EQ(blocked[y*size.x()+x],!c.isTraversable(p.x(),p.y()));
            if(!blocked[y*size.x()+x])++free_count;
        }
        EXPECT_GT(free_count,0);
        EXPECT_FALSE(c.getStaticCorridorGrid(Eigen::Vector2d(20,20),Eigen::Vector2d(21,21),origin,res,size,blocked,reason));
        CollisionDetection::MapRevision snapshot_revision;
        ASSERT_TRUE(c.getStaticCorridorGrid(Eigen::Vector2d(-2,-2),Eigen::Vector2d(2,2),origin,res,size,blocked,reason,&snapshot_revision));
        EXPECT_EQ(snapshot_revision,c.getStaticMapRevision());
        c.static_global_map_ready_=true; // the selected fixed map ignores local ESDF changes
        const auto fixed_revision=c.getStaticMapRevision();
        c.sdf_map_->resetBuffer();
        EXPECT_EQ(fixed_revision,c.getStaticMapRevision());
        c.static_global_map_ready_=false;
        EXPECT_NE(snapshot_revision,c.getStaticMapRevision());
        const auto before_replacement=c.getStaticMapRevision();
        auto replacement=c.sdf_map_;c.setMap(replacement);
        EXPECT_NE(before_replacement,c.getStaticMapRevision());
    }

    static void resolutionBackends(CollisionDetection &c)
    {
        c.static_global_map_ready_ = true;
        c.static_map_resolution_ = 0.08;
        EXPECT_DOUBLE_EQ(c.getStaticQueryResolution(), 0.08);
        c.static_global_esdf_ready_ = true;
        c.global_esdf_resolution_ = 0.12;
        EXPECT_DOUBLE_EQ(c.getStaticQueryResolution(), 0.12);
    }
};
}

using namespace cane_planner;

static ConvexCorridor::Segment box(double xmin = -1.0, double xmax = 1.0,
                                   double ymin = -1.0, double ymax = 1.0)
{
    ConvexCorridor::Segment s;
    s.center = Eigen::Vector2d((xmin + xmax) / 2.0, (ymin + ymax) / 2.0);
    s.static_feasible = true;
    s.halfspaces = {{Eigen::Vector2d(1, 0), xmax}, {Eigen::Vector2d(-1, 0), -xmin},
                    {Eigen::Vector2d(0, 1), ymax}, {Eigen::Vector2d(0, -1), -ymin}};
    return s;
}
TEST(FootprintMpcRuntime, FutureCaneMayLeaveSpatialCorridorWhileComRemainsInside) {
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::footprint(c,true);
    StaticMpcTestAccess::straightSampling(c);
    const auto region=box(-1,.85);
    c.setCollision(StaticMpcTestAccess::map());c.setConvexCorridor({region});
    auto model=StaticMpcTestAccess::model();c.plan(model,Eigen::Vector3d(2,0,0));
    ASSERT_TRUE(c.lastPlanValid());ASSERT_FALSE(c.getBestPath().empty());
    const auto shape=HumanCaneFootprint::relative(c.footprintConfig(),0.);
    EXPECT_TRUE(ConvexCorridor::containsFootprint(region,model->getCOMPos().head<2>(),shape));
    const auto endpoint=c.getBestPath().back().head<2>().eval();
    EXPECT_TRUE(ConvexCorridor::contains(region,endpoint));
    EXPECT_FALSE(ConvexCorridor::containsFootprint(region,endpoint,shape));
    EXPECT_EQ(c.getBestPath().size(),c.getBestYaws().size());EXPECT_EQ(c.getBestTimes().size(),c.getBestYaws().size());
}
TEST(FootprintMpcRuntime, CaneOnlyTimedCollisionAndExecutionAge) {
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::footprint(c,true);
    StaticMpcTestAccess::straightSampling(c);c.setCollision(StaticMpcTestAccess::map());c.setConvexCorridor({box()});
    const TimedPedestrianCollision::Polygon obstacle{{.7,.49},{.74,.49},{.74,.53},{.7,.53}};
    ASSERT_TRUE(c.setTimedPedestrians({{obstacle,Eigen::Vector2d(0,-1)}},0.));
    c.plan(StaticMpcTestAccess::model(),Eigen::Vector3d(2,0,0));ASSERT_TRUE(c.lastPlanValid());
    EXPECT_TRUE(c.revalidateTimedPath(.5,MpcController::AdmissionMode::Walking));
    EXPECT_FALSE(c.getDebugMetrics().timed_execution_checked);
    EXPECT_FALSE(c.collisionWitness().valid);
    EXPECT_TRUE(c.revalidateTimedPath(.5,MpcController::AdmissionMode::StopRecovery));
    EXPECT_TRUE(c.lastPlanValid());
    EXPECT_TRUE(c.getDebugMetrics().timed_execution_checked);
    EXPECT_TRUE(c.collisionWitness().valid);EXPECT_FALSE(c.getDebugMetrics().timed_execution_safe);
    EXPECT_FALSE(c.revalidateTimedPath(.5));EXPECT_FALSE(c.lastPlanValid());
    EXPECT_TRUE(c.collisionWitness().valid);EXPECT_NEAR(c.collisionWitness().com.norm(),0.,1e-12);
}

static void expectExecutedPath(MpcController &c, const LFPC::Ptr &m,
                               const Eigen::Vector3d &command)
{
    LFPC replay;
    replay.copyState(*m);
    replay.SetCtrlParams(command);
    replay.updateOneStep();
    const auto expected = replay.getStepCOMPath();
    const auto actual = c.getBestPath();
    ASSERT_EQ(actual.size(), expected.size());
    ASSERT_FALSE(actual.empty());
    for (size_t i = 0; i < actual.size(); ++i)
        EXPECT_NEAR((actual[i] - expected[i]).norm(), 0.0, 1e-12);
}

TEST(StaticMpcRuntime, MissingInvalidAndClearedCorridorStop)
{
    MpcController c;
    StaticMpcTestAccess::configure(c);
    c.setCollision(StaticMpcTestAccess::map());
    const auto m = StaticMpcTestAccess::model();
    const Eigen::Vector3d goal(2, 0, 0);
    EXPECT_TRUE(c.plan(m, goal).isZero());
    EXPECT_FALSE(c.lastPlanValid());
    auto invalid = box();
    invalid.static_feasible = false;
    c.setConvexCorridor({invalid});
    EXPECT_TRUE(c.plan(m, goal).isZero());
    EXPECT_FALSE(c.lastPlanValid());
    c.setConvexCorridor({box()});
    c.plan(m, goal);
    ASSERT_TRUE(c.lastPlanValid());
    ASSERT_FALSE(c.getBestFootsteps().empty());
    c.clearConvexCorridor();
    EXPECT_TRUE(c.plan(m, goal).isZero());
    EXPECT_FALSE(c.lastPlanValid());
    EXPECT_TRUE(c.getBestPath().empty());
    EXPECT_TRUE(c.getBestFootsteps().empty());
}

TEST(StaticMpcRuntime, WeightedCommandMatchesExecutedAction)
{
    MpcController c;StaticMpcTestAccess::configure(c);
    c.setCollision(StaticMpcTestAccess::map());c.setConvexCorridor({box()});
    auto m=StaticMpcTestAccess::model();const auto command=c.plan(m,Eigen::Vector3d(2,0,0));
    ASSERT_TRUE(c.lastPlanValid());const auto d=c.getDebugMetrics();
    EXPECT_TRUE(d.weighted_checked);EXPECT_FALSE(d.weighted_fallback);
    EXPECT_EQ(128,d.valid_trajectory_count);EXPECT_EQ(128,d.num_samples);
    EXPECT_DOUBLE_EQ(1.,d.valid_sample_ratio);EXPECT_DOUBLE_EQ(0.,d.executed_total_cost);
    expectExecutedPath(c,m,command);
}

TEST(StaticMpcRuntime, CertifiedCorridorDoesNotRequirePointMapQueries)
{
    MpcController c;StaticMpcTestAccess::configure(c);
    // FIRI's caller owns the map certificate; the rollout needs only its regions.
    c.setConvexCorridor({box()});
    const auto model=StaticMpcTestAccess::model();
    const auto command=c.plan(model,Eigen::Vector3d(2,0,0));
    ASSERT_TRUE(c.lastPlanValid());
    expectExecutedPath(c,model,command);
}

TEST(StaticMpcRuntime, FootMustBelongToCorridorUnionEvenWhenMapIsFree)
{
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::straightSampling(c);
    c.setCollision(StaticMpcTestAccess::map());c.setConvexCorridor({box(-.2,1.)});
    const auto model=StaticMpcTestAccess::model();
    c.plan(model,Eigen::Vector3d(2,0,0));
    EXPECT_FALSE(c.lastPlanValid());
    EXPECT_GT(c.getDebugMetrics().convex_corridor_reject_count,0);
    // The foot may occupy another region than the COM; only union membership matters.
    c.setConvexCorridor({box(-.2,1.),box(-.4,-.15)});
    c.plan(model,Eigen::Vector3d(2,0,0));
    EXPECT_TRUE(c.lastPlanValid());
}

TEST(StaticMpcRuntime, WeightedFootOutsideUnionFallsBackToVerifiedSampleReproducibly)
{
    MpcController a,b;auto m=StaticMpcTestAccess::model();auto collision=StaticMpcTestAccess::map(true);
    for(auto* c:{&a,&b}) {
        StaticMpcTestAccess::configure(*c);StaticMpcTestAccess::sampling(*c,64,1,.35);
        c->setCollision(collision);
        c->setConvexCorridor({box(-.20,1.),box(-1.,-.295),box(-1.,1.,.045,1.),box(-1.,1.,-1.,-.045)});
    }
    const auto expected=a.plan(m,Eigen::Vector3d(2,0,0));const auto actual=b.plan(m,Eigen::Vector3d(2,0,0));
    ASSERT_TRUE(a.lastPlanValid());ASSERT_TRUE(b.lastPlanValid());EXPECT_EQ(expected,actual);
    EXPECT_TRUE(a.getDebugMetrics().weighted_checked);EXPECT_TRUE(a.getDebugMetrics().weighted_fallback);
    EXPECT_EQ(1,a.optimizationEvidence().weighted_rejects);
    EXPECT_GT(a.getDebugMetrics().convex_corridor_reject_count,0);expectExecutedPath(a,m,expected);
    LFPC replay;replay.copyState(*m);replay.SetCtrlParams(expected);replay.updateOneStep();
    ASSERT_EQ(1u,a.getBestFootsteps().size());
    EXPECT_EQ(replay.getFootPosition(),a.getBestFootsteps().front().position);
    EXPECT_EQ(replay.getSupportFeet()==LEFT_LEG?RIGHT_LEG:LEFT_LEG,a.getBestFootsteps().front().side);
}

TEST(StaticMpcRuntime, WeightedMeanAcrossNonconvexUnionIsRechecked)
{
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::sampling(c,64,1,.35);
    c.setCollision(StaticMpcTestAccess::map());
    c.setConvexCorridor({box(-1,.025),box(-1,1,.006,1),box(-1,1,-1,-.006)});
    auto m=StaticMpcTestAccess::model();const auto command=c.plan(m,Eigen::Vector3d(2,0,0));
    ASSERT_TRUE(c.lastPlanValid());EXPECT_TRUE(c.getDebugMetrics().weighted_fallback);
    EXPECT_EQ(1,c.optimizationEvidence().weighted_rejects);
    EXPECT_GT(c.getDebugMetrics().convex_corridor_reject_count,0);
    expectExecutedPath(c,m,command);
}

TEST(StaticMpcRuntime, EverySampleOutsideUnionStops)
{
        MpcController c;StaticMpcTestAccess::configure(c);
        c.setCollision(StaticMpcTestAccess::map());
        c.setConvexCorridor({box(-.001,.001)});
        EXPECT_TRUE(c.plan(StaticMpcTestAccess::model(),Eigen::Vector3d(2,0,0)).isZero());
        EXPECT_FALSE(c.lastPlanValid());EXPECT_FALSE(c.getDebugMetrics().weighted_checked);
        EXPECT_EQ(0,c.getDebugMetrics().valid_trajectory_count);
        EXPECT_TRUE(c.getBestPath().empty());EXPECT_TRUE(StaticMpcTestAccess::warm(c).empty());
}

TEST(StaticMpcRuntime, ContinuousOptimizationImprovesCostAndReplaysFullState)
{
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::horizon(c,5);
    StaticMpcTestAccess::sampling(c,256,3,.25);
    c.setCollision(StaticMpcTestAccess::wideMap());c.setConvexCorridor({box(-9,9,-9,9)});
    auto model=StaticMpcTestAccess::model();const auto state=model->getState();const auto pos=model->getCOMPos();
    const Eigen::Vector3d goal(1,1,0);
    const double initial=StaticMpcTestAccess::rolloutCost(c,*model,std::vector<double>(5,0.),goal);
    const auto command=c.plan(model,goal);ASSERT_TRUE(c.lastPlanValid());
    EXPECT_EQ(state,model->getState());EXPECT_EQ(pos,model->getCOMPos());
    EXPECT_TRUE(c.getDebugMetrics().weighted_checked);EXPECT_FALSE(c.getDebugMetrics().weighted_fallback);
    EXPECT_LT(c.getDebugMetrics().executed_total_cost,initial);
    const auto& e=c.optimizationEvidence();EXPECT_EQ(3,e.iterations);EXPECT_EQ(768,e.evaluated);
    ASSERT_EQ(3u,e.best_verified_costs.size());
    for(size_t i=1;i<e.best_verified_costs.size();++i)EXPECT_LE(e.best_verified_costs[i],e.best_verified_costs[i-1]);
    const auto& controls=c.getBestControls();ASSERT_EQ(5u,controls.size());
    const auto& footsteps=c.getBestFootsteps();ASSERT_EQ(controls.size(),footsteps.size());
    EXPECT_DOUBLE_EQ(command.z(),controls.front());
    EXPECT_GT(std::abs(command.z()/(3.14159265358979323846/12.)-std::round(command.z()/(3.14159265358979323846/12.))),1e-4);
    LFPC replay;replay.copyState(*model);std::vector<Eigen::Vector3d> path;
    for(size_t i=0;i<controls.size();++i) {
        const double action=controls[i];
        replay.SetCtrlParams(Eigen::Vector3d(command.x(),command.y(),action));replay.updateOneStep();
        EXPECT_EQ(replay.getFootPosition(),footsteps[i].position);
        EXPECT_DOUBLE_EQ(replay.getNextIterState()(2),footsteps[i].yaw);
        EXPECT_EQ(replay.getSupportFeet()==LEFT_LEG?RIGHT_LEG:LEFT_LEG,footsteps[i].side);
        if(i>0) { EXPECT_NE(footsteps[i-1].side,footsteps[i].side); }
        const auto step=replay.getStepCOMPath();path.insert(path.end(),step.begin(),step.end());replay.prepareNextStep();
    }
    ASSERT_EQ(path.size(),c.getBestPath().size());
    for(size_t i=0;i<path.size();++i)EXPECT_NEAR(0.,(path[i]-c.getBestPath()[i]).norm(),1e-12);
    EXPECT_DOUBLE_EQ(c.getDebugMetrics().executed_total_cost,StaticMpcTestAccess::rolloutCost(c,*model,controls,goal));
    EXPECT_TRUE(e.reroll_valid);
    c.reset();EXPECT_TRUE(c.getBestFootsteps().empty());
}

TEST(StaticMpcRuntime, NominalFootWidthUsesModelPlacementsAndPhysicalLeftRight)
{
    for(double yaw:{0.,.7,-1.2}) {
        MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::horizon(c,10);
        StaticMpcTestAccess::nominalWidth(c,MpcController::Config().nominal_aw);
        StaticMpcTestAccess::straightSampling(c);
        c.setCollision(StaticMpcTestAccess::wideMap());c.setConvexCorridor({box(-9,9,-9,9)});
        auto model=StaticMpcTestAccess::model();
        model->reset(Eigen::Vector3d(0,0,yaw),Eigen::Vector3d::Zero(),LEFT_LEG,0);
        const Eigen::Vector2d forward(std::cos(yaw),std::sin(yaw)),left(-std::sin(yaw),std::cos(yaw));
        const auto command=c.plan(model,Eigen::Vector3d(5*forward.x(),5*forward.y(),0));
        ASSERT_TRUE(c.lastPlanValid());EXPECT_DOUBLE_EQ(.1,command.y());
        const auto& feet=c.getBestFootsteps();ASSERT_EQ(10u,feet.size());
        LFPC replay;replay.copyState(*model);
        for(size_t i=0;i<feet.size();++i) {
            const Eigen::Vector2d root=replay.getCOMPos().head<2>();
            replay.SetCtrlParams(command);replay.updateOneStep();
            EXPECT_TRUE(feet[i].position.isApprox(replay.getFootPosition(),1e-12));
            const double lateral=(feet[i].position-root).dot(left);
            if(feet[i].side==LEFT_LEG) { EXPECT_GT(lateral,0.); }
            else { EXPECT_EQ(RIGHT_LEG,feet[i].side);EXPECT_LT(lateral,0.); }
            if(i>=3) {
                const double width=std::abs((feet[i].position-feet[i-1].position).dot(left));
                // At a complete support phase, the lateral velocity term adds
                // aw*cosh(T/t_c) to each alternating foot offset.
                const double expected=2.*command.y()*(1.+std::cosh(model->stepDuration()/std::sqrt(.1)));
                EXPECT_NEAR(expected,width,1e-10);
                EXPECT_NE(feet[i].side,feet[i-1].side);
            }
            replay.prepareNextStep();
        }
        EXPECT_LT(std::abs(replay.getCOMPos().head<2>().dot(left)),.10);
    }
}

TEST(StaticMpcRuntime, StableWeightsExcludeAllUnsafeInputs)
{
    MpcController c;const double inf=std::numeric_limits<double>::infinity();
    const auto w=StaticMpcTestAccess::weights(c,{inf,1e9,1e9+.4,NAN});
    EXPECT_DOUBLE_EQ(0.,w[0]);EXPECT_DOUBLE_EQ(0.,w[3]);
    EXPECT_NEAR(1.,w[1]+w[2],1e-12);EXPECT_NEAR(std::exp(-1.),w[2]/w[1],1e-6);
    EXPECT_EQ(std::vector<double>({0.,0.}),StaticMpcTestAccess::weights(c,{inf,NAN}));
}

TEST(StaticMpcRuntime, LargeTurnPassesPlanningAndRetainsTimedSweep)
{
    MpcController controller;
    StaticMpcTestAccess::configure(controller);
    StaticMpcTestAccess::horizonTurnLimit(controller,false);
    StaticMpcTestAccess::footprint(controller, true);
    controller.setConvexCorridor({box(-2.,2.,-2.,2.)});
    const auto model = StaticMpcTestAccess::model();
    const auto samples = StaticMpcTestAccess::samples(controller, {0.}, {});
    const double old_limit = std::acos(-1.) / 6.;
    EXPECT_TRUE(std::any_of(samples.begin(), samples.end(),
        [old_limit](const auto& sample) {return std::abs(sample.front()) > old_limit;}));

    StaticMpcTestAccess::sampling(controller, 1, 1);
    ASSERT_TRUE(controller.seedReference(*model, {{0.,0.},{0.,3.}}));
    const Eigen::Vector3d goal(0.,3.,0.);
    const auto command = controller.plan(model, goal);
    ASSERT_TRUE(controller.lastPlanValid());
    EXPECT_NEAR(command.z(), std::acos(-1.) / 2., 1e-12);
    ASSERT_EQ(1u, controller.optimizationEvidence().weighted_costs.size());
    EXPECT_TRUE(std::isfinite(controller.optimizationEvidence().weighted_costs.front()));

    // At 45 degrees the cane sweeps across the box; both endpoint headings are clear.
    const TimedPedestrianCollision::Polygon obstacle{{.45,.45},{.49,.45},{.49,.49},{.45,.49}};
    ASSERT_TRUE(controller.setTimedPedestrians({{obstacle,Eigen::Vector2d::Zero()}},0.));
    EXPECT_FALSE(controller.timedCollision().intersects(Eigen::Vector2d::Zero(),0.,0.));
    EXPECT_FALSE(controller.timedCollision().intersects(Eigen::Vector2d::Zero(),0.,command.z()));
    controller.resetWarmStart();
    ASSERT_TRUE(controller.seedReference(*model, {{0.,0.},{0.,3.}}));
    controller.plan(model, goal);
    ASSERT_TRUE(controller.lastPlanValid());
    EXPECT_FALSE(controller.revalidateTimedPath(0.));
    EXPECT_FALSE(controller.lastPlanValid());
    ASSERT_TRUE(controller.collisionWitness().valid);
    EXPECT_DOUBLE_EQ(0., controller.collisionWitness().future_time);
}

TEST(StaticMpcRuntime, RightAngleTurnWithReferenceFindsFullFeasibleRollout)
{
    MpcController c;StaticMpcTestAccess::coldStartBudget(c);
    StaticMpcTestAccess::horizonTurnLimit(c,false);
    c.setCollision(StaticMpcTestAccess::wideMap());
    // The model faces +X in a narrow +Y corridor. Without a reference the
    // fixed random draw has no valid rollout and must not issue a command.
    c.setConvexCorridor({box(-.9,.9,-.5,6.)});
    auto model=StaticMpcTestAccess::model();
    const auto cold=c.plan(model,Eigen::Vector3d(0,3,0));
    EXPECT_EQ(512,c.optimizationEvidence().evaluated);
    EXPECT_EQ(0,c.optimizationEvidence().valid);
    EXPECT_FALSE(c.lastPlanValid());
    EXPECT_TRUE(cold.isZero());
    // Repeat the same draws around the reference used by the planner.
    StaticMpcTestAccess::seed(c,0);
    ASSERT_TRUE(c.seedReference(*model,{{0,0},{0,1},{0,5}}));
    const auto command=c.plan(model,Eigen::Vector3d(0,3,0));
    ASSERT_TRUE(c.lastPlanValid());EXPECT_GT(command.z(),0.);
    EXPECT_EQ(8,c.optimizationEvidence().selected_steps);
    EXPECT_EQ(512,c.optimizationEvidence().evaluated);
    EXPECT_TRUE(c.optimizationEvidence().reroll_valid);
    EXPECT_GT(c.getDebugMetrics().convex_corridor_reject_count,0);
    for(const auto& p:c.getBestPath()) {
        EXPECT_GE(p.x(),-.900001);EXPECT_LE(p.x(),.900001);
        EXPECT_GE(p.y(),-.500001);EXPECT_LE(p.y(),6.000001);
    }
}

TEST(StaticMpcRuntime, WarmStartShiftsAndRetainsCurrentCycleCandidate)
{
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::horizon(c,4);
    c.setCollision(StaticMpcTestAccess::wideMap());c.setConvexCorridor({box(-9,9,-9,9)});
    auto model=StaticMpcTestAccess::model();c.plan(model,Eigen::Vector3d(1,1,0));ASSERT_TRUE(c.lastPlanValid());
    const auto controls=c.getBestControls();const auto warm=StaticMpcTestAccess::warm(c);
    ASSERT_EQ(4u,warm.size());for(size_t i=0;i+1<warm.size();++i)EXPECT_DOUBLE_EQ(controls[i+1],warm[i]);
    EXPECT_DOUBLE_EQ(0.,warm.back());
    const auto sampled=StaticMpcTestAccess::samples(c,warm,controls);
    EXPECT_EQ(warm,sampled[0]);EXPECT_EQ(controls,sampled[1]);
    c.resetWarmStart();EXPECT_TRUE(StaticMpcTestAccess::warm(c).empty());
}

TEST(StaticMpcRuntime, ReferenceSeedEnablesColdTurnWithoutBypassingChecksOrChangingModel)
{
    MpcController c;StaticMpcTestAccess::coldStartBudget(c);StaticMpcTestAccess::sampling(c,1,2);
    // This corridor admits the reference-only turn for the zero-lateral-bias gait.
    StaticMpcTestAccess::nominalWidth(c, 0.0);
    c.setCollision(StaticMpcTestAccess::wideMap());c.setConvexCorridor({box(-.9,.9,-.5,6.)});
    auto model=StaticMpcTestAccess::model();const auto state=model->getState();
    const auto position=model->getCOMPos(),velocity=model->getNextIterState();
    const auto phase=model->getPhaseTime();const auto leg=model->getSupportFeet();
    c.plan(model,Eigen::Vector3d(0,3,0));ASSERT_FALSE(c.lastPlanValid()); // zero proposal leaves corridor
    ASSERT_TRUE(c.seedReference(*model,{{0,0},{0,1},{0,3}}));
    EXPECT_EQ(state,model->getState());EXPECT_EQ(position,model->getCOMPos());
    EXPECT_EQ(velocity,model->getNextIterState());EXPECT_EQ(phase,model->getPhaseTime());EXPECT_EQ(leg,model->getSupportFeet());
    const auto command=c.plan(model,Eigen::Vector3d(0,3,0));ASSERT_TRUE(c.lastPlanValid());
    EXPECT_GT(command.z(),0.);EXPECT_TRUE(c.optimizationEvidence().reroll_valid);
    const auto retained=StaticMpcTestAccess::warm(c);
    ASSERT_TRUE(c.seedReference(*model,{{0,0},{0,-3}}));EXPECT_EQ(retained,StaticMpcTestAccess::warm(c));
    ASSERT_TRUE(c.setTimedPedestrians({{{{-.1,-.1},{.1,-.1},{.1,.1},{-.1,.1}},Eigen::Vector2d::Zero()}},0.));
    c.resetWarmStart();
    ASSERT_TRUE(c.seedReference(*model,{{0,0},{0,1},{0,3}}));
    c.plan(model,Eigen::Vector3d(0,3,0));ASSERT_TRUE(c.lastPlanValid());
    EXPECT_FALSE(c.revalidateTimedPath(0.));EXPECT_FALSE(c.lastPlanValid());
    EXPECT_GT(c.getDebugMetrics().dynamic_reject_count,0);EXPECT_EQ(state,model->getState());EXPECT_EQ(position,model->getCOMPos());
}

TEST(StaticMpcRuntime, InvalidSamplingConfigFailsClosed)
{
    for(int kind=0;kind<5;++kind) {
        MpcController c;StaticMpcTestAccess::configure(c);c.setCollision(StaticMpcTestAccess::map());c.setConvexCorridor({box()});
        if(kind==0)StaticMpcTestAccess::horizon(c,33);
        if(kind==1)StaticMpcTestAccess::sampling(c,0,2);
        if(kind==2)StaticMpcTestAccess::sampling(c,64,0);
        if(kind==3)StaticMpcTestAccess::sampling(c,64,2,NAN);
        if(kind==4)StaticMpcTestAccess::temperature(c,0.);
        EXPECT_TRUE(c.plan(StaticMpcTestAccess::model(),Eigen::Vector3d(2,0,0)).isZero());
        EXPECT_FALSE(c.lastPlanValid());EXPECT_TRUE(StaticMpcTestAccess::warm(c).empty());
    }
}

TEST(StaticMpcRuntime, NoFeasibleStraightContinuation)
{
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::horizon(c,4);StaticMpcTestAccess::straightSampling(c);
    c.setCollision(StaticMpcTestAccess::map());c.setConvexCorridor({box(-.1,.2,-1,1)});
    EXPECT_TRUE(c.plan(StaticMpcTestAccess::model(),Eigen::Vector3d(3,0,0)).isZero());
    EXPECT_FALSE(c.lastPlanValid());EXPECT_EQ(0,c.getDebugMetrics().valid_trajectory_count);
}

TEST(StaticMpcRuntime, FinalArrivalIsSafeTerminalButLocalGoalIsNot)
{
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::horizon(c,10);StaticMpcTestAccess::steeringCost(c);
    c.setCollision(StaticMpcTestAccess::map());c.setConvexCorridor({box(-.5,.7,-.3,.3)});
    auto model=StaticMpcTestAccess::model();const Eigen::Vector2d final(.30,0);
    c.plan(model,Eigen::Vector3d(.30,0,0));EXPECT_FALSE(c.lastPlanValid());
    const auto cmd=c.plan(model,Eigen::Vector3d(.30,0,0),&final,.2);
    ASSERT_TRUE(c.lastPlanValid());EXPECT_TRUE(c.optimizationEvidence().selected_terminal);
    EXPECT_EQ(size_t(c.optimizationEvidence().selected_steps),c.getBestFootsteps().size());
    EXPECT_LT(c.optimizationEvidence().selected_steps,10);EXPECT_TRUE(c.optimizationEvidence().reroll_valid);
    LFPC state;state.copyState(*model);state.SetCtrlParams(cmd);state.updateOneStep();
    EXPECT_LT((state.getCOMPos().head<2>()-final).norm(),.2);
    c.setConvexCorridor({box(-.001,.001,-.3,.3)});
    EXPECT_TRUE(c.plan(model,Eigen::Vector3d(.30,0,0),&final,.2).isZero());EXPECT_FALSE(c.lastPlanValid());
}

TEST(StaticMpcRuntime, LocalArrivalStillChargesEveryWalkingSuffixEdge)
{
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::suffixCost(c);
    c.setCollision(StaticMpcTestAccess::wideMap());c.setConvexCorridor({box(-9,9,-9,9)});
    auto model=StaticMpcTestAccess::model();
    const auto command=c.plan(model,Eigen::Vector3d(.30,0,0));ASSERT_TRUE(c.lastPlanValid());
    EXPECT_EQ(10,c.optimizationEvidence().selected_steps);EXPECT_FALSE(c.optimizationEvidence().selected_terminal);
    EXPECT_NEAR(0.,command.z(),1e-12);EXPECT_NEAR(0.,c.getDebugMetrics().executed_total_cost,1e-12);
    std::vector<double> turns(10,0.);turns[1]=.2;
    EXPECT_NEAR(.5*.2+.7*.4,StaticMpcTestAccess::rolloutCost(c,*model,turns,Eigen::Vector3d(.30,0,0)),1e-12);
    const Eigen::Vector2d final(.30,0);
    c.plan(model,Eigen::Vector3d(.30,0,0),&final,.2);ASSERT_TRUE(c.lastPlanValid());
    EXPECT_TRUE(c.optimizationEvidence().selected_terminal);EXPECT_EQ(1,c.optimizationEvidence().selected_steps);
}
TEST(StaticMpcRuntime, QueryResolutionTracksSelectedStaticBackend)
{
    auto c = StaticMpcTestAccess::map();
    StaticMpcTestAccess::resolutionBackends(*c);
}

TEST(StaticMpcRuntime, LocalProducerMatchesDefaultHeightFilterAndModel)
{
    auto c=StaticMpcTestAccess::map();
    StaticMpcTestAccess::localProducer(*c);
}

TEST(StaticMpcRuntime, SimulationCorridorGridUsesMovingInflatedCloud)
{
    ros::NodeHandle nh("/firi_simulated_window_test");
    nh.setParam("sdf_map/resolution", .1);
    nh.setParam("sdf_map/map_size_x", 10.);
    nh.setParam("sdf_map/map_size_y", 8.);
    nh.setParam("sdf_map/map_size_z", 4.);
    nh.setParam("sdf_map/ground_height", -1.);
    nh.setParam("sdf_map/local_update_range_x", 2.);
    nh.setParam("sdf_map/local_update_range_y", 2.);
    nh.setParam("sdf_map/local_update_range_z", 3.);
    nh.setParam("sdf_map/input_min_height", .15);
    nh.setParam("sdf_map/obstacles_inflation", .2);
    nh.setParam("map_ros/skip_pixel", 2);
    auto map = std::make_shared<SDFMap>();
    map->initMap(nh, false, true);
    CollisionDetection collision;
    collision.init(nh, true, true);
    collision.setMap(map);

    const Eigen::Vector2d lower(-5., -4.), upper(5., 4.);
    CollisionDetection::ObservationWindow window{
        Eigen::AlignedBox2d(Eigen::Vector2d(-2., -2.), Eigen::Vector2d(2., 2.)), true};
    Eigen::Vector2d origin;
    Eigen::Vector2i size;
    double resolution;
    std::vector<uint8_t> blocked;
    std::string reason;
    CollisionDetection::MapRevision revision;
    const auto read = [&] {
        return collision.getStaticCorridorGrid(lower, upper, origin, resolution, size,
                                                blocked, reason, &revision, &window);
    };
    const auto occupied = [&](double x, double y) {
        const auto index = ((Eigen::Vector2d(x, y) - origin) / resolution).array().floor().cast<int>().eval();
        return blocked.at(index.y() * size.x() + index.x()) != 0;
    };
    EXPECT_FALSE(read());
    EXPECT_EQ("LOCAL_INFLATED_MAP_UNAVAILABLE", reason);
    pcl::PointCloud<pcl::PointXYZ> scene;
    scene.push_back(pcl::PointXYZ(.55, .05, .85));
    scene.push_back(pcl::PointXYZ(.55, 1.05, -.05));
    scene.push_back(pcl::PointXYZ(2.55, .05, .85));
    {
        auto lock = map->lockDistanceMap();
        ASSERT_TRUE(map->updateSimulationWindow(scene, Eigen::Vector3d::Zero(), true));
        EXPECT_EQ(0, map->getInflateOccupancy(Eigen::Vector3d(2.55, .05, .85)));
        EXPECT_EQ(1, map->getInflateOccupancy(Eigen::Vector3d(.75, .05, .85)));
    }
    ASSERT_TRUE(read()) << reason;
    EXPECT_TRUE(occupied(.55, .05));
    EXPECT_TRUE(occupied(.75, .05));
    EXPECT_FALSE(occupied(.85, .05));
    EXPECT_FALSE(occupied(.55, 1.05));
    EXPECT_FALSE(occupied(2.55, .05)); // A* treats the region past the crop as unknown.
    const auto initial_revision = revision;
    const Eigen::Vector3d moved(2., 0., 0.);
    {
        auto lock = map->lockDistanceMap();
        ASSERT_TRUE(map->updateSimulationWindow(scene, moved, false));
        EXPECT_FALSE(map->updateSimulationWindow(scene, moved, false));
    }
    window.bounds.translate(moved.head<2>());
    ASSERT_TRUE(read()) << reason;
    EXPECT_NE(revision, initial_revision);
    EXPECT_EQ(revision, collision.getStaticMapRevision());
    EXPECT_TRUE(occupied(2.75, .05));

    window.allow_unknown = false;
    ASSERT_TRUE(read()) << reason;
    EXPECT_TRUE(origin.isApprox(Eigen::Vector2d(0., -2.)));
    EXPECT_EQ(size, Eigen::Vector2i(40, 40));
    EXPECT_TRUE(occupied(2.75, .05)); // Corridor consumes the same inflated cell.
}

TEST(StaticMpcRuntime, SignedDistanceRevisionIgnoresIdenticalRecomputation)
{
    auto c=StaticMpcTestAccess::map();
    StaticMpcTestAccess::localProducer(*c,true);
}

TEST(StaticMpcRuntime, TriangularCorridorAccepted)
{
    MpcController c;
    StaticMpcTestAccess::configure(c);
    c.setCollision(StaticMpcTestAccess::map());
    auto triangle = box();
    triangle.halfspaces = {{Eigen::Vector2d(-1,0),1.},
        {Eigen::Vector2d(1,1).normalized(),2.},
        {Eigen::Vector2d(1,-1).normalized(),2.}};
    c.setConvexCorridor({triangle});
    c.plan(StaticMpcTestAccess::model(), Eigen::Vector3d(2,0,0));
    EXPECT_TRUE(c.lastPlanValid());
}

TEST(StaticMpcRuntime, CorridorGridPreservesSelectedModelSemantics)
{
    auto c = StaticMpcTestAccess::map();
    StaticMpcTestAccess::corridorGrid(*c);
}

static TimedPedestrianCollision::Obstacle movingBox(const Eigen::Vector2d& p,const Eigen::Vector2d& v,double r=.02) {
    return {{{p.x()-r,p.y()-r},{p.x()+r,p.y()-r},{p.x()+r,p.y()+r},{p.x()-r,p.y()+r}},v,p};
}

TEST(PassingModeRuntime, RequiresApproachAndDepartureUsingTimedBodyCenter) {
    MpcController controller;
    const auto stationary = movingBox({0.,0.}, {0.,0.});
    const auto moving = movingBox({1.,0.}, {1.,0.});
    EXPECT_EQ(-1, StaticMpcTestAccess::classifyPassingPath(controller,
        {{-2.,1.},{0.,1.},{2.,1.}},stationary,0.));
    EXPECT_EQ(1, StaticMpcTestAccess::classifyPassingPath(controller,
        {{0.,-1.},{3.,-1.},{6.,-1.}},moving,1.));
    EXPECT_EQ(0, StaticMpcTestAccess::classifyPassingPath(controller,
        {{0.,1.},{1.,1.},{2.,1.}},stationary,0.));
    EXPECT_EQ(0, StaticMpcTestAccess::classifyPassingPath(controller,
        {{-2.,1.},{-1.,1.},{0.,1.}},stationary,0.));
    EXPECT_EQ(0, StaticMpcTestAccess::classifyPassingPath(controller,
        {{-.5,2.},{0.,2.},{.5,2.}},stationary,0.));
    EXPECT_EQ(0, StaticMpcTestAccess::classifyPassingPath(controller,
        {{-5.,4.},{0.,4.},{5.,4.}},stationary,0.));
}

TEST(PassingModeRuntime, RequiresBothSidesAndFavorsSupportedLowCostGroup) {
    MpcController controller;
    const double infinity = std::numeric_limits<double>::infinity();
    const auto single = StaticMpcTestAccess::passingGroup(controller,{.3, .1, infinity}, {1,0,-1});
    EXPECT_EQ(single.positive,1);
    EXPECT_EQ(single.negative,0);
    EXPECT_EQ(single.selected_mode,0);
    // A cheap isolated sample cannot pull the mean away from 197 neutral rollouts.
    std::vector<int> modes(200, 0);
    std::vector<double> costs(200, 1.);
    modes[0] = 1;
    costs[0] = 0.;
    modes[1] = modes[2] = -1;
    EXPECT_EQ(StaticMpcTestAccess::passingGroup(controller,costs,modes).selected_mode,0);

    // Only finite costs count towards the threshold, on either side.
    modes = {1,1,1,-1,-1,-1,0};
    for (int missing : {0,3}) {
        costs.assign(modes.size(), 1.);
        costs[missing] = infinity;
        EXPECT_EQ(StaticMpcTestAccess::passingGroup(controller,costs,modes).selected_mode,0);
    }
    const auto both = StaticMpcTestAccess::passingGroup(controller,
        {1.,3.,3.,1.,1.,1.,.1}, modes);
    EXPECT_EQ(both.positive,3);
    EXPECT_EQ(both.negative,3);
    EXPECT_EQ(both.selected_mode,-1);
}

TEST(PassingModeRuntime, SymmetricHeadOnGroupingAvoidsRejectedAverage) {
    MpcController baseline, grouped;
    const auto model=StaticMpcTestAccess::model();
    for (auto* controller : {&baseline,&grouped}) {
        StaticMpcTestAccess::configure(*controller);
        StaticMpcTestAccess::horizon(*controller, 8);
        StaticMpcTestAccess::sampling(*controller, 256, 1, .35);
        controller->setConvexCorridor({box(-3.,9.,-6.,6.)});
        StaticMpcTestAccess::timedRolloutReject(*controller);
        ASSERT_TRUE(controller->setTimedPedestrians({movingBox({1.5,0.}, {-.35,0.})},0.));
    }
    StaticMpcTestAccess::passingMode(grouped,true);
    const Eigen::Vector3d goal(4.,0.,0.);
    baseline.plan(model,goal);
    const auto command=grouped.plan(model,goal);
    ASSERT_TRUE(baseline.lastPlanValid());
    ASSERT_TRUE(grouped.lastPlanValid());
    EXPECT_GT(baseline.optimizationEvidence().weighted_rejects,0);
    const auto& evidence=grouped.optimizationEvidence();
    EXPECT_EQ(baseline.optimizationEvidence().valid,evidence.valid);
    ASSERT_EQ(evidence.passing_iterations.size(),1u);
    const auto& iteration=evidence.passing_iterations.front();
    EXPECT_GT(iteration.positive,1);
    EXPECT_GT(iteration.negative,1);
    EXPECT_GT(iteration.weighted_samples,1);
    EXPECT_NE(iteration.selected_mode,0);
    EXPECT_EQ(evidence.weighted_rejects,0);
    EXPECT_EQ(evidence.output_passing_mode,iteration.selected_mode);
    EXPECT_GT(std::abs(command.z()),.05);
    EXPECT_TRUE(grouped.revalidateTimedPath(0.));
}

TEST(PassingModeRuntime, DistantObservationKeepsOriginalWeightsAndControl) {
    MpcController baseline, grouped;
    const auto model=StaticMpcTestAccess::model();
    for (auto* controller : {&baseline,&grouped}) {
        StaticMpcTestAccess::configure(*controller);
        StaticMpcTestAccess::horizon(*controller, 4);
        controller->setConvexCorridor({box(-3.,9.,-6.,6.)});
        ASSERT_TRUE(controller->setTimedPedestrians({movingBox({5.,5.}, {-.3,0.})},.1));
    }
    StaticMpcTestAccess::passingMode(grouped,true);
    const Eigen::Vector3d goal(4.,1.,0.);
    EXPECT_EQ(baseline.plan(model,goal),grouped.plan(model,goal));
    ASSERT_TRUE(grouped.lastPlanValid());
    const auto& evidence=grouped.optimizationEvidence();
    EXPECT_EQ(baseline.optimizationEvidence().weighted_costs,evidence.weighted_costs);
    EXPECT_EQ(baseline.getBestControls(),grouped.getBestControls());
    EXPECT_EQ(evidence.output_passing_mode,0);
    ASSERT_EQ(evidence.passing_iterations.size(),2u);
    for (const auto& iteration:evidence.passing_iterations) {
        EXPECT_EQ(iteration.selected_mode,0);
        EXPECT_EQ(iteration.weighted_samples,64);
    }
}

TEST(PassingModeRuntime, SingleAvailableSideKeepsOriginalWeightsAndControl) {
    MpcController baseline, grouped;
    const auto model=StaticMpcTestAccess::model();
    for (auto* controller : {&baseline,&grouped}) {
        StaticMpcTestAccess::configure(*controller);
        StaticMpcTestAccess::horizon(*controller, 8);
        StaticMpcTestAccess::sampling(*controller, 256, 1, .35);
        controller->setConvexCorridor({box(-3.,9.,-6.,.10)});
        StaticMpcTestAccess::timedRolloutReject(*controller);
        ASSERT_TRUE(controller->setTimedPedestrians({movingBox({1.5,0.}, {-.35,0.})},0.));
    }
    StaticMpcTestAccess::passingMode(grouped,true);
    const Eigen::Vector3d goal(4.,0.,0.);
    EXPECT_EQ(baseline.plan(model,goal),grouped.plan(model,goal));
    ASSERT_TRUE(grouped.lastPlanValid());
    const auto& evidence=grouped.optimizationEvidence();
    EXPECT_EQ(baseline.optimizationEvidence().weighted_costs,evidence.weighted_costs);
    EXPECT_EQ(baseline.getBestControls(),grouped.getBestControls());
    ASSERT_EQ(evidence.passing_iterations.size(),1u);
    const auto& iteration=evidence.passing_iterations.front();
    EXPECT_GT(iteration.positive,0);
    EXPECT_EQ(iteration.negative,0);
    EXPECT_EQ(iteration.selected_mode,0);
    EXPECT_EQ(iteration.weighted_samples,evidence.valid);
}

TEST(MarginMpcRuntime, FootprintClearanceUsesUnionBoundaryAndOrientation) {
    HumanCaneFootprint::Config config;
    config.enabled = true;
    const auto forward = HumanCaneFootprint::relative(config, 0.);
    const auto sideways = HumanCaneFootprint::relative(config, std::acos(-1.)/2.);
    for (double overlap : {0., .1}) {
        const auto boundary = ConvexCorridor::unionBoundary(
            {box(-2., overlap, -.5, .5), box(-overlap, 2., -.5, .5)});
        ASSERT_FALSE(boundary.empty());
        EXPECT_NEAR(.22, ConvexCorridor::footprintClearance(boundary, {0.,0.}, forward, 1.), 1e-12);
        EXPECT_DOUBLE_EQ(0., ConvexCorridor::footprintClearance(boundary, {0.,0.}, sideways, 1.));
    }
    const auto corner = ConvexCorridor::unionBoundary(
        {box(-2.,2.,-2.,0.), box(-2.,0.,0.,2.)});
    const ConvexCorridor::Polygon square{{-.1,-.1},{.1,-.1},{.1,.1},{-.1,.1}};
    EXPECT_NEAR(std::hypot(.3,.3), ConvexCorridor::footprintClearance(corner, {-.4,-.4}, square, 1.), 1e-12);
}

TEST(MarginMpcRuntime, ChargesClosestFootprintSampleWithoutAveraging) {
    MpcController controller;
    StaticMpcTestAccess::configure(controller);
    StaticMpcTestAccess::horizon(controller, 3);
    StaticMpcTestAccess::sampling(controller, 1, 1);
    StaticMpcTestAccess::footprint(controller, true);
    controller.setConvexCorridor({box(-2., 5., -2., 2.)});
    const auto model = StaticMpcTestAccess::model();
    const Eigen::Vector3d goal(4.,0.,0.);
    const auto command = controller.plan(model, goal);
    ASSERT_TRUE(controller.lastPlanValid());
    const double baseline_cost = controller.getDebugMetrics().executed_total_cost;
    const double tip = HumanCaneFootprint::support(
        HumanCaneFootprint::relative(controller.footprintConfig(), 0.), {1.,0.});
    const double end_x = controller.getBestPath().back().x();

    StaticMpcTestAccess::marginCost(controller, true);
    controller.setConvexCorridor({box(-2., end_x + tip + .10, -2., 2.)});
    EXPECT_EQ(command, controller.plan(model, goal));
    ASSERT_TRUE(controller.lastPlanValid());
    EXPECT_NEAR(baseline_cost + 6.*.15*.15, controller.getDebugMetrics().executed_total_cost, 1e-12);

    // Contact with the boundary scores zero clearance while the COM and foot still fit.
    controller.setConvexCorridor({box(-2., end_x + tip/2., -2., 2.)});
    EXPECT_EQ(command, controller.plan(model, goal));
    ASSERT_TRUE(controller.lastPlanValid());
    EXPECT_NEAR(baseline_cost + 6.*.25*.25, controller.getDebugMetrics().executed_total_cost, 1e-12);
}

TEST(MarginMpcRuntime, NarrowCorridorStaysFeasibleAndInvalidWeightsAreGated) {
    const auto model = StaticMpcTestAccess::model();
    MpcController controller;
    StaticMpcTestAccess::configure(controller);
    StaticMpcTestAccess::straightSampling(controller);
    controller.setConvexCorridor({box(-1., 1., -.15, .15)});
    const Eigen::Vector3d goal(2., 0., 0.);
    StaticMpcTestAccess::marginCost(controller, false, NAN);
    const auto baseline = controller.plan(model, goal);
    ASSERT_TRUE(controller.lastPlanValid());
    const auto baseline_cost = controller.getDebugMetrics().executed_total_cost;
    StaticMpcTestAccess::marginCost(controller, true);
    EXPECT_EQ(baseline, controller.plan(model, goal));
    ASSERT_TRUE(controller.lastPlanValid());
    EXPECT_NEAR(baseline_cost + 6.*.10*.10, controller.getDebugMetrics().executed_total_cost, 1e-12);
    EXPECT_FALSE(std::isfinite(controller.getDebugMetrics().min_sat_gap));
    StaticMpcTestAccess::marginCost(controller, true, NAN);
    controller.plan(model, goal);
    EXPECT_FALSE(controller.lastPlanValid());
}

TEST(TimedMpcRuntime, ActualSampleTimesAcrossStepsAndCopies) {
    auto model=StaticMpcTestAccess::model();
    model->SetCtrlParams(Eigen::Vector3d(.25,0,0));model->updateOneStep();
    const auto phases=model->getStepCOMTimes();
    ASSERT_EQ(model->getStepCOMPath().size(),phases.size());ASSERT_FALSE(phases.empty());
    for(size_t i=0;i<phases.size();++i)EXPECT_NEAR((i+1)*.07,phases[i],1e-12);
    LFPC copy;copy.copyState(*model);EXPECT_EQ(phases,copy.getStepCOMTimes());
    model->prepareNextStep();EXPECT_TRUE(model->getStepCOMTimes().empty());
    model->reset(Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),LEFT_LEG,0);
    MpcController c;StaticMpcTestAccess::configure(c);StaticMpcTestAccess::horizon(c,3);
    StaticMpcTestAccess::straightSampling(c);c.setCollision(StaticMpcTestAccess::wideMap());
    c.setConvexCorridor({box(-9,9,-9,9)});c.plan(model,Eigen::Vector3d(5,0,0));
    ASSERT_TRUE(c.lastPlanValid());const auto& times=c.getBestTimes();
    ASSERT_EQ(phases.size()*3,times.size());ASSERT_EQ(c.getBestPath().size(),times.size());
    for(size_t i=0;i<times.size();++i)EXPECT_NEAR((i+1)*.07,times[i],1e-12);
    EXPECT_EQ(3,c.optimizationEvidence().selected_steps);
}

TEST(TimedMpcRuntime, LaterFootCrossingAloneDoesNotRejectRollout) {
    auto m=StaticMpcTestAccess::model(); MpcController c;
    StaticMpcTestAccess::configure(c); StaticMpcTestAccess::horizon(c,3);
    StaticMpcTestAccess::straightSampling(c); c.setCollision(StaticMpcTestAccess::wideMap());
    c.setConvexCorridor({box(-9,9,-9,9)});
    const Eigen::Vector3d goal(5,0,0);
    c.plan(m,goal);
    ASSERT_TRUE(c.lastPlanValid()); ASSERT_EQ(3u,c.getBestFootsteps().size());
    const auto foot=c.getBestFootsteps()[2].position;
    const double t=.1+2.5*m->stepDuration();
    ASSERT_TRUE(c.setTimedPedestrians({movingBox(foot+Eigen::Vector2d(0.,t),{0.,-1.},.01)},.1));
    c.plan(m,goal); ASSERT_TRUE(c.lastPlanValid());
    c.clearTimedPedestrians();
    c.plan(m,goal); EXPECT_TRUE(c.lastPlanValid());
}

TEST(TimedMpcRuntime, WalkingAdmissionDoesNotRejectFootCrossing) {
    auto m=StaticMpcTestAccess::model(); MpcController c;
    StaticMpcTestAccess::configure(c); StaticMpcTestAccess::straightSampling(c);
    c.setCollision(StaticMpcTestAccess::wideMap());
    c.setConvexCorridor({box(-9,9,-9,9)});
    const Eigen::Vector3d goal(5,0,0);
    c.plan(m,goal); ASSERT_TRUE(c.lastPlanValid());
    const auto foot=c.getBestFootsteps().front().position;
    const double t=m->stepDuration()+.05;
    const Eigen::Vector2d q=foot+Eigen::Vector2d(0.,t);
    ASSERT_TRUE(c.setTimedPedestrians({movingBox(q,{0.,-1.},.01)},0.));
    c.plan(m,goal); ASSERT_TRUE(c.lastPlanValid());
    EXPECT_TRUE(c.revalidateTimedPath(.06,MpcController::AdmissionMode::Walking));
    EXPECT_TRUE(c.lastPlanValid());
}

TEST(TimedMpcRuntime, CrossingBeyondFirstStepOnlyRejectsWhenFullHorizonEnabled) {
    auto m=StaticMpcTestAccess::model();MpcController c;
    StaticMpcTestAccess::configure(c);StaticMpcTestAccess::horizon(c,3);StaticMpcTestAccess::straightSampling(c);
    c.setCollision(StaticMpcTestAccess::wideMap());c.setConvexCorridor({box(-9,9,-9,9)});
    const auto command=c.plan(m,Eigen::Vector3d(5,0,0));ASSERT_TRUE(c.lastPlanValid());
    const auto target=c.getBestPath().back().head<2>().eval();const double time=c.getBestTimes().back();
    m->updateOneStep();const double first_duration=m->getStepCOMTimes().back();
    m=StaticMpcTestAccess::model();
    ASSERT_TRUE(c.setTimedPedestrians({movingBox(target+Eigen::Vector2d(0,time),Eigen::Vector2d(0,-1))},0.));
    c.plan(m,Eigen::Vector3d(5,0,0));ASSERT_TRUE(c.lastPlanValid());
    EXPECT_EQ(0, c.getDebugMetrics().timed_collision_checks);
    EXPECT_TRUE(c.timedCollision().intersects(target, time));
    EXPECT_TRUE(c.revalidateTimedPath(0.));
    EXPECT_EQ(c.getBestTimes().back(), time);

    StaticMpcTestAccess::marginCost(c,true);
    c.plan(m,Eigen::Vector3d(5,0,0));ASSERT_TRUE(c.lastPlanValid());
    EXPECT_DOUBLE_EQ(-1., c.getDebugMetrics().min_sat_gap);
    EXPECT_TRUE(c.revalidateTimedPath(0.));

    StaticMpcTestAccess::timedRolloutReject(c);
    c.plan(m,Eigen::Vector3d(5,0,0));EXPECT_FALSE(c.lastPlanValid());
    ASSERT_TRUE(c.collisionWitness().valid);EXPECT_GT(c.collisionWitness().future_time,first_duration);
    EXPECT_GT(c.getDebugMetrics().dynamic_reject_count,0);
    EXPECT_GT(c.getDebugMetrics().timed_collision_checks,0);
    EXPECT_TRUE(c.getBestPath().empty());EXPECT_TRUE(c.getBestTimes().empty());
    StaticMpcTestAccess::marginCost(c,false);
    // Fresh empty data clears prediction; static baseline command is unchanged.
    ASSERT_TRUE(c.setTimedPedestrians({},0.));
    EXPECT_EQ(command,c.plan(m,Eigen::Vector3d(5,0,0)));EXPECT_TRUE(c.lastPlanValid());
    EXPECT_FALSE(c.getDebugMetrics().timed_collision_active);
}

TEST(TimedMpcRuntime, RolloutCanEnterSpaceThatOpensInALaterWindow) {
    auto model=StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);StaticMpcTestAccess::horizon(c,2);StaticMpcTestAccess::straightSampling(c);
    c.setCollision(StaticMpcTestAccess::wideMap());
    const auto wide=box(-9,9,-9,9);
    const Eigen::Vector3d goal(5,0,0);
    c.setConvexCorridor({wide});c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    const auto baseline=c.getBestPath();
    const double step_time=model->stepDuration();
    const auto boundary=std::find(c.getBestTimes().begin(),c.getBestTimes().end(),step_time);
    ASSERT_NE(c.getBestTimes().end(),boundary);
    const double first_end=baseline[boundary-c.getBestTimes().begin()].x();
    ASSERT_LT(first_end,baseline.back().x());
    const auto narrow=box(-9,.5*(first_end+baseline.back().x()),-9,9);
    ConvexCorridor::Result open, restricted;
    open.feasible=restricted.feasible=true;
    open.segments={wide};restricted.segments={narrow};

    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };

    c.setConvexCorridor({narrow});c.plan(model,goal);
    EXPECT_FALSE(c.lastPlanValid());
    ConvexCorridor::TimeLayers windows;
    windows.layers={makeLayer(0.,step_time,{narrow}), makeLayer(step_time,2.*step_time,{wide})};
    c.setTimedCorridor(windows);c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_EQ(baseline,c.getBestPath());
    EXPECT_TRUE(c.optimizationEvidence().reroll_valid);

    windows.layers.back().regions.clear();
    windows.layers.back().feasible=false;
    c.setTimedCorridor(windows);c.plan(model,goal);
    EXPECT_FALSE(c.lastPlanValid());
    EXPECT_GT(c.getDebugMetrics().convex_corridor_reject_count,0);
}

TEST(TimedMpcRuntime, BothStepsMayLeaveTheirWindowsButMustStayInSpatialUnion) {
    auto model=StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c,2);
    StaticMpcTestAccess::straightSampling(c);
    StaticMpcTestAccess::footprint(c, true);  // Timed penalties apply to the cane tip.
    const auto wide=box(-9,9,-9,9);
    const Eigen::Vector3d goal(5,0,0);
    c.setConvexCorridor({wide});
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    const auto baseline=c.getBestPath();
    const double baseline_cost=c.getDebugMetrics().executed_total_cost;
    const double step_time=model->stepDuration();
    const auto boundary=std::find(c.getBestTimes().begin(),c.getBestTimes().end(),step_time);
    ASSERT_NE(c.getBestTimes().end(),boundary);
    const double first_end=baseline[boundary-c.getBestTimes().begin()].x();
    ASSERT_LT(first_end,baseline.back().x());

    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };
    const auto restricted_box=box(-9,.5*(first_end+baseline.back().x()),-9,9);
    ConvexCorridor::TimeLayers windows;
    windows.layers={makeLayer(0.,step_time,{wide}), makeLayer(step_time,2.*step_time,{restricted_box})};
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_EQ(baseline,c.getBestPath());
    EXPECT_GT(c.getDebugMetrics().executed_total_cost,baseline_cost);

    // The same suffix is hard-rejected once it leaves the spatial union.
    windows.layers.front().regions={restricted_box};
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    EXPECT_FALSE(c.lastPlanValid());

    // The first step can use space certified in a different window.
    const auto half_box=box(-9,.5*first_end,-9,9);
    windows.layers.front().regions={half_box};
    windows.layers.back().regions={wide};
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_EQ(baseline,c.getBestPath());
    EXPECT_GT(c.getDebugMetrics().executed_total_cost,baseline_cost);

    windows.layers.front().regions.clear();
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_TRUE(c.revalidateTimedPath(0.));

    // Keep the original body-only collision fixture separate from tip scoring.
    StaticMpcTestAccess::footprint(c, false);
    ASSERT_TRUE(c.setTimedPedestrians({movingBox({first_end+.25,0.},Eigen::Vector2d::Zero())},0.));
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_FALSE(c.timedCollision().intersects(model->getCOMPos().head<2>(),0.));
    EXPECT_FALSE(c.revalidateTimedPath(0.));
    EXPECT_TRUE(c.collisionWitness().valid);
}

TEST(TimedMpcRuntime, PenalizesDistanceToAssignedLayerAndDiscountsFutureTime) {
    MpcController c;
    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };
    ConvexCorridor::TimeLayers windows;
    windows.layers={makeLayer(0.,.5,{box(-9,9,-9,9)}), makeLayer(.5,1.5,{box(-1,1,-1,1)}), makeLayer(1.5,2.5,{})};
    c.setTimedCorridor(windows);
    EXPECT_DOUBLE_EQ(0.,StaticMpcTestAccess::timedCorridorPenalty(c,{0.,0.},1.));
    EXPECT_DOUBLE_EQ(0.,StaticMpcTestAccess::timedCorridorPenalty(c,{1.3,1.4},.75));
    EXPECT_DOUBLE_EQ(0.,StaticMpcTestAccess::timedCorridorPenalty(c,{0.,0.},2.));
    EXPECT_NEAR(.5/1.75,StaticMpcTestAccess::timedCorridorPenalty(c,{1.3,1.4},.75,false),1e-12);
    EXPECT_NEAR(.5/2.25,StaticMpcTestAccess::timedCorridorPenalty(c,{1.3,1.4},1.25,false),1e-12);
    EXPECT_DOUBLE_EQ(1./3.,StaticMpcTestAccess::timedCorridorPenalty(c,{0.,0.},2.,false));
    EXPECT_TRUE(std::isinf(StaticMpcTestAccess::timedCorridorPenalty(c,{10.,0.},1.)));
    EXPECT_NEAR(9./2.,StaticMpcTestAccess::timedCorridorPenalty(c,{10.,0.},1.,false),1e-12);
}

TEST(TimedMpcRuntime, TimedPenaltyScoresOnlySweptCaneTip) {
    auto model=StaticMpcTestAccess::model();
    const double step_dt=model->stepDuration();
    const double cane_len=0.65;
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c,1);
    StaticMpcTestAccess::sampling(c,1,1,0.);
    StaticMpcTestAccess::footprint(c,true);
    StaticMpcTestAccess::nominalWidth(c,.1);
    StaticMpcTestAccess::timedPenaltyOnly(c,6.);
    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };

    // Measure straight single-step COM endpoint and support foot placement.
    const auto wide=box(-4.,4.,-4.,4.);
    ConvexCorridor::TimeLayers wide_layers;
    wide_layers.layers={makeLayer(0.,step_dt,{wide})};
    c.setConvexCorridor({wide});
    c.setTimedCorridor(wide_layers);
    c.plan(model,Eigen::Vector3d(2.,0.,0.));
    ASSERT_TRUE(c.lastPlanValid());
    ASSERT_EQ(1u,c.getBestFootsteps().size());
    const Eigen::Vector2d com_end=c.getBestPath().back().head<2>();
    const Eigen::Vector2d foot=c.getBestFootsteps().front().position;
    double com_y_min=0.,com_y_max=0.;
    for (const auto& pt : c.getBestPath()) {
        com_y_min=std::min(com_y_min,pt.y());
        com_y_max=std::max(com_y_max,pt.y());
    }
    ASSERT_TRUE(foot.y()<com_y_min-.02 || foot.y()>com_y_max+.02);

    // 1. Support foot outside assigned layer L0 but inside spatial union (via L1):
    //    hard check passes and incurs zero time-layer soft penalty.
    com_y_min-=.01;com_y_max+=.01;
    ASSERT_TRUE(foot.y()<com_y_min || foot.y()>com_y_max);
    const auto l0_no_foot=box(-1.,com_end.x()+cane_len+.2,com_y_min,com_y_max);
    ConvexCorridor::TimeLayers foot_layers;
    foot_layers.layers={makeLayer(0.,step_dt,{l0_no_foot}), makeLayer(step_dt,2.*step_dt,{wide})};
    c.setConvexCorridor({l0_no_foot,wide});
    c.setTimedCorridor(foot_layers);
    c.resetWarmStart();
    c.plan(model,Eigen::Vector3d(2.,0.,0.));
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_DOUBLE_EQ(0.,c.getDebugMetrics().executed_total_cost);

    // Remove the only layer containing the foot. The same step must now fail.
    foot_layers.layers.pop_back();
    c.setTimedCorridor(foot_layers);
    c.resetWarmStart();
    c.plan(model,Eigen::Vector3d(2.,0.,0.));
    EXPECT_FALSE(c.lastPlanValid());

    // 2. Walking cane tip extends past L0 (and past spatial union) while COM and foot
    //    remain inside: rollout stays feasible and pays linear 6*d/(1+t) per-step max.
    const double tip_x_cap=com_end.x()+.25;
    ASSERT_GT(com_end.x()+cane_len,tip_x_cap+.1);
    const auto tip_clip=box(-2.,tip_x_cap,-2.,2.);
    ConvexCorridor::TimeLayers tip_layers;
    tip_layers.layers={makeLayer(0.,step_dt,{tip_clip})};
    c.setConvexCorridor({tip_clip});
    c.setTimedCorridor(tip_layers);
    c.resetWarmStart();
    c.plan(model,Eigen::Vector3d(2.,0.,0.));
    ASSERT_TRUE(c.lastPlanValid());
    double expected_pen=0.;
    for (size_t i=0;i<c.getBestPath().size();++i) {
        const double tip_x=c.getBestPath()[i].x()+cane_len*std::cos(c.getBestYaws()[i]);
        const double d=std::max(0.,tip_x-tip_x_cap);
        expected_pen=std::max(expected_pen,d/(1.+c.getBestTimes()[i]));
    }
    EXPECT_GT(expected_pen,0.);
    EXPECT_NEAR(6.*expected_pen,c.getDebugMetrics().executed_total_cost,1e-9);

    // 3. Boundary turn sweep at t=0: turning +90 deg puts all walking COM/tip poses
    //    inside x <= 0.50, while the swept cane tip at t=0 crosses x = 0.50.
    const double sweep_x_cap=0.50;
    const auto sweep_box=box(-2.,sweep_x_cap,-2.,2.);
    ConvexCorridor::TimeLayers sweep_layers;
    sweep_layers.layers={makeLayer(0.,step_dt,{sweep_box})};
    c.setConvexCorridor({sweep_box});
    c.setTimedCorridor(sweep_layers);
    c.resetWarmStart();
    ASSERT_TRUE(c.seedReference(*model,{{0.,0.},{0.,2.}}));
    c.plan(model,Eigen::Vector3d(0.,2.,0.));
    ASSERT_TRUE(c.lastPlanValid());
    const double first_yaw=c.getBestYaws().front();
    const double expected_sweep_d=cane_len*std::cos(first_yaw)-sweep_x_cap;
    ASSERT_GT(expected_sweep_d,.1);
    EXPECT_NEAR(6.*expected_sweep_d,c.getDebugMetrics().executed_total_cost,1e-9);
}

TEST(TimedMpcRuntime, SharedWindowBoundaryUsesBothUnions) {
    MpcController c;
    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };
    const auto left=box(-2.,0.,-1.,1.),right=box(-.25,2.,-1.,1.);
    ConvexCorridor::TimeLayers windows;
    windows.layers={makeLayer(0.,.56,{left}), makeLayer(.56,1.12,{right})};
    c.setConvexCorridor({left});c.setTimedCorridor(windows);
    EXPECT_TRUE(StaticMpcTestAccess::inCorridorAt(c,{-1.,0.},.55));
    EXPECT_FALSE(StaticMpcTestAccess::inCorridorAt(c,{-1.,0.},.56));
    EXPECT_TRUE(StaticMpcTestAccess::inCorridorAt(c,{0.,0.},.56));
    EXPECT_FALSE(StaticMpcTestAccess::inCorridorAt(c,{1.,0.},.56));
    EXPECT_TRUE(StaticMpcTestAccess::inCorridorAt(c,{1.,0.},.57));
    EXPECT_FALSE(StaticMpcTestAccess::inCorridorAt(c,{1.,0.},1.13));
    c.setConvexCorridor({left});
    EXPECT_TRUE(StaticMpcTestAccess::inCorridorAt(c,{-1.,0.},1.13));
}

TEST(TimedMpcRuntime, GoalSectionUsesInterpolatedArrivalTimeAndKeepsReferenceSide) {
    MpcController c;
    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };
    ConvexCorridor::TimeLayers windows;
    windows.reference={{0.,0.},{3.,0.}};
    windows.layers={
        makeLayer(0.,1.,{box(-1.,4.,-1.,.25)}),
        makeLayer(1.,2.,{box(-1.,4.,-.25,1.),box(-1.,4.,1.25,2.)})
    };
    c.setTimedCorridor(windows);
    c.setTimedGoalSection(windows,3.,{5.,0.},.1);
    const std::vector<Eigen::Vector3d> crossing{{2.,.7,0.},{4.,.7,0.}};
    const auto before_boundary=StaticMpcTestAccess::goalSectionScore(c,crossing,{.4,1.4});
    EXPECT_NEAR(.45,before_boundary.distance,1e-12);
    EXPECT_DOUBLE_EQ(1.,before_boundary.imbalance);
    const auto at_boundary=StaticMpcTestAccess::goalSectionScore(c,crossing,{.4,1.6});
    EXPECT_NEAR(.45,at_boundary.distance,1e-12);
    EXPECT_DOUBLE_EQ(1.,at_boundary.imbalance);
    const auto after_boundary=StaticMpcTestAccess::goalSectionScore(c,crossing,{.4,1.8});
    EXPECT_DOUBLE_EQ(0.,after_boundary.distance);
    EXPECT_NEAR(std::pow(.52,4),after_boundary.imbalance,1e-12);
    const auto disconnected=StaticMpcTestAccess::goalSectionScore(c,{{2.,1.6,0.},{4.,1.6,0.}},{1.1,1.8});
    EXPECT_NEAR(.6,disconnected.distance,1e-12);
    EXPECT_DOUBLE_EQ(1.,disconnected.imbalance);
    const auto short_rollout=StaticMpcTestAccess::goalSectionScore(c,{{2.5,.7,0.}},{1.5});
    EXPECT_DOUBLE_EQ(.5,short_rollout.distance);
    EXPECT_NEAR(after_boundary.imbalance,short_rollout.imbalance,1e-12);
}

TEST(TimedMpcRuntime, GoalSectionSelectsDownstreamRegionContainingLookaheadWithoutMergingUpstreamWideRegion) {
    MpcController c;
    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };
    // 3 reference segments: section at lookahead=1.2 lies on reference segment index 1 (x=1.2, y=0).
    // Layer 0 has 1 single region covering the whole reference (index 0, not index 1).
    // Layer 1 has 5 regions ordered upstream -> downstream:
    //   two earlier regions that don't reach x=1.2,
    //   an upstream wide open region containing (1.2,0) with y in [-0.6, 1.8],
    //   a downstream narrowed bypass region containing (1.2,0) with y in [-0.6, 0.4] (must be selected, NOT merged with upstream!),
    //   and a disconnected region across an obstacle/pedestrian with y in [1.8, 2.6] (does not contain y=0).
    // Layer 2 is empty (must fall back to 1.0 m absent-layer penalty).
    ConvexCorridor::TimeLayers windows;
    windows.reference={{0.,0.},{1.,0.},{2.,0.},{3.,0.}};
    windows.layers={
        makeLayer(0.,0.7,{box(-1.,3.5,-0.5,0.5)}),
        makeLayer(0.7,1.4,{
            box(-1.,0.6,-1.,1.),
            box(0.4,0.9,-1.,1.),
            box(0.0,1.25,-0.6,1.8),
            box(0.8,2.5,-0.6,0.4),
            box(0.9,2.5,1.8,2.6)
        }),
        makeLayer(1.4,2.1,{})
    };
    c.setTimedCorridor(windows);
    c.setTimedGoalSection(windows,1.2,{5.,0.},.1);
    ASSERT_TRUE(c.hasTimedGoalSection());
    EXPECT_EQ(2,c.validTimedGoalSectionLayers());

    // Layer 0: single region at index 0 found geometrically -> y in [-0.5, 0.5].
    const auto s_l0=StaticMpcTestAccess::goalSectionScore(c,{{0.8,0.4,0.},{1.6,0.4,0.}},{0.1,0.5});
    EXPECT_DOUBLE_EQ(0.,s_l0.distance);
    // Layer 1: downstream region [-0.6, 0.4] selected (center y=-0.1, half-width 0.5).
    // y=-0.1 is centered (0 distance, 0 imbalance); y=1.1 lies outside the downstream region by 0.7 (not pulled into upstream wide region!).
    const auto s_l1_mid=StaticMpcTestAccess::goalSectionScore(c,{{0.8,-0.1,0.},{1.6,-0.1,0.}},{0.8,1.2});
    EXPECT_DOUBLE_EQ(0.,s_l1_mid.distance);
    EXPECT_NEAR(0.,s_l1_mid.imbalance,1e-12);
    const auto s_l1_up=StaticMpcTestAccess::goalSectionScore(c,{{0.8,1.1,0.},{1.6,1.1,0.}},{0.8,1.2});
    EXPECT_NEAR(0.7,s_l1_up.distance,1e-12);
    // Layer 2 empty: 1.0 m absent-layer penalty.
    const auto s_l2_empty=StaticMpcTestAccess::goalSectionScore(c,{{0.8,0.0,0.},{1.6,0.0,0.}},{1.5,1.9});
    EXPECT_DOUBLE_EQ(1.0,s_l2_empty.distance);
}

TEST(TimedMpcRuntime, GoalSectionImbalanceIsSymmetricQuarticAndIndependentOfWidth) {
    MpcController c;
    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };
    ConvexCorridor::TimeLayers windows;
    windows.reference={{0.,0.},{3.,0.}};
    windows.layers={makeLayer(0.,2.,{box(-1.,4.,-1.,1.)})};
    c.setTimedCorridor(windows);
    c.setTimedGoalSection(windows,3.,{5.,0.},.1);
    const auto crossing_cost=[&](double y) {
        return StaticMpcTestAccess::goalSectionScore(c,{{2.,y,0.},{4.,y,0.}},{.5,1.5});
    };
    EXPECT_DOUBLE_EQ(0.,crossing_cost(0.).imbalance);
    EXPECT_NEAR(.0001,crossing_cost(.1).imbalance,1e-12);
    EXPECT_NEAR(.0256,crossing_cost(.4).imbalance,1e-12);
    EXPECT_NEAR(.4096,crossing_cost(.8).imbalance,1e-12);
    EXPECT_NEAR(crossing_cost(.8).imbalance,crossing_cost(-.8).imbalance,1e-12);
    EXPECT_DOUBLE_EQ(0.,crossing_cost(.8).distance);

    windows.layers.front().regions={box(-1.,4.,-2.,2.)};
    c.setTimedGoalSection(windows,3.,{5.,0.},.1);
    EXPECT_NEAR(.0256,crossing_cost(.8).imbalance,1e-12);
}

TEST(TimedMpcRuntime, TerminalRolloutPaysForCrossedGoalSection) {
    auto model=StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c,4);
    StaticMpcTestAccess::sampling(c,1,1,0.);
    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };
    const auto region=box(-2.,6.,-1.,3.);
    ConvexCorridor::TimeLayers windows;
    windows.reference={{0.,0.},{5.,0.}};
    windows.layers={makeLayer(0.,4*model->stepDuration(),{region})};
    c.setConvexCorridor({region});
    c.setTimedCorridor(windows);
    const Eigen::Vector3d objective(5.,0.,0.);
    c.plan(model,objective);
    ASSERT_TRUE(c.lastPlanValid());
    const auto path=c.getBestPath();
    const auto& times=c.getBestTimes();
    const auto first_step=std::lower_bound(times.begin(),times.end(),model->stepDuration()-1e-9);
    ASSERT_NE(first_step,times.end());
    const Eigen::Vector2d early_goal=path[first_step-times.begin()].head<2>();
    const Eigen::Vector2d late_goal=path.back().head<2>();
    ASSERT_GT(late_goal.x(),early_goal.x()+.02);
    const double section=.5*(early_goal.x()+late_goal.x());
    const double radius=.001;

    c.setTimedGoalSection(windows,section,late_goal,radius);
    c.plan(model,objective,&late_goal,radius);
    ASSERT_TRUE(c.lastPlanValid());
    ASSERT_TRUE(c.optimizationEvidence().selected_terminal);
    EXPECT_NEAR(.0625,c.getDebugMetrics().executed_total_cost,1e-12);

    c.setTimedGoalSection(windows,section,early_goal,radius);
    c.plan(model,objective,&early_goal,radius);
    ASSERT_TRUE(c.lastPlanValid());
    ASSERT_TRUE(c.optimizationEvidence().selected_terminal);
    EXPECT_DOUBLE_EQ(0.,c.getDebugMetrics().executed_total_cost);
}

TEST(TimedMpcRuntime, WeightedReplayAllowsCaneOverhangWithValidComAndFoot) {
    auto model=StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::footprint(c,true);
    StaticMpcTestAccess::straightSampling(c);
    auto makeLayer=[](double start,double end,std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start=start;l.end=end;l.regions=std::move(regs);
        l.feasible=!l.regions.empty();l.complete=l.feasible;
        return l;
    };
    const Eigen::Vector3d goal(2.,0.,0.);
    const auto left=box(-1.,.45), right=box(.35,1.5), narrow=box(-1.,.85);
    c.setConvexCorridor({left,right});
    ConvexCorridor::TimeLayers windows;
    windows.layers={makeLayer(0.,model->stepDuration(),{left,right})};
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    ASSERT_TRUE(c.optimizationEvidence().reroll_valid);
    ASSERT_FALSE(c.getBestFootsteps().empty());
    const auto shape=HumanCaneFootprint::relative(c.footprintConfig(),0.);
    const auto root=model->getCOMPos().head<2>().eval();
    const auto endpoint=c.getBestPath().back().head<2>().eval();
    EXPECT_FALSE(ConvexCorridor::containsFootprint(left,root,shape));
    EXPECT_FALSE(ConvexCorridor::containsFootprint(right,root,shape));
    EXPECT_TRUE(ConvexCorridor::containsFootprint(narrow,root,shape));
    EXPECT_TRUE(ConvexCorridor::contains(narrow,endpoint));
    EXPECT_TRUE(ConvexCorridor::contains(narrow,c.getBestFootsteps().front().position));
    EXPECT_FALSE(ConvexCorridor::containsFootprint(narrow,endpoint,shape));

    windows.layers.front().regions={narrow};
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    const auto& evidence=c.optimizationEvidence();
    EXPECT_GT(evidence.evaluated,0u);
    EXPECT_EQ(evidence.evaluated,evidence.valid);
    EXPECT_GT(evidence.weighted_checks,0);
    EXPECT_TRUE(evidence.reroll_valid);
    EXPECT_EQ(c.optimizationEvidence().weighted_rejects,0);
    EXPECT_FALSE(ConvexCorridor::containsFootprint(narrow,c.getBestPath().back().head<2>(),shape));
}

TEST(TimedMpcRuntime, FullFootprintCannotCoverAnUncertifiedHole) {
    const std::vector<ConvexCorridor::Segment> regions{
        box(-1.,.25,-1.,1.),box(.45,1.,-1.,1.),
        box(.2,.5,-1.,-.1),box(.2,.5,.1,1.)};
    const auto boundary=ConvexCorridor::unionBoundary(regions);
    const ConvexCorridor::Polygon shape{{-.5,-.5},{.5,-.5},{.5,.5},{-.5,.5}};
    EXPECT_FALSE(ConvexCorridor::containsFootprintInUnion(regions,boundary,{0.,0.},shape));
    EXPECT_TRUE(ConvexCorridor::containsFootprintInUnion(regions,boundary,{-.5,0.},shape));
}

TEST(TimedMpcRuntime, ExecutionEpochRecheckCatchesLatencyWithoutChangingModel) {
    auto m=StaticMpcTestAccess::model();MpcController c;StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::straightSampling(c);c.setCollision(StaticMpcTestAccess::map());c.setConvexCorridor({box()});
    ASSERT_TRUE(c.setTimedPedestrians({movingBox(Eigen::Vector2d(0,1),Eigen::Vector2d(0,-2))},0.));
    c.plan(m,Eigen::Vector3d(2,0,0));ASSERT_TRUE(c.lastPlanValid());
    const auto pos=m->getCOMPos();const auto state=m->getState();
    EXPECT_FALSE(c.revalidateTimedPath(.2));EXPECT_FALSE(c.lastPlanValid());
    EXPECT_TRUE(c.getBestFootsteps().empty());
    EXPECT_TRUE(c.getDebugMetrics().timed_execution_checked);EXPECT_FALSE(c.getDebugMetrics().timed_execution_safe);
    EXPECT_EQ(pos,m->getCOMPos());EXPECT_EQ(state,m->getState());
    ASSERT_TRUE(c.collisionWitness().valid);EXPECT_DOUBLE_EQ(.2,c.collisionWitness().observation_age);
}

TEST(TimedMpcRuntime, InvalidBindingFailsClosedAndExplicitAblationRestoresBaseline) {
    auto m=StaticMpcTestAccess::model();MpcController c;StaticMpcTestAccess::configure(c);
    c.setCollision(StaticMpcTestAccess::map());c.setConvexCorridor({box()});
    EXPECT_FALSE(c.setTimedPedestrians({movingBox(Eigen::Vector2d(0,0),Eigen::Vector2d::Zero())},-1.));
    c.plan(m,Eigen::Vector3d(2,0,0));EXPECT_FALSE(c.lastPlanValid());
    StaticMpcTestAccess::timedEnable(c,false);
    EXPECT_TRUE(c.setTimedPedestrians({movingBox(Eigen::Vector2d(0,0),Eigen::Vector2d::Zero())},0.));
    c.plan(m,Eigen::Vector3d(2,0,0));EXPECT_TRUE(c.lastPlanValid());
}

TEST(FootprintMpcRuntime, DISABLED_BenchmarkSameBudget) {
    auto m=StaticMpcTestAccess::model();MpcController c;StaticMpcTestAccess::coldStartBudget(c);
    c.setCollision(StaticMpcTestAccess::wideMap());c.setConvexCorridor({box(-9,9,-9,9)});
    std::array<std::vector<double>,2> timings;
    for(int repeat=0;repeat<55;++repeat)for(int mode=0;mode<2;++mode) {
        StaticMpcTestAccess::footprint(c,mode);c.resetWarmStart();StaticMpcTestAccess::seed(c,0);
        ASSERT_TRUE(c.setTimedPedestrians({movingBox(Eigen::Vector2d(6,6),Eigen::Vector2d(.1,0))},.1));
        c.plan(m,Eigen::Vector3d(5,0,0));ASSERT_TRUE(c.lastPlanValid());
        if(repeat>=5)timings[mode].push_back(c.lastPlanTimeMs());
    }
    for(int mode=0;mode<2;++mode) {
        auto& t=timings[mode];std::sort(t.begin(),t.end());
        std::cout<<"FOOTPRINT_BENCH enabled="<<mode<<" median_ms="<<t[t.size()/2]<<" p95_ms="<<t[47]<<std::endl;
    }
}

// Opt-in measured benchmark; same seed and sample budget, no timing assertion.
TEST(TimedMpcRuntime, DISABLED_BenchmarkSameMppiWork) {
    auto m=StaticMpcTestAccess::model();MpcController c;StaticMpcTestAccess::coldStartBudget(c);
    c.setCollision(StaticMpcTestAccess::wideMap());c.setConvexCorridor({box(-9,9,-9,9)});
    std::array<std::vector<double>,2> timings;
    for(int repeat=0;repeat<105;++repeat)for(int mode=0;mode<2;++mode) {
        c.resetWarmStart();StaticMpcTestAccess::seed(c,0);
        if(mode)c.setTimedPedestrians({movingBox(Eigen::Vector2d(6,6),Eigen::Vector2d(.1,0))},.1);
        else c.clearTimedPedestrians();
        c.plan(m,Eigen::Vector3d(5,0,0));ASSERT_TRUE(c.lastPlanValid());
        if(repeat>=5)timings[mode].push_back(c.lastPlanTimeMs());
    }
    for(int mode=0;mode<2;++mode) {
        auto& t=timings[mode];std::sort(t.begin(),t.end());
        std::cout << "TIMED_BENCH mode="<<mode<<" median_ms="<<t[t.size()/2]<<" p95_ms="<<t[95]<<std::endl;
    }
}

TEST(MarginMpcRuntime, DISABLED_BenchmarkSameBudget) {
    const auto model = StaticMpcTestAccess::model();
    MpcController controller;
    StaticMpcTestAccess::coldStartBudget(controller);
    StaticMpcTestAccess::nominalWidth(controller, .1);
    StaticMpcTestAccess::footprint(controller, true);
    controller.setConvexCorridor({box(-3., 2.4, -1., .85), box(2., 9., -1., .85)});
    const std::vector<TimedPedestrianCollision::Obstacle> people{
        movingBox({2., .64}, {0., 0.}), movingBox({3.2, -.65}, {.05, 0.}),
        movingBox({1.8, 2.}, {0., -.1}), movingBox({4.8, 1.5}, {-.1, 0.}),
        movingBox({-.8, -2.}, {0., .1})};
    for (size_t count : {0u, 1u, 5u}) {
        std::array<std::vector<double>,4> timings;
        std::array<int,4> grouped = {};
        ASSERT_TRUE(controller.setTimedPedestrians({people.begin(), people.begin()+count}, .1));
        for (int repeat=0; repeat<105; ++repeat) {
            for (size_t mode=0; mode<timings.size(); ++mode) {
                StaticMpcTestAccess::marginCost(controller, mode%2 == 1);
                StaticMpcTestAccess::passingMode(controller, mode/2 == 1);
                controller.resetWarmStart();
                StaticMpcTestAccess::seed(controller, 0);
                controller.plan(model, {5.,0.,0.});
                ASSERT_TRUE(controller.lastPlanValid());
                if (repeat>=5) {
                    timings[mode].push_back(controller.lastPlanTimeMs());
                    for (const auto& iteration : controller.optimizationEvidence().passing_iterations)
                        grouped[mode] += iteration.selected_mode != 0;
                }
            }
        }
        for (size_t mode=0; mode<timings.size(); ++mode) {
            auto& times = timings[mode];
            std::sort(times.begin(),times.end());
            std::cout<<"MPPI_BENCH people="<<count<<" margin="<<mode%2<<" passing="<<mode/2
                     <<" median_ms="<<times[50]<<" p95_ms="<<times[94]<<" grouped="<<grouped[mode]<<'\n';
        }
    }
}

TEST(TimedMpcRuntime, GoalPointModePenalizesLateralOffsetWithoutOvershootOrImbalance) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c, 8);
    StaticMpcTestAccess::sampling(c, 1, 1, 0.);
    auto makeLayer = [](double start, double end, std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start = start; l.end = end; l.regions = std::move(regs);
        l.feasible = !l.regions.empty(); l.complete = l.feasible;
        return l;
    };
    const auto region = box(-2., 8., -2., 2.);
    ConvexCorridor::TimeLayers windows;
    // Reference offset laterally at y = 0.5 while robot walks straight along y = 0.
    windows.reference = {{0., 0.5}, {5., 0.5}};
    windows.layers = {makeLayer(0., 8 * model->stepDuration(), {region})};
    c.setConvexCorridor({region});
    c.setTimedCorridor(windows);
    const Eigen::Vector3d objective(5., 0.5, 0.);
    const Eigen::Vector2d final_goal(5., 0.5);

    // Local goal section: y = 0 lies well inside [-2, 2], so progress distance is 0, only small quartic imbalance.
    c.setTimedGoalSection(windows, 1.2, final_goal, 0.2, false);
    ASSERT_TRUE(c.hasTimedGoalSection());
    ASSERT_FALSE(c.hasTimedGoalPoint());
    c.plan(model, objective, &final_goal, 0.2);
    ASSERT_TRUE(c.lastPlanValid());
    const double section_cost = c.getDebugMetrics().executed_total_cost;

    // Fixed lookahead point: y = 0 crosses x = 1.2 at ~0.5 m lateral offset from p_look=(1.2, 0.5),
    // paying (w_goal / N) * |offset| even though the 8-step trajectory continues past 1.2 m to ~4.3 m.
    c.setTimedGoalSection(windows, 1.2, final_goal, 0.2, true);
    ASSERT_FALSE(c.hasTimedGoalSection());
    ASSERT_TRUE(c.hasTimedGoalPoint());
    c.plan(model, objective, &final_goal, 0.2);
    ASSERT_TRUE(c.lastPlanValid());
    const double point_cost = c.getDebugMetrics().executed_total_cost;
    EXPECT_GT(point_cost, section_cost + 0.5);
    EXPECT_LT(point_cost, 3.0);  // Must NOT charge step-8 overshoot (~3.1 m * w_goal/N > 9.0).
}

TEST(TimeLayerAdmission, ChecksCentroidAtSweepsAndSharedBoundariesOnlyThroughStepTwo) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c, 4);
    StaticMpcTestAccess::sampling(c, 1, 1, 0.);
    StaticMpcTestAccess::footprint(c, true);
    StaticMpcTestAccess::unifiedCorridorPenalty(c, true);
    const auto wide = box(-5.,5.,-5.,5.);
    c.setConvexCorridor({wide});
    c.plan(model, Eigen::Vector3d(5.,0.,0.));
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_TRUE(c.nextStepsFitTimeLayers()); // Spatial-only planning.
    const double T = model->stepDuration();
    auto restrictWindow = [&](double start, double end, double xmax) {
        ConvexCorridor::TimeLayers layers;
        layers.layers.resize(2);
        layers.layers[0].end = 4*T;
        layers.layers[0].regions = {wide};
        layers.layers[1].start = start;
        layers.layers[1].end = end;
        layers.layers[1].regions = {box(-5.,xmax,-5.,5.)};
        c.setTimedCorridor(layers);
    };
    // At t=0 the COM is at zero, the area centroid at +0.21347 m and tip at +0.65 m.
    restrictWindow(0.,.01,.213);
    EXPECT_FALSE(c.nextStepsFitTimeLayers());
    restrictWindow(0.,.01,.214);
    EXPECT_TRUE(c.nextStepsFitTimeLayers());
    restrictWindow(T+.06,T+.08,-1.);
    EXPECT_FALSE(c.nextStepsFitTimeLayers());
    restrictWindow(2*T,4*T,-1.);
    EXPECT_FALSE(c.nextStepsFitTimeLayers());
    restrictWindow(2*T+.01,4*T,-1.);
    EXPECT_TRUE(c.nextStepsFitTimeLayers());
}

TEST(TimeLayerAdmission, ShortTerminalPlanUsesOnlyAvailableSamples) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c, 8);
    StaticMpcTestAccess::sampling(c, 1, 1, 0.);
    StaticMpcTestAccess::footprint(c, true);
    const auto wide = box(-5.,5.,-5.,5.);
    c.setConvexCorridor({wide});
    ConvexCorridor::TimeLayers layers;
    layers.layers.resize(1);
    layers.layers[0].end = model->stepDuration();
    layers.layers[0].regions = {wide};
    c.setTimedCorridor(layers);
    const Eigen::Vector2d goal(.25,0.);
    c.plan(model,Eigen::Vector3d(.25,0.,0.),&goal,.5);
    ASSERT_TRUE(c.lastPlanValid());
    ASSERT_EQ(1,c.timedViolationStats().steps);
    EXPECT_TRUE(c.nextStepsFitTimeLayers());
    layers.layers[0].end -= .01;
    c.setTimedCorridor(layers);
    EXPECT_FALSE(c.nextStepsFitTimeLayers());
}

TEST(TimedMpcRuntime, TimedViolationStatsRecordedEvenWhenWeightIsZero) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c, 4);
    StaticMpcTestAccess::sampling(c, 1, 1, 0.);
    StaticMpcTestAccess::timedPenaltyOnly(c, 0.0);
    StaticMpcTestAccess::footprint(c, true);  // Record tip violations even at zero weight.
    auto makeLayer = [](double start, double end, std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start = start; l.end = end; l.regions = std::move(regs);
        l.feasible = !l.regions.empty(); l.complete = l.feasible;
        return l;
    };
    const double T = model->stepDuration();
    ConvexCorridor::TimeLayers windows;
    windows.reference = {{0., 0.}, {5., 0.}};
    // Layer 0 covers [0, 2T] up to x=6; Layer 1 covers [2T, 4T] truncated at x=0.5 so steps 2..3 violate Layer 1
    // while remaining inside the spatial union [-2, 6].
    windows.layers = {
        makeLayer(0., 2 * T, {box(-2., 6., -2., 2.)}),
        makeLayer(2 * T, 4 * T, {box(-2., 0.5, -2., 2.)}),
    };
    c.setConvexCorridor({box(-2., 6., -2., 2.), box(-2., 0.5, -2., 2.)});
    c.setTimedCorridor(windows);
    c.plan(model, Eigen::Vector3d(5., 0., 0.));
    ASSERT_TRUE(c.lastPlanValid());
    const auto& tv = c.timedViolationStats();
    EXPECT_EQ(4, tv.steps);
    EXPECT_GT(tv.violated_steps, 0);
    EXPECT_GT(tv.penalty_sum, 0.);
    EXPECT_GT(tv.max_step_penalty, 0.);
}

TEST(StaticMpcRuntime, WarmStartZeroColdStartLeftShiftReevaluationAndClear) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizonTurnLimit(c,false);
    StaticMpcTestAccess::horizon(c, 8);
    StaticMpcTestAccess::sampling(c, 128, 2, 0.35);
    c.setConvexCorridor({box(-2.0, 6.0, -6.0, 6.0)});
    const Eigen::Vector3d target(2.0, -2.0, 0.0);

    // 1. The manager checks the selected command. MPPI may evaluate larger turns at any step.
    const double over = 46.0 * M_PI / 180.0;
    const double under = 44.0 * M_PI / 180.0;
    std::vector<double> large_first(8, 0.0); large_first[0] = over;
    std::vector<double> large_later(8, 0.0); large_later[3] = -over;
    std::vector<double> good(8, under);
    EXPECT_TRUE(std::isfinite(StaticMpcTestAccess::rolloutCost(c, *model, large_first, target)));
    EXPECT_TRUE(std::isfinite(StaticMpcTestAccess::rolloutCost(c, *model, large_later, target)));
    EXPECT_TRUE(std::isfinite(StaticMpcTestAccess::rolloutCost(c, *model, good, target)));

    // 2. Cold start (no warm start yet): must initialize from [0..0], then store left-shifted warm start.
    c.resetWarmStart("TEST_COLD");
    const Eigen::Vector3d cmd1 = c.plan(model, target);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_FALSE(c.optimizationEvidence().used_warm_start);
    ASSERT_EQ(c.optimizationEvidence().initial_mean.size(), 8u);
    for (double u : c.optimizationEvidence().initial_mean) EXPECT_DOUBLE_EQ(u, 0.0);
    const auto prev_controls = c.getBestControls();
    ASSERT_EQ(prev_controls.size(), 8u);
    const auto stored_warm = StaticMpcTestAccess::warm(c);
    ASSERT_EQ(stored_warm.size(), 8u);
    for (size_t i = 0; i < 7; ++i) EXPECT_NEAR(stored_warm[i], prev_controls[i + 1], 1e-12);
    EXPECT_DOUBLE_EQ(stored_warm[7], 0.0);

    // 3. Advance actual state by step 1 and replan: must inherit left-shifted relative steering sequence.
    model->SetCtrlParams(cmd1);
    model->updateOneStep();
    model->prepareNextStep();
    const Eigen::Vector3d cmd2 = c.plan(model, target);
    ASSERT_TRUE(c.lastPlanValid());
    ASSERT_FALSE(c.getBestControls().empty());
    EXPECT_DOUBLE_EQ(cmd2.z(), c.getBestControls().front());
    EXPECT_TRUE(c.optimizationEvidence().used_warm_start);
    ASSERT_EQ(c.optimizationEvidence().initial_mean.size(), 8u);
    for (size_t i = 0; i < 7; ++i) {
        EXPECT_NEAR(c.optimizationEvidence().initial_mean[i], prev_controls[i + 1], 1e-12);
    }
    EXPECT_DOUBLE_EQ(c.optimizationEvidence().initial_mean[7], 0.0);

    // 4. Clearing warm start resets next cycle back to [0..0] cold start.
    c.resetWarmStart("TEST_CLEAR");
    EXPECT_TRUE(StaticMpcTestAccess::warm(c).empty());
    c.plan(model, target);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_FALSE(c.optimizationEvidence().used_warm_start);
    for (double u : c.optimizationEvidence().initial_mean) EXPECT_DOUBLE_EQ(u, 0.0);

    // 5. Infeasible warm-start sequence must be re-evaluated and rejected (never executed blindly).
    auto m2 = StaticMpcTestAccess::model();
    StaticMpcTestAccess::setWarm(c, std::vector<double>(8, 0.7)); // sharp left into forbidden wall
    c.setConvexCorridor({box(-0.5, 4.0, -0.35, 0.35)});            // narrow straight corridor
    const Eigen::Vector3d cmd3 = c.plan(m2, Eigen::Vector3d(4.0, 0.0, 0.0));
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_TRUE(c.optimizationEvidence().used_warm_start);
    EXPECT_LT(std::abs(cmd3.z()), 0.35);

    // 6. When no feasible trajectory exists, plan() fails closed and clears warm_start_.
    c.setConvexCorridor({box(-0.1, 0.1, -0.1, 0.1)});
    StaticMpcTestAccess::setWarm(c, std::vector<double>(8, 0.2));
    c.plan(m2, Eigen::Vector3d(4.0, 0.0, 0.0));
    EXPECT_FALSE(c.lastPlanValid());
    EXPECT_TRUE(StaticMpcTestAccess::warm(c).empty());
}

TEST(TimedMpcRuntime, RejectsSpatialViolationsBeforeWeighting) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c, 4);
    StaticMpcTestAccess::timedPenaltyOnly(c, 6.0);
    const double T = model->stepDuration();
    auto makeLayer = [](double start, double end, std::vector<ConvexCorridor::Segment> regs) {
        ConvexCorridor::TimeLayer l;
        l.start = start; l.end = end; l.regions = std::move(regs);
        l.feasible = !l.regions.empty(); l.complete = l.feasible;
        return l;
    };

    // Case 1: Tiny corridor around start only; all 4-step rollouts exit the corridor.
    // No candidate may contribute to a weighted update.
    ConvexCorridor::TimeLayers tiny;
    tiny.reference = {{0., 0.}, {3., 0.}};
    const auto tiny_box = box(-0.2, 0.3, -0.3, 0.3);
    tiny.layers = {makeLayer(0., 4 * T, {tiny_box})};
    c.setConvexCorridor({tiny_box});
    c.setTimedCorridor(tiny);
    StaticMpcTestAccess::sampling(c, 64, 2, 0.35);
    c.plan(model, Eigen::Vector3d(3., 0., 0.));
    EXPECT_FALSE(c.lastPlanValid());
    EXPECT_EQ(c.optimizationEvidence().valid, 0);
    EXPECT_EQ(c.optimizationEvidence().weighted_checks, 0);
    EXPECT_EQ(c.optimizationEvidence().effective_samples, 0.);

    // A narrow strip still admits straight trajectories.
    ConvexCorridor::TimeLayers narrow;
    narrow.reference = {{0., 0.}, {4., 0.}};
    const auto strip = box(-0.5, 4.0, -0.35, 0.35);
    narrow.layers = {makeLayer(0., 4 * T, {strip})};
    c.setConvexCorridor({strip});
    c.setTimedCorridor(narrow);
    c.plan(model, Eigen::Vector3d(4., 0., 0.));
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_GT(c.optimizationEvidence().valid, 0);
    EXPECT_GT(c.optimizationEvidence().weighted_checks, 0);
    EXPECT_GT(c.getDebugMetrics().convex_corridor_reject_count, 0);
    EXPECT_TRUE(std::isfinite(StaticMpcTestAccess::rolloutCost(c, *model, c.getBestControls(), Eigen::Vector3d(4., 0., 0.))));
}

TEST(HorizonTurnLimit, SeedReferenceSequentialRollout) {
    constexpr double kLimitDeg = 45.0;
    constexpr double kLimitRad = kLimitDeg * M_PI / 180.0;

    for (double target_deg : {0.0, 30.0, 90.0, 135.0, -120.0}) {
        auto model = StaticMpcTestAccess::model();
        MpcController c;
        StaticMpcTestAccess::coldStartBudget(c);
        StaticMpcTestAccess::horizonTurnLimit(c, true, kLimitDeg);

        const double rad = target_deg * M_PI / 180.0;
        std::vector<Eigen::Vector2d> ref;
        for (int i = 0; i <= 20; ++i)
            ref.emplace_back(0.3 * i * std::cos(rad), 0.3 * i * std::sin(rad));

        ASSERT_TRUE(c.seedReference(*model, ref));
        const auto& seq = StaticMpcTestAccess::warm(c);
        ASSERT_EQ(seq.size(), 8u);
        for (size_t i = 0; i < seq.size(); ++i) {
            EXPECT_LE(std::abs(seq[i]), kLimitRad + 1e-9)
                << "target_deg=" << target_deg << " step=" << i;
        }
        if (std::abs(target_deg) > 60.0) {
            // Step 0 must hit the +/-45 deg bound, and step 1 must continue turning in the same direction
            // (sequential LFPC rollout, not post-clamped single-step zero-tail).
            EXPECT_NEAR(std::abs(seq[0]), kLimitRad, 1e-6);
            EXPECT_GT(seq[0] * seq[1], 0.0);
        }
    }
}

TEST(HorizonTurnLimit, TruncatedGaussianSamplingNoBoundaryPileup) {
    constexpr double kLimitDeg = 45.0;
    constexpr double kLimitRad = kLimitDeg * M_PI / 180.0;
    constexpr double kSigma = 0.35;

    for (double mean_deg : {0.0, 30.0, 45.0}) {
        MpcController c;
        StaticMpcTestAccess::coldStartBudget(c);
        StaticMpcTestAccess::horizonTurnLimit(c, true, kLimitDeg);
        StaticMpcTestAccess::sampling(c, 2000, 1, kSigma);
        StaticMpcTestAccess::seed(c, 42);

        const double mean_rad = mean_deg * M_PI / 180.0;
        std::vector<double> mean(8, mean_rad);
        std::vector<double> out_of_bound_incumbent(8, 1.5); // 86 deg > 45 deg; must also be bounded
        const auto seqs = StaticMpcTestAccess::samples(c, mean, out_of_bound_incumbent);
        ASSERT_EQ(seqs.size(), 2000u);

        int near_boundary = 0;
        double min_v = 1e9, max_v = -1e9, sum_v = 0.0;
        const int rand_count = 2000 - 2;
        for (size_t k = 0; k < seqs.size(); ++k) {
            ASSERT_EQ(seqs[k].size(), 8u);
            for (size_t n = 0; n < 8u; ++n) {
                EXPECT_LE(std::abs(seqs[k][n]), kLimitRad + 1e-9);
            }
            if (k >= 2) {
                const double v = seqs[k][0];
                min_v = std::min(min_v, v);
                max_v = std::max(max_v, v);
                sum_v += v;
                if (std::abs(std::abs(v) - kLimitRad) < (0.1 * M_PI / 180.0)) ++near_boundary;
            }
        }
        // Antithetic exact symmetry at mean = 0 deg
        if (mean_deg == 0.0) {
            for (size_t k = 2; k + 1 < seqs.size(); k += 2) {
                EXPECT_NEAR(seqs[k][0] + seqs[k + 1][0], 0.0, 1e-7);
            }
        }
        // No boundary pile-up: even at mean=45 deg, naive clipping would pile ~50% at +45 deg,
        // whereas truncated Gaussian puts < 2% within 0.1 deg of the boundary.
        const double boundary_ratio = double(near_boundary) / double(rand_count);
        EXPECT_LT(boundary_ratio, 0.02) << "mean_deg=" << mean_deg;
        // Full support exploration even at mean=45 deg (no range compression)
        EXPECT_LT(min_v, 0.0) << "mean_deg=" << mean_deg;
        if (mean_deg == 45.0) {
            EXPECT_LT(sum_v / rand_count, 40.0 * M_PI / 180.0);
        }
        std::cout << "[TruncNorm mean=" << mean_deg << "deg] min=" << (min_v * 180.0 / M_PI)
                  << " max=" << (max_v * 180.0 / M_PI)
                  << " mean=" << (sum_v / rand_count * 180.0 / M_PI)
                  << " boundary_0.1deg_ratio=" << boundary_ratio << std::endl;
    }
}

TEST(HorizonTurnLimit, FullHorizonPlanWeightedAndWarmStartStayBounded) {
    constexpr double kLimitDeg = 45.0;
    constexpr double kLimitRad = kLimitDeg * M_PI / 180.0;

    // Reproduce large-yaw recovery: robot facing -91 deg (south), goal to the northeast (+41 deg)
    auto model = StaticMpcTestAccess::model();
    model->reset(Eigen::Vector3d(0.0, 0.0, -91.0 * M_PI / 180.0),
                 Eigen::Vector3d(2.56, -3.03, 0.0), LEFT_LEG, 0);

    MpcController c;
    StaticMpcTestAccess::coldStartBudget(c);
    StaticMpcTestAccess::horizonTurnLimit(c, true, kLimitDeg);
    StaticMpcTestAccess::sampling(c, 256, 2, 0.35);
    StaticMpcTestAccess::seed(c, 5);
    c.setConvexCorridor({box(-5.0, 10.0, -6.0, 6.0)});

    // Reference heading toward goal (6, 0) -> ~132 deg left turn needed
    std::vector<Eigen::Vector2d> ref = {{2.56, -3.03}, {3.57, -2.76}, {6.0, 0.0}};
    ASSERT_TRUE(c.seedReference(*model, ref));
    const Eigen::Vector3d cmd = c.plan(model, Eigen::Vector3d(6.0, 0.0, 0.0), nullptr, 0.25);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_LE(std::abs(cmd.z()), kLimitRad + 1e-9);
    EXPECT_GT(cmd.z(), 15.0 * M_PI / 180.0); // actively turns left toward goal

    const auto& best = c.getBestControls();
    ASSERT_EQ(best.size(), 8u);
    for (size_t i = 0; i < best.size(); ++i) {
        EXPECT_LE(std::abs(best[i]), kLimitRad + 1e-9) << "best step=" << i;
    }
    const auto& warm = StaticMpcTestAccess::warm(c);
    ASSERT_EQ(warm.size(), 8u);
    for (size_t i = 0; i < warm.size(); ++i) {
        EXPECT_LE(std::abs(warm[i]), kLimitRad + 1e-9) << "warm step=" << i;
    }
    // Confirm multi-step turn: both step 0 and step 1 turn left
    EXPECT_GT(best[0], 20.0 * M_PI / 180.0);
    EXPECT_GT(best[1], 15.0 * M_PI / 180.0);
    // Out-of-bound sequence rejected by rolloutSequence itself
    std::vector<double> bad(8, 0.0);
    bad[1] = 60.0 * M_PI / 180.0;
    EXPECT_FALSE(std::isfinite(StaticMpcTestAccess::rolloutCost(c, *model, bad, Eigen::Vector3d(6.0, 0.0, 0.0))));
}

TEST(HorizonTurnLimit, DisabledSwitchPreservesLegacyBehaviorAndBenchmark) {
    auto make_model = []() {
        auto m = StaticMpcTestAccess::model();
        m->reset(Eigen::Vector3d(0.0, 0.0, -91.0 * M_PI / 180.0),
                 Eigen::Vector3d(2.56, -3.03, 0.0), LEFT_LEG, 0);
        return m;
    };
    const std::vector<Eigen::Vector2d> ref = {{2.56, -3.03}, {3.57, -2.76}, {6.0, 0.0}};
    const Eigen::Vector3d goal(6.0, 0.0, 0.0);

    // 1. Default (disabled) reproduces unconstrained >45 deg first step deterministically
    MpcController c_off1, c_off2;
    for (auto* c : {&c_off1, &c_off2}) {
        StaticMpcTestAccess::coldStartBudget(*c);
        StaticMpcTestAccess::horizonTurnLimit(*c, false, 45.0);
        StaticMpcTestAccess::seed(*c, 5);
        c->setConvexCorridor({box(-5.0, 10.0, -6.0, 6.0)});
    }
    auto m1 = make_model(), m2 = make_model();
    ASSERT_TRUE(c_off1.seedReference(*m1, ref));
    ASSERT_TRUE(c_off2.seedReference(*m2, ref));
    EXPECT_GT(std::abs(StaticMpcTestAccess::warm(c_off1)[0]), 45.0 * M_PI / 180.0);
    const auto cmd1 = c_off1.plan(m1, goal);
    const auto cmd2 = c_off2.plan(m2, goal);
    EXPECT_EQ(cmd1.z(), cmd2.z());
    EXPECT_GT(std::abs(cmd1.z()), 45.0 * M_PI / 180.0);

    // 2. Benchmark timing & valid ratio: disabled vs enabled over 20 plans
    auto bench = [&](bool enable) {
        MpcController c;
        StaticMpcTestAccess::coldStartBudget(c);
        StaticMpcTestAccess::horizonTurnLimit(c, enable, 45.0);
        c.setConvexCorridor({box(-5.0, 10.0, -6.0, 6.0)});
        double total_ms = 0.0, valid_ratio_sum = 0.0;
        for (int i = 0; i < 20; ++i) {
            c.resetWarmStart("BENCH");
            StaticMpcTestAccess::seed(c, i + 1);
            auto m = make_model();
            c.seedReference(*m, ref);
            c.plan(m, goal);
            total_ms += c.lastPlanTimeMs();
            valid_ratio_sum += c.getDebugMetrics().valid_sample_ratio;
        }
        return std::make_pair(total_ms / 20.0, valid_ratio_sum / 20.0);
    };
    const auto b_off = bench(false);
    const auto b_on = bench(true);
    std::cout << "[HorizonTurnLimit Bench 20x] OFF: " << b_off.first << " ms, valid_ratio=" << b_off.second
              << " | ON: " << b_on.first << " ms, valid_ratio=" << b_on.second << std::endl;
    EXPECT_GT(b_on.second, 0.9);
}

TEST(DualCenterSampling, CheaperWarmStartDoesNotOverrideVerifiedWeightedCommand) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c, 1);
    StaticMpcTestAccess::dualCenterSampling(c, true);
    StaticMpcTestAccess::sampling(c, 2, 1);
    c.setConvexCorridor({box()});
    StaticMpcTestAccess::setWarm(c, {0.0});
    ASSERT_TRUE(c.setSecondaryReferenceSeed(*model, {{0., 0.}, {2., 1.}}));
    const auto command = c.plan(model, Eigen::Vector3d(2., 0., 0.));
    ASSERT_TRUE(c.lastPlanValid());
    const auto& e = c.optimizationEvidence();
    ASSERT_TRUE(e.dual_center_used);
    ASSERT_EQ(1u, e.weighted_costs.size());
    ASSERT_LT(e.best_verified_costs.front(), e.weighted_costs.front());
    EXPECT_DOUBLE_EQ(e.weighted_costs.front(), c.getDebugMetrics().executed_total_cost);
    EXPECT_DOUBLE_EQ(e.iteration_weighted_first_step_rad.front(), command.z());
    EXPECT_GT(command.z(), 0.);
}

TEST(DualCenterSampling, SplitPreservesBothRawCentersAndBoundsAndDoesNotOverwriteWarmStart) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::coldStartBudget(c);
    StaticMpcTestAccess::horizonTurnLimit(c, true, 45.0);
    StaticMpcTestAccess::dualCenterSampling(c, true);
    StaticMpcTestAccess::sampling(c, 256, 2, 0.35);
    StaticMpcTestAccess::seed(c, 5);

    const double kLimit = 45.0 * M_PI / 180.0;
    const std::vector<double> center_a(8, -35.0 * M_PI / 180.0);
    StaticMpcTestAccess::setWarm(c, center_a);

    // Build Center B from a left-turning A* path (+x -> +y); must NOT overwrite warm_start_.
    const std::vector<Eigen::Vector2d> left_ref = {{0.0, 0.0}, {0.3, 0.8}, {0.3, 4.0}};
    ASSERT_TRUE(c.setSecondaryReferenceSeed(*model, left_ref));
    EXPECT_EQ(StaticMpcTestAccess::warm(c), center_a);
    const auto center_b = StaticMpcTestAccess::secondary(c);
    ASSERT_EQ(center_b.size(), 8u);
    EXPECT_GT(center_b[0], 30.0 * M_PI / 180.0);

    size_t split_a = 0;
    const auto samples = StaticMpcTestAccess::sampleDual(c, center_a, center_b, split_a);
    ASSERT_EQ(samples.size(), 256u);
    EXPECT_EQ(split_a, 128u);
    EXPECT_EQ(samples[0], center_a);
    EXPECT_EQ(samples[128], center_b);
    double sum_a0 = 0.0, sum_b0 = 0.0;
    for (size_t k = 0; k < samples.size(); ++k) {
        ASSERT_EQ(samples[k].size(), 8u);
        for (size_t n = 0; n < 8u; ++n) {
            EXPECT_LE(std::abs(samples[k][n]), kLimit + 1e-9);
        }
        if (k < 128) sum_a0 += samples[k][0];
        else sum_b0 += samples[k][0];
    }
    EXPECT_LT(sum_a0 / 128.0, 0.0);
    EXPECT_GT(sum_b0 / 128.0, 0.0);
}

TEST(DualCenterSampling, RescuesBlockedWarmStartWithNewReferenceCenterAndClearsSecondary) {
    auto model = StaticMpcTestAccess::model();
    // Corridor allows only turning left into +y; warm start aims right into -y (infeasible).
    const std::vector<ConvexCorridor::Segment> north_corridor = {
        box(-0.4, 0.9, -0.15, 0.6),
        box(0.1, 4.0, 0.2, 4.0),
    };
    const std::vector<Eigen::Vector2d> north_ref = {{0.0, 0.0}, {0.6, 0.6}, {2.0, 2.5}};
    const Eigen::Vector3d goal(2.0, 2.5, 0.0);
    const std::vector<double> stale_right_warm(8, -44.0 * M_PI / 180.0);

    // Single-center (dual=false) with tight sigma around stale warm start gets 0 valid samples.
    MpcController c_single;
    StaticMpcTestAccess::coldStartBudget(c_single);
    StaticMpcTestAccess::horizonTurnLimit(c_single, true, 45.0);
    StaticMpcTestAccess::dualCenterSampling(c_single, false);
    StaticMpcTestAccess::sampling(c_single, 256, 2, 0.08);
    StaticMpcTestAccess::seed(c_single, 5);
    c_single.setConvexCorridor(north_corridor);
    StaticMpcTestAccess::setWarm(c_single, stale_right_warm);
    c_single.plan(model, goal);
    EXPECT_FALSE(c_single.lastPlanValid());
    EXPECT_FALSE(c_single.optimizationEvidence().dual_center_used);

    // Dual-center (dual=true) keeps Center A while sampling 128 around Center B and succeeds!
    MpcController c_dual;
    StaticMpcTestAccess::coldStartBudget(c_dual);
    StaticMpcTestAccess::horizonTurnLimit(c_dual, true, 45.0);
    StaticMpcTestAccess::dualCenterSampling(c_dual, true);
    StaticMpcTestAccess::sampling(c_dual, 256, 2, 0.08);
    StaticMpcTestAccess::seed(c_dual, 5);
    c_dual.setConvexCorridor(north_corridor);
    StaticMpcTestAccess::setWarm(c_dual, stale_right_warm);
    ASSERT_TRUE(c_dual.setSecondaryReferenceSeed(*model, north_ref));
    const Eigen::Vector3d cmd = c_dual.plan(model, goal);
    ASSERT_TRUE(c_dual.lastPlanValid());
    const auto& ev = c_dual.optimizationEvidence();
    EXPECT_TRUE(ev.dual_center_used);
    EXPECT_EQ(ev.dual_a_valid, 0);
    EXPECT_GT(ev.dual_b_valid, 0);
    EXPECT_GT(cmd.z(), 0.0);
    EXPECT_TRUE(StaticMpcTestAccess::secondary(c_dual).empty());

    // Subsequent cycle without calling setSecondaryReferenceSeed stays single-center.
    c_dual.plan(model, goal);
    EXPECT_FALSE(c_dual.optimizationEvidence().dual_center_used);
}

TEST(DualCenterSampling, OppositeCentersVerifyWeightedUpdateAndFallbackSafely) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::coldStartBudget(c);
    StaticMpcTestAccess::horizonTurnLimit(c, true, 45.0);
    StaticMpcTestAccess::dualCenterSampling(c, true);
    StaticMpcTestAccess::sampling(c, 256, 2, 0.15);
    StaticMpcTestAccess::seed(c, 5);
    // Symmetric Y-fork corridor: root box [-0.4, 0.45] x [-0.5, 0.5], left arm y >= 0.45, right arm y <= -0.45.
    // Straight ahead (x > 0.45, |y| < 0.45) is outside the corridor!
    c.setConvexCorridor({
        box(-0.4, 0.45, -0.5, 0.5),
        box(0.25, 4.5, 0.45, 3.0),
        box(0.25, 4.5, -3.0, -0.45),
    });
    const std::vector<double> left_warm = {
        42.0 * M_PI / 180.0, 20.0 * M_PI / 180.0, -30.0 * M_PI / 180.0, -30.0 * M_PI / 180.0,
        0.0, 0.0, 0.0, 0.0};
    StaticMpcTestAccess::setWarm(c, left_warm);
    const std::vector<Eigen::Vector2d> right_ref = {{0.0, 0.0}, {0.4, -0.8}, {3.0, -1.0}};
    ASSERT_TRUE(c.setSecondaryReferenceSeed(*model, right_ref));

    c.plan(model, Eigen::Vector3d(4.0, 0.0, 0.0));
    ASSERT_TRUE(c.lastPlanValid());
    const auto& ev = c.optimizationEvidence();
    EXPECT_TRUE(ev.dual_center_used);
    EXPECT_TRUE(ev.dual_opposite_dirs);
    EXPECT_TRUE(ev.reroll_valid);
    EXPECT_GT(ev.dual_a_valid + ev.dual_b_valid, 0);
}

TEST(UnifiedCorridorPenalty, SoftRolloutEvaluatesExactSaturatedPenaltyAndReplacesLegacyTimedCost) {
    auto model = StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::coldStartBudget(c);
    StaticMpcTestAccess::timedPenaltyOnly(c, 6.0);
    StaticMpcTestAccess::horizonTurnLimit(c, true, 45.0);
    StaticMpcTestAccess::unifiedCorridorPenalty(c, true, 3.0, 0.02);

    // Build a 2-layer timed corridor: spatial union covers x in [-0.5, 1.5], y in [-0.5, 0.5],
    // while layer 0 [0, 1.4] ends earlier at x = 0.6 so the cane tip violates layer 0 even when COM/foot stay inside.
    ConvexCorridor::TimeLayers tl;
    tl.layers.push_back({0.0, 1.4, {}, {box(-0.5, 0.6, -0.5, 0.5)}, 1.1, true, true});
    tl.layers.push_back({1.4, 3.0, {}, {box(-0.5, 1.5, -0.5, 0.5)}, 2.0, true, true});
    c.setConvexCorridor(tl.spatialUnion().segments);
    c.setTimedCorridor(tl);
    StaticMpcTestAccess::prepareBoundary(c);

    // 8 straight steps travel ~4.2 m > x=1.5 -> COM & foot leave spatial union on later steps.
    const std::vector<double> straight(8, 0.0);
    // Strict admission rejects immediately.
    const auto strict_r = StaticMpcTestAccess::rolloutFull(c, *model, straight, Eigen::Vector3d(5.0, 0.0, 0.0), false);
    EXPECT_FALSE(strict_r.valid);
    EXPECT_FALSE(strict_r.spatial_feasible);

    // Soft rollout completes all 8 steps with finite saturated penalty <= 8 * 3 * 3.0 = 72.0 (no double penalty!).
    const auto soft_r = StaticMpcTestAccess::rolloutFull(c, *model, straight, Eigen::Vector3d(5.0, 0.0, 0.0), true);
    ASSERT_TRUE(soft_r.valid);
    EXPECT_FALSE(soft_r.spatial_feasible);
    EXPECT_EQ(soft_r.steps, 8);
    EXPECT_GT(soft_r.cost, 0.0);
    EXPECT_LE(soft_r.cost, 8.0 * 3.0 * 3.0 + 1e-6);
    EXPECT_DOUBLE_EQ(soft_r.cost, soft_r.unified_penalty_sum);
    // Verify the penalty does NOT multiply by timed_corridor_violation_weight (6.0) again.
    MpcController c_alt = c;
    StaticMpcTestAccess::timedPenaltyOnly(c_alt, 99.0);
    StaticMpcTestAccess::unifiedCorridorPenalty(c_alt, true, 3.0, 0.02);
    c_alt.setConvexCorridor(tl.spatialUnion().segments);
    c_alt.setTimedCorridor(tl);
    StaticMpcTestAccess::prepareBoundary(c_alt);
    const auto soft_r_alt = StaticMpcTestAccess::rolloutFull(c_alt, *model, straight, Eigen::Vector3d(5.0, 0.0, 0.0), true);
    EXPECT_NEAR(soft_r_alt.cost, soft_r.cost, 1e-9);
}

TEST(UnifiedCorridorPenalty, StrictlyEnforces8StepSpatialAdmissionAndFallsBackOrStops) {
    auto model = StaticMpcTestAccess::model();

    // Case 1: Y-fork corridor where weighted average across both arms goes into blocked center ->
    // final output MUST still be 8-step spatially feasible (either verified weighted or feasible fallback).
    MpcController c;
    StaticMpcTestAccess::coldStartBudget(c);
    StaticMpcTestAccess::horizonTurnLimit(c, true, 45.0);
    StaticMpcTestAccess::unifiedCorridorPenalty(c, true, 3.0, 0.02);
    StaticMpcTestAccess::temperature(c, 0.8);
    StaticMpcTestAccess::sampling(c, 256, 2, 0.35);
    StaticMpcTestAccess::seed(c, 5);
    c.setConvexCorridor({
        box(-0.4, 0.55, -0.5, 0.5),
        box(0.25, 6.0, 0.45, 3.5),
        box(0.25, 6.0, -3.5, -0.45),
    });
    c.plan(model, Eigen::Vector3d(5.0, 0.0, 0.0));
    ASSERT_TRUE(c.lastPlanValid());
    const auto& ev = c.optimizationEvidence();
    ASSERT_EQ(ev.iteration_valid_counts.size(), 2u);
    ASSERT_EQ(ev.iteration_feasible_counts.size(), 2u);
    ASSERT_EQ(ev.iteration_feasible_weight_sums.size(), 2u);
    ASSERT_EQ(ev.iteration_max_weights.size(), 2u);
    // All 256 samples complete rollout in unified soft mode, while only a subset is spatially feasible.
    EXPECT_EQ(ev.iteration_valid_counts[0], 256);
    EXPECT_GT(ev.iteration_feasible_counts[0], 0);
    EXPECT_LT(ev.iteration_feasible_counts[0], 256);
    EXPECT_GT(ev.iteration_feasible_weight_sums[0], 0.0);
    EXPECT_LE(ev.iteration_feasible_weight_sums[0], 1.0 + 1e-9);
    EXPECT_GT(ev.iteration_max_weights[0], 0.0);
    EXPECT_LE(ev.iteration_max_weights[0], 1.0 + 1e-9);
    // Replay verification strictly confirms spatial feasibility of the admitted trajectory.
    EXPECT_TRUE(ev.reroll_valid);
    for (const auto& pt : c.getBestPath()) {
        EXPECT_TRUE(StaticMpcTestAccess::inCorridorAt(c, pt.head<2>(), 0.0));
    }
    for (const auto& fs : c.getBestFootsteps()) {
        EXPECT_TRUE(StaticMpcTestAccess::inCorridorAt(c, fs.position, 0.0));
    }

    // Case 2: Tiny dead-end box where NO 8-step sequence fits inside the spatial union ->
    // all 256 candidates get finite soft costs, yet planner MUST reject and stop (lastPlanValid == false).
    MpcController c_dead;
    StaticMpcTestAccess::coldStartBudget(c_dead);
    StaticMpcTestAccess::horizonTurnLimit(c_dead, true, 45.0);
    StaticMpcTestAccess::unifiedCorridorPenalty(c_dead, true, 3.0, 0.02);
    StaticMpcTestAccess::temperature(c_dead, 0.8);
    StaticMpcTestAccess::sampling(c_dead, 64, 2, 0.35);
    StaticMpcTestAccess::seed(c_dead, 5);
    c_dead.setConvexCorridor({box(-0.3, 0.3, -0.3, 0.3)});
    const Eigen::Vector3d cmd = c_dead.plan(model, Eigen::Vector3d(5.0, 0.0, 0.0));
    EXPECT_FALSE(c_dead.lastPlanValid());
    EXPECT_EQ(cmd, Eigen::Vector3d::Zero());
    EXPECT_EQ(c_dead.getDebugMetrics().valid_trajectory_count, 128);
    EXPECT_EQ(c_dead.getDebugMetrics().corridor_feasible_trajectory_count, 0);
    EXPECT_DOUBLE_EQ(c_dead.getDebugMetrics().valid_sample_ratio, 0.0);
}

TEST(UnifiedCorridorPenalty, DisabledSwitchPreservesExactLegacyBehavior) {
    auto model1 = StaticMpcTestAccess::model();
    auto model2 = StaticMpcTestAccess::model();
    MpcController c_def, c_off;
    for (auto* c : {&c_def, &c_off}) {
        StaticMpcTestAccess::coldStartBudget(*c);
        StaticMpcTestAccess::horizonTurnLimit(*c, true, 45.0);
        StaticMpcTestAccess::seed(*c, 5);
        c->setConvexCorridor({box(-0.5, 6.0, -0.8, 0.8)});
    }
    StaticMpcTestAccess::unifiedCorridorPenalty(c_off, false, 3.0, 0.02);
    const auto cmd1 = c_def.plan(model1, Eigen::Vector3d(5.0, 0.0, 0.0));
    const auto cmd2 = c_off.plan(model2, Eigen::Vector3d(5.0, 0.0, 0.0));
    EXPECT_EQ(cmd1, cmd2);
    EXPECT_EQ(c_def.getDebugMetrics().executed_total_cost, c_off.getDebugMetrics().executed_total_cost);
    EXPECT_EQ(c_def.optimizationEvidence().feasible, c_def.optimizationEvidence().valid);
    EXPECT_DOUBLE_EQ(c_def.optimizationEvidence().iteration_feasible_weight_sums[0], 1.0);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "test_static_mpc", ros::init_options::AnonymousName |
              ros::init_options::NoSigintHandler | ros::init_options::NoRosout);
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
