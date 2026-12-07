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
    static void sampling(MpcController& c,int count,int iterations,double sigma=.15) {c.cfg_.num_samples=count;c.cfg_.mpc_iters=iterations;c.cfg_.sigma_api=sigma;}
    static void seed(MpcController& c,int value) {c.rng_.seed(value);c.normal_dist_.reset();}
    static const std::vector<double>& warm(MpcController& c) {return c.warm_start_;}
    static std::vector<double> weights(MpcController& c,const std::vector<double>& costs) {return c.computeWeights(costs);}
    static double rolloutCost(MpcController& c,const LFPC& base,const std::vector<double>& u,const Eigen::Vector3d& goal) {return c.rolloutSequence(base,u,goal,nullptr,0.).cost;}
    static bool inCorridorAt(const MpcController& c,const Eigen::Vector2d& position,double time) {return c.corridorFree(position,time);}
    static void selectedSteps(MpcController& c, const std::vector<Eigen::Vector3d>& poses, double duration) {
        c.timed_root_.setZero();
        c.timed_root_yaw_=0.;
        c.best_path_=poses;
        c.best_times_.clear();
        for(size_t i=0;i<poses.size();++i)c.best_times_.push_back((i+1)*duration);
        c.best_yaws_.assign(poses.size(),0.);
        c.first_step_samples_=1;
        c.last_plan_valid_=true;
    }
    static double timedCorridorPenalty(const MpcController& c,const Eigen::Vector2d& position,double time) {
        return c.timedCorridorPenalty(position,time);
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
        c.cfg_.horizon_steps=10;c.cfg_.num_samples=256;c.cfg_.mpc_iters=2;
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
    static void timedFootprintCheck(MpcController& c,bool value) {c.cfg_.timed_corridor_footprint_check=value;}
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
    EXPECT_TRUE(c.revalidateTimedPath(.5,false));EXPECT_TRUE(c.lastPlanValid());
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
                EXPECT_NEAR(.415,width,.01);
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

TEST(StaticMpcRuntime, ColdStartRightAngleTurnFindsFullFeasibleRollout)
{
    MpcController c;StaticMpcTestAccess::coldStartBudget(c);
    c.setCollision(StaticMpcTestAccess::wideMap());
    // Robot initially faces +X, but the long corridor runs along +Y. A zero
    // proposal is unsafe; default exploration must find a full turning sequence.
    c.setConvexCorridor({box(-.9,.9,-.5,6.)});
    auto model=StaticMpcTestAccess::model();
    const auto command=c.plan(model,Eigen::Vector3d(0,3,0));
    ASSERT_TRUE(c.lastPlanValid());EXPECT_GT(command.z(),0.);
    EXPECT_EQ(10,c.optimizationEvidence().selected_steps);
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
    EXPECT_DOUBLE_EQ(0.,command.z());EXPECT_DOUBLE_EQ(0.,c.getDebugMetrics().executed_total_cost);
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

static TimedPedestrianCollision::Obstacle movingBox(const Eigen::Vector2d& p,const Eigen::Vector2d& v) {
    const double r=.02;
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

    c.setConvexCorridor({narrow});c.plan(model,goal);
    EXPECT_FALSE(c.lastPlanValid());
    ConvexCorridor::TimeLayers windows;
    windows.layers={{0.,step_time,{}, {restricted}}, {step_time,2.*step_time,{}, {open}}};
    c.setTimedCorridor(windows);c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_EQ(baseline,c.getBestPath());
    EXPECT_TRUE(c.optimizationEvidence().reroll_valid);

    windows.layers.back().cells.front().feasible=false;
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

    ConvexCorridor::Result open,restricted;
    open.feasible=restricted.feasible=true;
    open.segments={wide};
    restricted.segments={box(-9,.5*(first_end+baseline.back().x()),-9,9)};
    ConvexCorridor::TimeLayers windows;
    windows.layers={{0.,step_time,{}, {open}}, {step_time,2.*step_time,{}, {restricted}}};
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_EQ(baseline,c.getBestPath());
    EXPECT_GT(c.getDebugMetrics().executed_total_cost,baseline_cost);

    // The same suffix is hard-rejected once it leaves the spatial union.
    windows.layers.front().cells={restricted};
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    EXPECT_FALSE(c.lastPlanValid());

    // The first step can use space certified in a different window.
    restricted.segments={box(-9,.5*first_end,-9,9)};
    windows.layers.front().cells={restricted};
    windows.layers.back().cells={open};
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_EQ(baseline,c.getBestPath());
    EXPECT_GT(c.getDebugMetrics().executed_total_cost,baseline_cost);

    windows.layers.front().cells.clear();
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_TRUE(c.revalidateTimedPath(0.));

    ASSERT_TRUE(c.setTimedPedestrians({movingBox({first_end+.25,0.},Eigen::Vector2d::Zero())},0.));
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
    EXPECT_FALSE(c.timedCollision().intersects(model->getCOMPos().head<2>(),0.));
    EXPECT_FALSE(c.revalidateTimedPath(0.));
    EXPECT_TRUE(c.collisionWitness().valid);
}

TEST(TimedMpcRuntime, PenalizesDistanceToAssignedLayerAndDiscountsFutureTime) {
    MpcController c;
    ConvexCorridor::Result wide,small;
    wide.feasible=small.feasible=true;
    wide.segments={box(-9,9,-9,9)};
    small.segments={box(-1,1,-1,1)};
    ConvexCorridor::TimeLayers windows;
    windows.layers={{0.,.5,{}, {wide}}, {.5,1.5,{}, {small}}, {1.5,2.5,{}, {}}};
    c.setTimedCorridor(windows);
    EXPECT_DOUBLE_EQ(0.,StaticMpcTestAccess::timedCorridorPenalty(c,{0.,0.},1.));
    EXPECT_NEAR(.25/1.75,StaticMpcTestAccess::timedCorridorPenalty(c,{1.3,1.4},.75),1e-12);
    EXPECT_NEAR(.25/2.25,StaticMpcTestAccess::timedCorridorPenalty(c,{1.3,1.4},1.25),1e-12);
    EXPECT_DOUBLE_EQ(1./3.,StaticMpcTestAccess::timedCorridorPenalty(c,{0.,0.},2.));
    EXPECT_TRUE(std::isinf(StaticMpcTestAccess::timedCorridorPenalty(c,{10.,0.},1.)));
}

TEST(TimedMpcRuntime, SharedWindowBoundaryUsesBothUnions) {
    MpcController c;
    const auto left=box(-2.,0.,-1.,1.),right=box(-.25,2.,-1.,1.);
    ConvexCorridor::Result early, late;
    early.feasible=late.feasible=true;
    early.segments={left};late.segments={right};
    ConvexCorridor::TimeLayers windows;
    windows.layers={{0.,.56,{}, {early}}, {.56,1.12,{}, {late}}};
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
    ConvexCorridor::Result early,late;
    early.feasible=late.feasible=true;
    early.segments={box(-1.,4.,-1.,.25)};
    late.segments={box(-1.,4.,-.25,1.),box(-1.,4.,1.25,2.)};
    ConvexCorridor::TimeLayers windows;
    windows.reference={{0.,0.},{3.,0.}};
    windows.layers={{0.,1.,{}, {early}}, {1.,2.,{}, {late}}};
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

TEST(TimedMpcRuntime, GoalSectionImbalanceIsSymmetricQuarticAndIndependentOfWidth) {
    MpcController c;
    ConvexCorridor::Result region;
    region.feasible=true;
    region.segments={box(-1.,4.,-1.,1.)};
    ConvexCorridor::TimeLayers windows;
    windows.reference={{0.,0.},{3.,0.}};
    windows.layers={{0.,2.,{}, {region}}};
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

    windows.layers.front().cells.front().segments={box(-1.,4.,-2.,2.)};
    c.setTimedGoalSection(windows,3.,{5.,0.},.1);
    EXPECT_NEAR(.0256,crossing_cost(.8).imbalance,1e-12);
}

TEST(TimedMpcRuntime, TerminalRolloutPaysForCrossedGoalSection) {
    auto model=StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::horizon(c,4);
    StaticMpcTestAccess::sampling(c,1,1,0.);
    ConvexCorridor::Result cell;
    cell.feasible=true;
    cell.segments={box(-2.,6.,-1.,3.)};
    ConvexCorridor::TimeLayers windows;
    windows.reference={{0.,0.},{5.,0.}};
    windows.layers={{0.,4*model->stepDuration(),{}, {cell}}};
    c.setConvexCorridor(cell.segments);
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

TEST(TimedMpcRuntime, FullFootprintCrossesInternalSeamButCannotLeaveWindow) {
    auto model=StaticMpcTestAccess::model();
    MpcController c;
    StaticMpcTestAccess::configure(c);
    StaticMpcTestAccess::footprint(c,true);
    StaticMpcTestAccess::timedFootprintCheck(c,true);
    StaticMpcTestAccess::straightSampling(c);
    const Eigen::Vector3d goal(2.,0.,0.);
    const auto left=box(-1.,.45), right=box(.35,1.5), narrow=box(-1.,.85);
    c.setConvexCorridor({left,right});
    ConvexCorridor::Result cell;
    cell.feasible=true;
    cell.segments={left,right};
    ConvexCorridor::TimeLayers windows;
    windows.layers={{0.,model->stepDuration(),{}, {cell}}};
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

    windows.layers.front().cells.front().segments={narrow};
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    EXPECT_FALSE(c.lastPlanValid());
    EXPECT_TRUE(c.getBestPath().empty());
    const auto& evidence=c.optimizationEvidence();
    EXPECT_GT(evidence.evaluated,0u);
    EXPECT_EQ(evidence.evaluated,evidence.valid);
    EXPECT_GT(evidence.weighted_checks,0);
    EXPECT_EQ(evidence.weighted_checks,evidence.weighted_rejects);
    EXPECT_FALSE(evidence.reroll_valid);
    EXPECT_GT(c.getDebugMetrics().convex_corridor_reject_count,0);

    StaticMpcTestAccess::timedFootprintCheck(c,false);
    c.setTimedCorridor(windows);
    c.plan(model,goal);
    ASSERT_TRUE(c.lastPlanValid());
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

TEST(TimedMpcRuntime, CorridorYieldKeepsTheLastReachableWaitingPose) {
    MpcController c;
    StaticMpcTestAccess::footprint(c,true);
    StaticMpcTestAccess::selectedSteps(c,{{.5,0.,0.},{1.,0.,0.},{1.5,0.,0.}},.28);
    const auto cell=[](double xmax) {
        ConvexCorridor::Result region;
        region.feasible=true;
        region.segments={box(-1.,xmax,-1.,1.)};
        return region;
    };
    ConvexCorridor::TimeLayers windows;
    windows.layers={{0.,.56,{}, {cell(4.)}}, {.56,1.12,{}, {cell(1.)}}, {1.12,1.68,{}, {cell(4.)}}};
    c.setTimedCorridor(windows);
    EXPECT_DOUBLE_EQ(1.12,c.timedCorridorYieldDuration(0.));

    windows.layers[1].cells={cell(1.55)};
    c.setTimedCorridor(windows);
    EXPECT_DOUBLE_EQ(0.,c.timedCorridorYieldDuration(0.)); // The first endpoint can wait.

    ASSERT_TRUE(c.setTimedPedestrians({movingBox({5.,5.},{.5,0.})},0.));
    windows.layers[1].cells={cell(1.38)};
    c.setTimedCorridor(windows);
    EXPECT_DOUBLE_EQ(1.12,c.timedCorridorYieldDuration(0.)); // The endpoint lost its reserve.

    windows.layers[1].cells={cell(4.)};
    c.setTimedCorridor(windows);
    EXPECT_DOUBLE_EQ(0.,c.timedCorridorYieldDuration(0.)); // There is room to pass.

    windows.layers[1].cells={cell(.6)};
    c.setTimedCorridor(windows);
    EXPECT_DOUBLE_EQ(0.,c.timedCorridorYieldDuration(0.)); // The root cannot wait here either.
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

int main(int argc, char **argv)
{
    ros::init(argc, argv, "test_static_mpc", ros::init_options::AnonymousName |
              ros::init_options::NoSigintHandler | ros::init_options::NoRosout);
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
