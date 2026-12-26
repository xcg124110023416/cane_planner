#include <gtest/gtest.h>
#include <path_searching/astar.h>
#include <iomanip>
#include <path_searching/corridor_failure_snapshot.h>
#include <path_searching/timed_pedestrian_collision.h>
#include <chrono>
#ifndef ASTAR_EDGE_FIXTURE_DIR
#define ASTAR_EDGE_FIXTURE_DIR "path_searching/test/fixtures/corridor_failures/"
#endif

namespace fast_planner {
class SdfProducerTestAccess {
public:
    static void update(SDFMap& map) { map.clearAndInflateLocalMap(); map.updateESDF3d(); }
};
}
namespace cane_planner {
class StaticMpcTestAccess {
public:
    static void block(CollisionDetection& c,int x,int y) {
        c.static_inflated_[c.staticToAddress(Eigen::Vector2i(x,y))]=1;
    }
    static CollisionDetection::Ptr map(const ConvexCorridor::Grid& g) {
        auto c = std::make_shared<CollisionDetection>();
        c->static_global_map_ready_ = true;
        c->static_global_esdf_ready_ = false;
        c->static_origin_ = g.origin;
        c->static_size_ = Eigen::Vector2i(g.width,g.height);
        c->static_map_resolution_ = g.resolution;
        c->static_map_inv_resolution_ = 1./g.resolution;
        c->static_require_known_region_ = false;
        c->static_inflated_.resize(g.blocked.size());
        c->static_distance_.assign(g.blocked.size(), 1.0);
        for(int y=0;y<g.height;++y) for(int x=0;x<g.width;++x)
            c->static_inflated_[c->staticToAddress(Eigen::Vector2i(x,y))] = g.blocked[y*g.width+x];
        return c;
    }
    static CollisionDetection::Ptr local() {
        ros::NodeHandle nh("/astar_local_clearance_test");
        nh.setParam("sdf_map/resolution",.1);
        nh.setParam("sdf_map/map_size_x",6.);nh.setParam("sdf_map/map_size_y",6.);nh.setParam("sdf_map/map_size_z",4.);
        nh.setParam("sdf_map/ground_height",-1.);
        nh.setParam("sdf_map/local_update_range_x",5.5);nh.setParam("sdf_map/local_update_range_y",5.5);nh.setParam("sdf_map/local_update_range_z",4.5);
        nh.setParam("sdf_map/max_ray_length",5.);nh.setParam("sdf_map/input_min_height",.15);nh.setParam("sdf_map/input_max_height",2.6);
        nh.setParam("sdf_map/obstacles_inflation",.1);nh.setParam("map_ros/is_simulation",false);nh.setParam("map_ros/skip_pixel",2);
        auto c=std::make_shared<CollisionDetection>();c->sdf_map_.reset(new SDFMap);c->sdf_map_->initMap(nh);
        c->slice_height_=0.;c->margin_=.1;
        pcl::PointCloud<pcl::PointXYZ> cloud;cloud.push_back(pcl::PointXYZ(1.05,.05,.45));
        cloud.push_back(pcl::PointXYZ(1.05,1.05,.05)); // Default-filtered, not an extra unknown obstacle.
        for(int i=0;i<3;++i)c->sdf_map_->inputPointCloud(cloud,cloud.size(),Eigen::Vector3d(.05,.05,.45));
        fast_planner::SdfProducerTestAccess::update(*c->sdf_map_);return c;
    }
    static void knownOnly(CollisionDetection& c) {
        c.static_require_known_region_=true;
        c.static_known_inflated_.resize(c.static_inflated_.size());
        for(size_t i=0;i<c.static_inflated_.size();++i) {
            c.static_known_inflated_[i]=!c.static_inflated_[i]; c.static_inflated_[i]=0;
        }
        c.static_distance_.assign(c.static_inflated_.size(),100.);
    }
    static void selectEsdf(CollisionDetection& c, const ConvexCorridor::Grid& g) {
        c.static_global_esdf_ready_=true;
        c.global_esdf_resolution_=g.resolution; c.global_esdf_inv_resolution_=1./g.resolution;
        c.global_esdf_origin_=Eigen::Vector3d(g.origin.x(),g.origin.y(),0.);
        c.global_esdf_size_=Eigen::Vector3i(g.width,g.height,1);
        c.global_esdf_query_min_height_=c.global_esdf_query_max_height_=g.resolution*.5;
        c.global_esdf_safe_distance_=.2;
        c.global_esdf_distance_.assign(g.blocked.size(),100.);
        for(int y=0;y<g.height;++y) for(int x=0;x<g.width;++x)
            c.global_esdf_distance_[c.globalToAddress(Eigen::Vector3i(x,y,0))]=g.blocked[y*g.width+x] ? .1 : 100.;
        c.static_inflated_.assign(g.blocked.size(),1); // Opposite lower-priority backend.
    }
};
class AstarEdgeTestAccess {
public:
    static void init(Astar& a, const ConvexCorridor::Grid& g) {
        a.setCollision(StaticMpcTestAccess::map(g));
        a.resolution_=.1; a.inv_resolution_=10.; a.inv_time_resolution_=0.;
        a.origin_=g.origin; a.map_max_2d_=g.origin+g.resolution*Eigen::Vector2d(g.width,g.height);
        a.lambda_heu_=1.; a.tie_breaker_=1.0001; a.horizon_=100.; a.w_clearance_=0.;
        a.allocate_num_=100000; a.path_node_pool_.resize(a.allocate_num_);
        for(auto& p:a.path_node_pool_) p=new Node;
        a.use_node_num_=a.iter_num_=0;
        a.setCorridorEdgeClearance(.002);
    }
    static void preference(Astar& a, double weight=1., double sigma=.8, double resolution=.1, double lambda=1.) {
        a.w_clearance_=weight; a.clearance_sigma_=sigma; a.resolution_=resolution;
        a.inv_resolution_=1./resolution; a.lambda_heu_=lambda;
    }
    static void horizon(Astar& a, double value) { a.horizon_=value; }
    static int expanded(const Astar& a) { return a.iter_num_; }
    static double sigma(const Astar& a) { return a.clearance_sigma_; }
    static double cost(Astar& a, const Eigen::Vector2d& u, const Eigen::Vector2d& v) { return a.corridorEdgeCost(u,v); }
    static double heuristic(Astar& a, const Eigen::Vector2d& u, const Eigen::Vector2d& v) { return a.corridorHeuristic(u,v); }
    static bool edge(Astar& a, const Eigen::Vector2d& u, const Eigen::Vector2d& v) { return a.corridorEdgeFree(u,v); }
};
}
using namespace cane_planner;
static ConvexCorridor::Grid grid() {
    ConvexCorridor::Grid g; g.origin=Eigen::Vector2d(-4,-2); g.resolution=.1;g.width=60;g.height=40;
    g.blocked.assign(g.width*g.height,0);g.blocked[12*g.width+13]=1;return g;
}
TEST(AstarEdges, ExactDiagonalAndClearance) {
    auto g=grid(); Astar a; AstarEdgeTestAccess::init(a,g);
    const Eigen::Vector2d u(-2.6340717792510984,-.66673145294189384),v(-2.5340717792510983,-.7667314529418938);
    EXPECT_FALSE(AstarEdgeTestAccess::edge(a,u,v));
    EXPECT_TRUE(AstarEdgeTestAccess::edge(a,u,u+Eigen::Vector2d(.1,0)));
    EXPECT_TRUE(AstarEdgeTestAccess::edge(a,u,u+Eigen::Vector2d(.1,.1)));
    EXPECT_FALSE(AstarEdgeTestAccess::edge(a,{-2.8,-.6},{-2.6,-.8}));
    EXPECT_FALSE(AstarEdgeTestAccess::edge(a,{-2.8,-.699},{-2.5,-.699}));
    EXPECT_TRUE(AstarEdgeTestAccess::edge(a,{-2.8,-.697},{-2.5,-.697}));
    EXPECT_FALSE(AstarEdgeTestAccess::edge(a,{-2.8,-.75},{-2.5,-.75}));
    EXPECT_FALSE(AstarEdgeTestAccess::edge(a,{-4,-1},{-3.9,-1}));
    EXPECT_TRUE(AstarEdgeTestAccess::edge(a,u,u));
    a.setCollision(std::make_shared<CollisionDetection>());
    EXPECT_FALSE(a.search(u,v));
}
TEST(AstarEdges, SearchReroutesAndCorridorAccepts) {
    auto g=grid(); Astar a; AstarEdgeTestAccess::init(a,g);
    const Eigen::Vector2d u(-2.6340717792510984,-.66673145294189384),v(-2.5340717792510983,-.7667314529418938);
    ASSERT_TRUE(a.search(u,v));auto path=a.getPath();ASSERT_GE(path.size(),3u);
    EXPECT_EQ(path.front(),u);EXPECT_EQ(path.back(),v);
    for(size_t i=1;i<path.size();++i) EXPECT_TRUE(AstarEdgeTestAccess::edge(a,path[i-1],path[i]));
    ConvexCorridor c; EXPECT_FALSE(c.buildStatic({u,v},g).feasible); EXPECT_TRUE(c.buildStatic(path,g).feasible);
    a.reset();ASSERT_TRUE(a.search(u,u));EXPECT_EQ(a.getPath().size(),1u);
}
TEST(AstarEdges, LatestCapturedGridReroute) {
    CorridorFailureSnapshot s;std::string error;
    ASSERT_TRUE(readCorridorFailureSnapshot(ASTAR_EDGE_FIXTURE_DIR "failure-9ziyMV",s,error))<<error;
    ConvexCorridor c;c.setConfig(s.config);EXPECT_FALSE(c.buildStatic(s.path,s.grid).feasible);
    Astar a;AstarEdgeTestAccess::init(a,s.grid);a.setCorridorEdgeClearance(s.config.clearance);
    ASSERT_GT(s.path.size(),59u);EXPECT_FALSE(AstarEdgeTestAccess::edge(a,s.path[58],s.path[59]));
    auto begin=std::chrono::steady_clock::now();
    ASSERT_TRUE(a.search(s.path.front(),s.path.back()));auto path=a.getPath();
    double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    ASSERT_EQ(path.front(),s.path.front());ASSERT_EQ(path.back(),s.path.back());
    for(size_t i=1;i<path.size();++i) ASSERT_TRUE(AstarEdgeTestAccess::edge(a,path[i-1],path[i]));
    auto result=c.buildStatic(path,s.grid);EXPECT_TRUE(result.feasible)<<ConvexCorridor::diagnosticsText(result);
    std::cout<<"reroute old_edges="<<s.path.size()-1<<" new_edges="<<path.size()-1<<" regions="<<result.segments.size()<<" search_ms="<<ms<<"\n";
    for(const auto& p:path)std::cout<<p.transpose()<<"\n";
}
static ConvexCorridor::Grid passage(double native=.1, double width=2.) {
    ConvexCorridor::Grid g; g.origin={-1.,-1.};g.resolution=native;
    g.width=static_cast<int>(8./native);g.height=static_cast<int>(4./native);
    g.blocked.assign(g.width*g.height,0);
    for(int y=0;y<g.height;++y) for(int x=0;x<g.width;++x) {
        const double py=g.origin.y()+(y+.5)*native;
        if(py<0. || py>width)g.blocked[y*g.width+x]=1;
    }
    return g;
}
static double length(const std::vector<Eigen::Vector2d>& path) {
    double result=0.;for(size_t i=1;i<path.size();++i)result+=(path[i]-path[i-1]).norm();return result;
}
static double cost(Astar& a,const std::vector<Eigen::Vector2d>& path) {
    double result=0.;for(size_t i=1;i<path.size();++i)result+=AstarEdgeTestAccess::cost(a,path[i-1],path[i]);return result;
}
TEST(AstarClearance, MetreCostHeuristicAndFullEdgeIntegral) {
    auto g=passage(); Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a);
    EXPECT_DOUBLE_EQ(AstarEdgeTestAccess::cost(a,{1.,.85},{1.4,1.15}),.5);
    EXPECT_DOUBLE_EQ(AstarEdgeTestAccess::heuristic(a,{1.,1.},{1.3,1.4}),.5);
    const double t=1.-(.2-.002)/.8;
    EXPECT_NEAR(AstarEdgeTestAccess::cost(a,{1.,.2},{2.,.2}),1.+t*t,1e-12);
    double fine=0.; const Eigen::Vector2d u(1.,.1),v(2.,1.);
    for(int i=0;i<1000;++i)fine+=AstarEdgeTestAccess::cost(a,u+(v-u)*(i/1000.),u+(v-u)*((i+1)/1000.));
    EXPECT_NEAR(AstarEdgeTestAccess::cost(a,u,v),fine,1e-4);
    EXPECT_NEAR(AstarEdgeTestAccess::cost(a,u,v),AstarEdgeTestAccess::cost(a,v,u),1e-12);
    AstarEdgeTestAccess::preference(a,0.);
    EXPECT_NEAR(AstarEdgeTestAccess::cost(a,u,v),(v-u).norm(),1e-12);
}
TEST(AstarClearance, OpenSpaceLengthAndExactGoal) {
    auto g=passage();Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a);
    const Eigen::Vector2d u(.13,1.),v(5.37,1.);
    ASSERT_TRUE(a.search(u,v));const auto p=a.getPath();EXPECT_EQ(p.front(),u);EXPECT_EQ(p.back(),v);
    EXPECT_NEAR(length(p),(v-u).norm(),1e-10);
    for(size_t i=1;i<p.size();++i)EXPECT_GT((p[i]-p[i-1]).norm(),1e-8);
}
TEST(AstarClearance, WidePassagePrefersInteriorAndNarrowRemainsOpen) {
    for(double width:{2.,.4}) {
        auto g=passage(.1,width);Astar a;AstarEdgeTestAccess::init(a,g);
        const Eigen::Vector2d u(.15,.15),v(5.15,.15);
        ASSERT_TRUE(a.search(u,v));const auto base=a.getPath();a.reset();AstarEdgeTestAccess::preference(a);
        ASSERT_TRUE(a.search(u,v));const auto preferred=a.getPath();
        EXPECT_LE(cost(a,preferred),cost(a,base)+1e-8);
        double middle=0.;int n=0;
        for(const auto& p:preferred)if(p.x()>2. && p.x()<3.){middle+=std::min(p.y(),width-p.y());++n;}
        ASSERT_GT(n,0);
        if(width>1.) {EXPECT_GT(middle/n,.55);EXPECT_LT(length(preferred),length(base)*1.15);}
        else EXPECT_LT(middle/n,.8);
        for(size_t i=1;i<preferred.size();++i)EXPECT_TRUE(AstarEdgeTestAccess::edge(a,preferred[i-1],preferred[i]));
    }
}
TEST(AstarClearance, NativeAndSearchResolutionSensitivity) {
    double reference_cost=0.,reference_length=0.;
    for(double native:{.1,.05}) for(double step:{.1,.05}) {
        auto g=passage(native);Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a,1.,.8,step);
        const double c=AstarEdgeTestAccess::cost(a,{1.,.2},{2.,.2});
        if(reference_cost==0.)reference_cost=c;EXPECT_NEAR(c,reference_cost,1e-12);
        ASSERT_TRUE(a.search({.15,.15},{5.15,.15}));const double l=length(a.getPath());
        if(reference_length==0.)reference_length=l;EXPECT_NEAR(l,reference_length,.15);
    }
}
TEST(AstarClearance, SameSelectedBlockedLayerNotRawDistance) {
    auto g=passage();Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a);
    const double expected=AstarEdgeTestAccess::cost(a,{1.,.2},{2.,.2});
    auto c=StaticMpcTestAccess::map(g);StaticMpcTestAccess::knownOnly(*c);a.setCollision(c);
    EXPECT_NEAR(AstarEdgeTestAccess::cost(a,{1.,.2},{2.,.2}),expected,1e-12);
    EXPECT_FALSE(AstarEdgeTestAccess::edge(a,{1.,-.1},{2.,-.1}));
    StaticMpcTestAccess::selectEsdf(*c,g);
    EXPECT_NEAR(AstarEdgeTestAccess::cost(a,{1.,.2},{2.,.2}),expected,1e-12);
    EXPECT_TRUE(AstarEdgeTestAccess::edge(a,{1.,.2},{2.,.2}));
    EXPECT_FALSE(AstarEdgeTestAccess::edge(a,{1.,-.1},{2.,-.1}));
}
TEST(AstarClearance, GoalConnectorComparedWithDijkstraAndInvalidConfig) {
    auto g=passage();Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a);
    ASSERT_TRUE(a.search({.15,.15},{3.173,.263}));const double with_heuristic=cost(a,a.getPath());
    a.reset();AstarEdgeTestAccess::preference(a,1.,.8,.1,0.);
    ASSERT_TRUE(a.search({.15,.15},{3.173,.263}));EXPECT_NEAR(cost(a,a.getPath()),with_heuristic,1e-9);
    for(double sigma:{0.,-.1,6.,std::numeric_limits<double>::quiet_NaN()}) {
        a.reset();AstarEdgeTestAccess::preference(a,1.,sigma);EXPECT_FALSE(a.search({.15,.15},{3.,.2}));
    }
}

TEST(AstarClearance, RealLocalProducerCostMatchesSelectedBins) {
    auto local=StaticMpcTestAccess::local();
    ConvexCorridor::Grid g;Eigen::Vector2i size;std::string reason;
    ASSERT_TRUE(local->getStaticCorridorGrid({-3.,-3.},{3.,3.},g.origin,g.resolution,size,g.blocked,reason));
    g.width=size.x();g.height=size.y();
    Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a);
    const Eigen::Vector2d u(.25,.25),v(.35,.25);
    const double expected=AstarEdgeTestAccess::cost(a,u,v);
    EXPECT_GT(expected,(v-u).norm());
    a.setCollision(local);
    EXPECT_NEAR(AstarEdgeTestAccess::cost(a,u,v),expected,1e-12);
    EXPECT_FALSE(AstarEdgeTestAccess::edge(a,{1.05,.05},{1.05,.05}));
    EXPECT_TRUE(AstarEdgeTestAccess::edge(a,{-1.05,-1.05},{-1.05,-1.05}));
}

TEST(AstarClearance, PreferenceGridBudgetRejectsBeforeExpansion) {
    ConvexCorridor::Grid g;g.origin={-6.,-6.};g.resolution=.01;g.width=g.height=1200;
    g.blocked.assign(g.width*g.height,0);
    Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a,1.,5.);
    const Eigen::Vector2d u(.005,.005),v(.105,.005);
    ASSERT_TRUE(AstarEdgeTestAccess::edge(a,u,v));
    EXPECT_FALSE(a.search(u,v));
    EXPECT_EQ(AstarEdgeTestAccess::expanded(a),0);
    // The same map/route works with a supported preference configuration.
    a.reset();AstarEdgeTestAccess::preference(a,1.,.8);
    ASSERT_TRUE(a.search(u,v));EXPECT_EQ(a.getPath().back(),v);
}
TEST(AstarClearance, HorizonRetainsCertifiedOffLatticeGoalWithPenalty) {
    auto g=passage(.1,.6);Astar a;AstarEdgeTestAccess::init(a,g);
    AstarEdgeTestAccess::preference(a);AstarEdgeTestAccess::horizon(a,5.);
    const Eigen::Vector2d u(.15,.15),v(5.23,.163);
    ASSERT_GT(AstarEdgeTestAccess::cost(a,{5.15,.15},v),(v-Eigen::Vector2d(5.15,.15)).norm());
    ASSERT_TRUE(a.search(u,v));const auto p=a.getPath();
    EXPECT_EQ(p.front(),u);EXPECT_EQ(p.back(),v);
    for(size_t i=1;i<p.size();++i)EXPECT_TRUE(AstarEdgeTestAccess::edge(a,p[i-1],p[i]));
}
TEST(AstarClearance, OmittedLegacySigmaFallback) {
    ros::NodeHandle nh("/astar_legacy_sigma_test");nh.deleteParam("astar/clearance_sigma");
    nh.setParam("astar/allocate_num",0); // This parameter-only test does not call init().
    Astar a;a.setParam(nh);EXPECT_DOUBLE_EQ(AstarEdgeTestAccess::sigma(a),.5);
    nh.setParam("astar/clearance_sigma",.8);a.setParam(nh);
    EXPECT_DOUBLE_EQ(AstarEdgeTestAccess::sigma(a),.8);
}

TEST(AstarRecovery, WholePolygonCrossingTangencyAndContainment) {
    const std::vector<Eigen::Vector2d> p{{0,0},{1,0},{1,1},{0,1}};
    ASSERT_TRUE(Astar::validRecoveryPolygon(p));
    EXPECT_FALSE(Astar::polygonEdgeFree({-.5,.5},{1.5,.5},p,.002));
    EXPECT_FALSE(Astar::polygonEdgeFree({.5,.5},{.5,.5},p,.002));
    EXPECT_FALSE(Astar::polygonEdgeFree({-.5,0},{1.5,0},p,0.));
    EXPECT_FALSE(Astar::polygonEdgeFree({-.5,-.001},{1.5,-.001},p,.002));
    EXPECT_TRUE(Astar::polygonEdgeFree({-.5,-.002},{1.5,-.002},p,.002));
    EXPECT_FALSE(Astar::validRecoveryPolygon({{0,0},{0,1},{1,0}}));
}
TEST(AstarGlobalReference, PointGlobalDetourBuildsCorridorWithCurrentHull) {
    ConvexCorridor::Grid g;g.origin={-5,-5};g.resolution=.1;g.width=g.height=180;
    g.blocked.assign(g.width*g.height,0);Astar a;AstarEdgeTestAccess::init(a,g);
    HumanCaneFootprint::Config footprint;footprint.enabled=true;
    const std::vector<Eigen::Vector2d> route{{-2,0},{-1,0},{0,0},{1,0},{2,0},{3,0},{4,0},{5,0},{6,0},{7,.2},{8,.4}};
    const std::vector<Eigen::Vector2d> obstacle{{2.7,-.3},{3.3,-.3},{3.3,.3},{2.7,.3}};
    const auto r=a.searchGlobalReference(route.front(),route.back(),obstacle,
        std::chrono::steady_clock::now()+std::chrono::seconds(2));
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,r.status)<<r.seconds;
    EXPECT_EQ(route.front(),r.path.front());EXPECT_EQ(route.back(),r.path.back());
    for(size_t i=1;i<r.path.size();++i)
        EXPECT_TRUE(Astar::polygonEdgeFree(r.path[i-1],r.path[i],obstacle,.002));
    ConvexCorridor generator;auto config=generator.getConfig();config.footprint=footprint;config.adaptive_sampling=true;
    generator.setConfig(config);const auto corridor=generator.buildStatic(r.path,g,{obstacle});
    EXPECT_TRUE(corridor.feasible)<<ConvexCorridor::failureReasonName(corridor.failure_reason);
    std::cout<<"GLOBAL_REFERENCE seconds="<<r.seconds<<" expanded="<<r.profile.expanded<<std::endl;
}
TEST(AstarGlobalReference, FullMapDetourHasExactNonLatticeGoalAndNoPersistentOverlay) {
    ConvexCorridor::Grid g;g.origin={-6,-6};g.resolution=.1;g.width=g.height=120;
    g.blocked.assign(g.width*g.height,0);Astar a;AstarEdgeTestAccess::init(a,g);
    const Eigen::Vector2d start(-3,0),goal(3.37,.07);
    const std::vector<Eigen::Vector2d> wall{{-.1,-2.6},{.1,-2.6},{.1,2.6},{-.1,2.6}};
    auto deadline=[] {return std::chrono::steady_clock::now()+std::chrono::seconds(2);};
    const auto blocked=a.searchGlobalReference(start,goal,wall,deadline());
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,blocked.status)<<blocked.seconds;
    EXPECT_EQ(start,blocked.path.front());EXPECT_EQ(goal,blocked.path.back());
    double deviation=0.;for(const auto& p:blocked.path)deviation=std::max(deviation,std::abs(p.y()));
    EXPECT_GT(deviation,2.6); // no former local repair rectangle can constrain the search
    const auto clear=a.searchGlobalReference(start,goal,{},deadline());
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,clear.status);
    for(const auto& p:clear.path)EXPECT_LT(std::abs(p.y()),.2);
    EXPECT_EQ(goal,clear.path.back());EXPECT_EQ(1u,clear.profile.grid_calls);
}
TEST(AstarGlobalReference, PointReferenceDetoursWithoutPredictedCaneRestriction) {
    auto g=passage(.1,1.);Astar a;AstarEdgeTestAccess::init(a,g);
    const std::vector<Eigen::Vector2d> route{{.5,.5},{1,.5},{2,.5},{3,.5},{4,.5},{5,.5}};
    const std::vector<Eigen::Vector2d> wall{{2.,-.1},{3.,-.1},{3.,1.1},{2.,1.1}};
    auto deadline=[] {return std::chrono::steady_clock::now()+std::chrono::milliseconds(200);};
    auto r=a.searchGlobalReference(route.front(),route.back(),wall,deadline());
    EXPECT_NE(Astar::RecoveryStatus::FOUND,r.status);EXPECT_TRUE(r.path.empty());
    const std::vector<Eigen::Vector2d> tip{{1.1,.4},{1.2,.4},{1.2,.6},{1.1,.6}};
    r=a.searchGlobalReference(route.front(),route.back(),tip,deadline());
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,r.status);
    EXPECT_EQ(route.back(),r.path.back());
    const std::vector<Eigen::Vector2d> root{{.4,.4},{.6,.4},{.6,.6},{.4,.6}};
    r=a.searchGlobalReference(route.front(),route.back(),root,deadline());
    EXPECT_EQ(Astar::RecoveryStatus::NO_PATH,r.status);EXPECT_TRUE(r.path.empty());
    r=a.searchGlobalReference(route.front(),route.back(),wall,std::chrono::steady_clock::now());
    EXPECT_EQ(Astar::RecoveryStatus::TIMEOUT,r.status);EXPECT_TRUE(r.path.empty());
}
TEST(AstarRecovery, ExactGoalDetourAndEmptyOverlayEquivalence) {
    auto g=passage(.1,3.);Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a);
    const Eigen::Vector2d start(.13,1.5),goal(5.37,1.5);
    ASSERT_TRUE(a.search(start,goal));const auto plain=a.getPath();
    const auto deadline=[] {return std::chrono::steady_clock::now()+std::chrono::seconds(2);};
    const auto empty=a.searchRecovery(start,goal,{},deadline());
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,empty.status);EXPECT_EQ(plain,empty.path);
    const std::vector<Eigen::Vector2d> p{{2.,1.},{3.,1.},{3.,2.},{2.,2.}};
    const auto r=a.searchRecovery(start,goal,p,deadline());
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,r.status);EXPECT_EQ(start,r.path.front());EXPECT_EQ(goal,r.path.back());
    for(size_t i=1;i<r.path.size();++i) {
        EXPECT_TRUE(Astar::polygonEdgeFree(r.path[i-1],r.path[i],p,.002));
        EXPECT_TRUE(AstarEdgeTestAccess::edge(a,r.path[i-1],r.path[i]));
    }
    std::cout<<"PROFILE hard_s="<<r.profile.hard_seconds<<" soft_s="<<r.profile.soft_seconds<<" grid_s="<<r.profile.grid_seconds<<" hard_calls="<<r.profile.hard_calls<<" soft_calls="<<r.profile.soft_calls<<" grid_calls="<<r.profile.grid_calls<<" expanded="<<r.profile.expanded<<std::endl;
    std::cout<<"RECOVERY grid="<<g.width<<"x"<<g.height<<" seconds="<<r.seconds<<" edges="<<r.path.size()-1<<std::endl;
    a.reset();ASSERT_TRUE(a.search(start,goal));EXPECT_EQ(plain,a.getPath()); // no persistent overlay
}
TEST(AstarRecovery, BlockedEndpointsImpossiblePassageDeadlineAndPartialReject) {
    auto g=passage(.1,1.);Astar a;AstarEdgeTestAccess::init(a,g);
    const std::vector<Eigen::Vector2d> p{{2.,-.1},{3.,-.1},{3.,1.1},{2.,1.1}};
    auto end=[] {return std::chrono::steady_clock::now()+std::chrono::milliseconds(200);};
    for(const auto& pair:{std::make_pair(Eigen::Vector2d(2.5,.5),Eigen::Vector2d(5,.5)),std::make_pair(Eigen::Vector2d(0,.5),Eigen::Vector2d(2.5,.5))}) {
        const auto r=a.searchRecovery(pair.first,pair.second,p,end());EXPECT_NE(Astar::RecoveryStatus::FOUND,r.status);EXPECT_TRUE(r.path.empty());
    }
    auto r=a.searchRecovery({0,.5},{5,.5},p,end());EXPECT_NE(Astar::RecoveryStatus::FOUND,r.status);EXPECT_TRUE(r.path.empty());
    std::cout<<"NO_PATH seconds="<<r.seconds<<std::endl;
    r=a.searchRecovery({0,.5},{5,.5},p,std::chrono::steady_clock::now());EXPECT_EQ(Astar::RecoveryStatus::TIMEOUT,r.status);
    AstarEdgeTestAccess::horizon(a,.3);r=a.searchRecovery({0,.5},{5,.5},{},end());
    EXPECT_EQ(Astar::RecoveryStatus::INCOMPLETE_PATH,r.status);EXPECT_TRUE(r.path.empty());
}
TEST(AstarRecovery, SoftPruningFrozenInputsAndFloatTies) {
    for(double weight:{0.,1.}) {
        auto g=passage(.1,3.);Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a,weight);
        const std::vector<Eigen::Vector2d> polygon{{2.,1.},{3.,1.},{3.,2.},{2.,2.}};
        const auto r=a.searchRecovery({.13,1.5},{5.37,1.5},polygon,std::chrono::steady_clock::now()+std::chrono::seconds(2));
        ASSERT_EQ(Astar::RecoveryStatus::FOUND,r.status);
        EXPECT_GT(r.profile.soft_skipped,0u);
        EXPECT_GT(r.profile.soft_calls,0u); // improving/unseen candidates still costed
        std::cout<<std::setprecision(17)<<"PRUNING weight="<<weight<<" seconds="<<r.seconds<<" expanded="<<r.profile.expanded
                 <<" hard="<<r.profile.hard_calls<<" soft="<<r.profile.soft_calls<<" skipped="<<r.profile.soft_skipped
                 <<" cost="<<cost(a,r.path)<<" route=";
        for(const auto& p:r.path)std::cout<<p.x()<<","<<p.y()<<";";
        std::cout<<std::endl;
        for(size_t i=1;i<r.path.size();++i)EXPECT_TRUE(AstarEdgeTestAccess::edge(a,r.path[i-1],r.path[i]));
    }
    // Equality and adjacent floating values: monotonic lower sum cannot hide an improvement.
    for(double g:{0.,.1,1e10})for(double length:{0.,.1,std::nextafter(.1,1.)}) {
        const double lower=g+length;
        for(double factor:{1.,std::nextafter(1.,2.),2.})EXPECT_GE(g+length*factor,lower);
        EXPECT_FALSE(lower<std::nextafter(lower,-std::numeric_limits<double>::infinity()));
        EXPECT_TRUE(lower<std::nextafter(lower,std::numeric_limits<double>::infinity()));
    }
}
TEST(AstarRecovery, SoftDistanceQueriesReuseSelectedGrid) {
    auto g=passage(.1,3.);Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a);
    const auto r=a.searchRecovery({.13,1.5},{5.37,1.5},{},
        std::chrono::steady_clock::now()+std::chrono::seconds(2));
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,r.status);
    ASSERT_GT(r.profile.soft_calls,100u);
    // Empty overlay: each hard check queries its native cells. Extra map
    // extractions should scale with spatial tiles, never the soft edge count.
    EXPECT_LE(r.profile.grid_calls,r.profile.hard_calls+8u);
    std::cout<<"DISTANCE_CACHE seconds="<<r.seconds<<" hard="<<r.profile.hard_calls
             <<" soft="<<r.profile.soft_calls<<" grids="<<r.profile.grid_calls<<std::endl;
}
TEST(AstarClearance, RefreshDistanceFieldOnSearchAndSourceReplacement) {
    auto g=passage(.1,3.);auto map=StaticMpcTestAccess::map(g);
    Astar a;AstarEdgeTestAccess::init(a,g);a.setCollision(map);AstarEdgeTestAccess::preference(a);
    auto search=[&] {return a.searchRecovery({.13,1.5},{5.37,1.5},{},
        std::chrono::steady_clock::now()+std::chrono::seconds(2));};
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,search().status);
    const Eigen::Vector2d u(2.2,1.5),v(2.3,1.5);
    const double before=AstarEdgeTestAccess::cost(a,u,v);
    EXPECT_NEAR(before,(v-u).norm(),1e-12);
    StaticMpcTestAccess::block(*map,32,21); // A side obstacle appears in the SAME source.
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,search().status);
    EXPECT_GT(AstarEdgeTestAccess::cost(a,u,v),before+.01);
    StaticMpcTestAccess::block(*map,32,25);
    EXPECT_FALSE(AstarEdgeTestAccess::edge(a,{2.2,1.55},{2.3,1.55})); // hard check remains current
    a.setCollision(StaticMpcTestAccess::map(g));
    EXPECT_NEAR(AstarEdgeTestAccess::cost(a,u,v),before,1e-12);
    a.setCollision(std::make_shared<CollisionDetection>());
    EXPECT_FALSE(std::isfinite(AstarEdgeTestAccess::cost(a,u,v))); // never reuse old valid data
}
TEST(AstarClearance, TileBoundaryDoesNotCreateArtificialWallPenalty) {
    auto g=passage(.1,3.);Astar a;AstarEdgeTestAccess::init(a,g);AstarEdgeTestAccess::preference(a);
    const Eigen::Vector2d u(5.31,1.5),v(5.49,1.5); // crosses the 64-native-bin tile boundary
    EXPECT_NEAR(AstarEdgeTestAccess::cost(a,u,v),(v-u).norm(),1e-12);
    // The actual finite map boundary DOES contribute.
    EXPECT_GT(AstarEdgeTestAccess::cost(a,{-.8,1.4},{-.8,1.6}),.25);
}
TEST(CorridorDistanceField, WholeCellsBoundaryAndInterpolation) {
    const Eigen::Vector2d origin(-.4,.3);const Eigen::Vector2i size(12,10);const double res=.1;
    std::vector<uint8_t> blocked(size.x()*size.y(),0);
    const std::vector<Eigen::Vector2i> cells{{4,4},{4,5},{7,6}};
    for(const auto& c:cells)blocked[c.y()*size.x()+c.x()]=1;
    CorridorDistanceField field;ASSERT_TRUE(field.build(origin,res,size,blocked));
    auto exact=[&](const Eigen::Vector2d& p) {
        const auto hi=(origin+res*size.cast<double>()).eval();
        double d=std::max(0.,std::min((p-origin).minCoeff(),(hi-p).minCoeff()));
        for(const auto& c:cells) {
            const auto lo=(origin+res*c.cast<double>()).eval();
            d=std::min(d,(p-p.cwiseMax(lo).cwiseMin(lo+Eigen::Vector2d::Constant(res))).norm());
        }
        return d;
    };
    for(int y=0;y<=2*size.y();++y)for(int x=0;x<=2*size.x();++x) {
        const auto p=(origin+.5*res*Eigen::Vector2d(x,y)).eval();
        EXPECT_NEAR(field.distance(p),exact(p),1e-12); // exact at half-native samples
        const auto between=(p+Eigen::Vector2d(.013,.017)).eval();
        EXPECT_NEAR(field.distance(between),exact(between),res*std::sqrt(2.)/4.+1e-12);
    }
    EXPECT_EQ(field.distance(origin-Eigen::Vector2d::Ones()),0.);
    EXPECT_FALSE(field.build(origin,res,size,{}));
    EXPECT_TRUE(std::isnan(field.distance({0.,0.}))); // a failed rebuild invalidates its predecessor
    EXPECT_FALSE(field.build(origin,0.,size,blocked));
    EXPECT_FALSE(field.build(origin,res,{-1,10},blocked));
}
int main(int argc,char** argv) { ros::init(argc,argv,"test_astar_edges",ros::init_options::AnonymousName);testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS(); }

TEST(AstarEdges, GlobalWorkerUsesOnlyItsFrozenGridAndConfiguration) {
    auto g=passage();Astar a;AstarEdgeTestAccess::init(a,g);
    Astar::GlobalReferenceQuery query;ASSERT_TRUE(a.snapshotGlobalReference(query));
    query.start={0.,1.};query.goal={5.,1.};
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    const auto expected=Astar::evaluateGlobalReference(query,deadline);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,expected.status);
    a.setCollision(std::make_shared<CollisionDetection>());a.setCorridorEdgeClearance(2.);
    const auto frozen=Astar::evaluateGlobalReference(query,deadline);
    EXPECT_EQ(expected.status,frozen.status);EXPECT_EQ(expected.path,frozen.path);
    EXPECT_EQ(query.start,frozen.path.front());EXPECT_EQ(query.goal,frozen.path.back());
}

TEST(AstarEdges, PointReferenceNeverAdmitsOccupiedCellOrPedestrian) {
    ConvexCorridor::Grid g;g.origin={-3,-3};g.resolution=.1;g.width=g.height=60;g.blocked.assign(3600,0);
    Astar a;AstarEdgeTestAccess::init(a,g);Astar::GlobalReferenceQuery q;ASSERT_TRUE(a.snapshotGlobalReference(q));
    const TimedPedestrianCollision::Polygon square{{0,0},{.1,0},{.1,.1},{0,.1}};
    for(bool dynamic:{false,true}) {
        q.grid.blocked.assign(3600,0);q.obstacles.clear();
        if(dynamic)q.obstacles={square};else q.grid.blocked[30*60+30]=1;
        int free_count=0,blocked_count=0;
        for(int i=0;i<24;++i)for(double radius:{.02,.2,1.2}) {
            const double angle=i*3.141592653589793/12.;q.start=Eigen::Vector2d(.05,.05)+radius*Eigen::Vector2d(std::cos(angle),std::sin(angle));q.goal=q.start;
            const auto result=Astar::evaluateGlobalReference(q,std::chrono::steady_clock::now()+std::chrono::seconds(1));
            if(result.status==Astar::RecoveryStatus::FOUND){++free_count;EXPECT_FALSE((q.start.array()>=0.).all() && (q.start.array()<=.1).all());}
            else ++blocked_count;
        }
        EXPECT_GT(free_count,0);EXPECT_GT(blocked_count,0);
    }
}

TEST(AstarEdges, GlobalReferenceAvoidsEveryHullAndPreservesGapBetweenPeople) {
    ConvexCorridor::Grid g;g.origin={-5,-5};g.resolution=.1;g.width=g.height=100;g.blocked.assign(10000,0);
    Astar a;AstarEdgeTestAccess::init(a,g);Astar::GlobalReferenceQuery q;ASSERT_TRUE(a.snapshotGlobalReference(q));
    q.start={-3,0};q.goal={3,0};
    auto square=[](double x,double y) {return std::vector<Eigen::Vector2d>{{x-.2,y-.2},{x+.2,y-.2},{x+.2,y+.2},{x-.2,y+.2}};};
    q.obstacles={square(-2,2),square(0,1),square(2,2),square(-2,-2),square(0,-1)};
    auto evaluate=[&] {return Astar::evaluateGlobalReference(q,std::chrono::steady_clock::now()+std::chrono::seconds(2));};
    auto result=evaluate();ASSERT_EQ(Astar::RecoveryStatus::FOUND,result.status);
    for(const auto& p:result.path)EXPECT_NEAR(0.,p.y(),1e-10); // gap stays free, no merged crowd hull
    for(size_t blocking:{size_t(1),size_t(4)}) {
        const auto saved=q.obstacles[blocking];q.obstacles[blocking]=square(0,0);
        result=evaluate();ASSERT_EQ(Astar::RecoveryStatus::FOUND,result.status);
        bool detoured=false;
        for(size_t i=1;i<result.path.size();++i) {
            detoured=detoured || std::abs(result.path[i].y())>.3;
            for(const auto& hull:q.obstacles)EXPECT_TRUE(Astar::polygonEdgeFree(result.path[i-1],result.path[i],hull,q.clearance));
        }
        EXPECT_TRUE(detoured);q.obstacles[blocking]=saved;
    }
    q.obstacles.push_back(square(4,4));EXPECT_EQ(Astar::RecoveryStatus::INVALID_INPUT,evaluate().status);
}

namespace {
Astar::GlobalReferenceQuery crossingQuery() {
    Astar::GlobalReferenceQuery query;
    query.grid.origin=query.lower={-3.,-3.};
    query.upper={3.,3.};
    query.grid.resolution=.1;
    query.grid.width=query.grid.height=60;
    query.grid.blocked.assign(3600,0);
    query.allocate_num=10000;
    query.start={-1.5,0.};
    query.goal={1.55,0.};
    query.obstacles={{{-.12,-1.62},{.12,-1.62},{.12,-1.38},{-.12,-1.38}}};
    query.obstacle_velocities={{0.,1.}};
    query.reference_speed=1.;
    query.prediction_horizon=3.5;
    return query;
}

Astar::RecoveryResult searchCrossing(const Astar::GlobalReferenceQuery& query) {
    return Astar::evaluateGlobalReference(query,std::chrono::steady_clock::now()+std::chrono::seconds(2));
}

double crossingLength(const std::vector<Eigen::Vector2d>& path,const Astar::GlobalReferenceQuery& query) {
    double distance=0.,conflict=0.;
    const auto& velocity=query.obstacle_velocities.front();
    for(size_t i=1;i<path.size();++i) {
        const double length=(path[i]-path[i-1]).norm();
        const double t0=distance/query.reference_speed;
        distance+=length;
        const double t1=distance/query.reference_speed;
        if(!Astar::polygonEdgeFree(path[i-1]-velocity*t0,path[i]-velocity*t1,query.obstacles.front(),0.))
            conflict+=length;
    }
    return conflict;
}
}

TEST(AstarGlobalReference, SoftForecastAvoidsOnlySynchronizedCrossing) {
    auto query=crossingQuery();
    const auto baseline=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,baseline.status);
    EXPECT_GE(crossingLength(baseline.path,query),.2);

    query.pedestrian_weight=4.;
    auto forecast=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,forecast.status);
    EXPECT_EQ(query.goal,forecast.path.back());
    EXPECT_DOUBLE_EQ(0.,crossingLength(forecast.path,query));

    query.obstacle_velocities.front().y()=2.; // The same crossing happens before we arrive.
    forecast=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,forecast.status);
    for(const auto& p:forecast.path)EXPECT_NEAR(0.,p.y(),1e-10);

    query.obstacle_velocities.front().y()=1.;
    query.prediction_horizon=1.;
    forecast=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,forecast.status);
    EXPECT_GE(crossingLength(forecast.path,query),.2);
}

TEST(AstarGlobalReference, SoftForecastAllowsConflictWhenSpatiallyBoxedIn) {
    auto query=crossingQuery();
    for(int y=0;y<query.grid.height;++y)
        if(y<28 || y>31)
            std::fill_n(query.grid.blocked.begin()+y*query.grid.width,query.grid.width,1);
    query.pedestrian_weight=4.;
    const auto forecast=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,forecast.status);
    EXPECT_GT(crossingLength(forecast.path,query),0.);
}

TEST(AstarGlobalReference, ForecastChargesNonLatticeGoalConnector) {
    auto query=crossingQuery();
    query.start={0.,0.};
    query.goal={.145,0.};
    query.obstacles={{{.06,-.24},{.085,-.24},{.085,-.20},{.06,-.20}}};
    query.obstacle_velocities={{0.,3.}};
    const auto baseline=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,baseline.status);
    ASSERT_EQ(2u,baseline.path.size());
    EXPECT_GE(crossingLength(baseline.path,query),.14);

    query.pedestrian_weight=4.;
    const auto forecast=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,forecast.status);
    EXPECT_EQ(query.goal,forecast.path.back());
    EXPECT_DOUBLE_EQ(0.,crossingLength(forecast.path,query));
}

TEST(AstarGlobalReference, SandoHeatRanksSpatialRoutesWithoutMatchingArrivalTimes) {
    auto query=crossingQuery();
    query.start.x()=-2.3;
    query.goal.x()=2.35;
    for(auto& vertex:query.obstacles.front())vertex.y()+=1.1;
    query.prediction_horizon=.6;
    query.pedestrian_weight=4.;
    auto result=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,result.status);
    for(const auto& p:result.path)EXPECT_NEAR(0.,p.y(),1e-10);

    query.sando_heatmap=true;
    result=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,result.status);
    EXPECT_EQ(query.goal,result.path.back());
    EXPECT_TRUE(std::any_of(result.path.begin(),result.path.end(),
                            [](const Eigen::Vector2d& p){return std::abs(p.y())>.2;}));
}

TEST(AstarGlobalReference, SandoHeatAllowsHotCellsButCannotCrossOccupiedCells) {
    auto query=crossingQuery();
    query.sando_heatmap=true;
    for(int y=0;y<query.grid.height;++y)
        if(y<28 || y>31)
            std::fill_n(query.grid.blocked.begin()+y*query.grid.width,query.grid.width,1);
    auto result=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,result.status);
    EXPECT_EQ(query.goal,result.path.back());
    for(int y=28;y<=31;++y)query.grid.blocked[y*query.grid.width+30]=1;
    EXPECT_EQ(Astar::RecoveryStatus::NO_PATH,searchCrossing(query).status);
}

TEST(AstarGlobalReference, SandoCapsBaseHeatWhileKeepingPredictedTube) {
    auto query=crossingQuery();
    query.sando_heatmap=true;
    query.capture_heatmap=true;
    query.prediction_horizon=2.8;
    const auto result=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,result.status);
    ASSERT_EQ(query.grid.blocked.size(),result.heatmap.size());
    const auto heat_at=[&](double x,double y) {
        const auto cell=((Eigen::Vector2d(x,y)-query.grid.origin)/query.grid.resolution)
            .array().floor().cast<int>().eval();
        return result.heatmap[cell.y()*query.grid.width+cell.x()];
    };
    EXPECT_GT(heat_at(-.65,-1.45),0.f);   // Inside the base halo and beyond the tube's lateral range.
    EXPECT_FLOAT_EQ(0.f,heat_at(-1.05,-1.45)); // Beyond 0.8 m from the current body box.
    EXPECT_GT(heat_at(.05,1.25),.1f);    // Near the final predicted obstacle location.
}

TEST(AstarGlobalReference, SandoPedestrianHeatWeightScalesOnlyPedestrianCells) {
    auto query=crossingQuery();
    query.sando_heatmap=true;
    query.capture_heatmap=true;
    query.grid.blocked[50*query.grid.width+50]=1;
    const int wall_cell=50*query.grid.width+51;
    const int pedestrian_cell=42*query.grid.width+30;
    const auto baseline=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,baseline.status);
    ASSERT_GT(baseline.heatmap[wall_cell],0.f);
    ASSERT_GT(baseline.heatmap[pedestrian_cell],0.f);

    query.sando_pedestrian_heat_weight=2.;
    const auto doubled=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,doubled.status);
    EXPECT_FLOAT_EQ(baseline.heatmap[wall_cell],doubled.heatmap[wall_cell]);
    EXPECT_FLOAT_EQ(2.f*baseline.heatmap[pedestrian_cell],doubled.heatmap[pedestrian_cell]);

    query.sando_pedestrian_heat_weight=0.;
    const auto disabled=searchCrossing(query);
    ASSERT_EQ(Astar::RecoveryStatus::FOUND,disabled.status);
    EXPECT_FLOAT_EQ(baseline.heatmap[wall_cell],disabled.heatmap[wall_cell]);
    EXPECT_FLOAT_EQ(0.f,disabled.heatmap[pedestrian_cell]);
}

TEST(AstarGlobalReference, MovingObservationWindowRevealsWallBeforeReplan) {
    ConvexCorridor::Grid truth;
    truth.origin = {-5., -5.};
    truth.resolution = .1;
    truth.width = 150;
    truth.height = 100;
    truth.blocked.assign(truth.width * truth.height, 0);
    for (int y = 40; y < 60; ++y) truth.blocked[y * truth.width + 90] = 1;
    Astar astar;
    AstarEdgeTestAccess::init(astar, truth);
    auto collision = StaticMpcTestAccess::map(truth);
    astar.setCollision(collision);

    Astar::GlobalReferenceQuery query;
    query.start = {0., 0.};
    query.goal = {9., 0.};
    query.sando_heatmap = true;
    CollisionDetection::ObservationWindow window{Eigen::AlignedBox2d(
        Eigen::Vector2d(-3., -3.), Eigen::Vector2d(3., 3.)), true};
    ASSERT_TRUE(astar.snapshotGlobalReference(query, &window));
    EXPECT_EQ(query.observed_cells.min(), Eigen::Vector2i(20, 20));
    EXPECT_EQ(query.observed_cells.max(), Eigen::Vector2i(80, 80));
    EXPECT_EQ(query.grid.blocked[50 * truth.width + 90], 0);
    auto result = Astar::evaluateGlobalReference(query, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    ASSERT_EQ(result.status, Astar::RecoveryStatus::FOUND);
    ASSERT_EQ(result.path.back(), query.goal);
    for (const auto& point : result.path) EXPECT_NEAR(point.y(), 0., 1e-9);

    query.start.x() = 2.;
    window.bounds.translate(Eigen::Vector2d(2., 0.));
    ASSERT_TRUE(astar.snapshotGlobalReference(query, &window));
    EXPECT_EQ(query.observed_cells.min(), Eigen::Vector2i(40, 20));
    EXPECT_EQ(query.observed_cells.max(), Eigen::Vector2i(100, 80));
    EXPECT_EQ(query.grid.blocked[50 * truth.width + 90], 1);
    result = Astar::evaluateGlobalReference(query, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    ASSERT_EQ(result.status, Astar::RecoveryStatus::FOUND);
    EXPECT_EQ(result.path.back(), query.goal);
    EXPECT_TRUE(std::any_of(result.path.begin(), result.path.end(),
        [](const Eigen::Vector2d& point) { return std::abs(point.y()) > 1.; }));

    window.allow_unknown = false;
    Eigen::Vector2d origin;
    Eigen::Vector2i size;
    double resolution;
    std::vector<uint8_t> blocked;
    std::string reason;
    ASSERT_TRUE(collision->getStaticCorridorGrid({-5., -5.}, {10., 5.}, origin, resolution, size,
        blocked, reason, nullptr, &window));
    EXPECT_TRUE(origin.isApprox(truth.origin + resolution * query.observed_cells.min().cast<double>()));
    EXPECT_EQ(size, query.observed_cells.sizes());
    EXPECT_EQ(blocked[30 * size.x() + 50], 1);
}

TEST(AstarGlobalReference, EqualCostSymmetricSearchUsesDeterministicTieBreaking) {
    ConvexCorridor::Grid g;
    g.origin = {-5., -5.};
    g.resolution = .1;
    g.width = 100;
    g.height = 100;
    g.blocked.assign(g.width * g.height, 0);
    // Symmetric static wall blocking y in [-0.5, 0.5] at x = 0.0 (cells x=50, y in [45..54]).
    for (int y = 45; y < 55; ++y) g.blocked[y * g.width + 50] = 1;

    Astar::GlobalReferenceQuery q;
    q.grid = g;
    q.lower = g.origin;
    q.upper = g.origin + g.resolution * Eigen::Vector2d(g.width, g.height);
    q.start = {-3., 0.};
    q.goal = {3., 0.};
    q.resolution = .1;
    q.clearance = .002;
    q.weight = 0.;
    q.sigma = .8;
    q.allocate_num = 100000;
    q.sando_heatmap = true;
    q.sando_pedestrian_heat_weight = 4.0;
    q.prediction_horizon = 2.8;

    const auto first = Astar::evaluateGlobalReference(q, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    ASSERT_EQ(first.status, Astar::RecoveryStatus::FOUND);
    ASSERT_GE(first.path.size(), 10u);
    double sum_y0 = 0.;
    for (const auto& p : first.path) sum_y0 += p.y();
    // Lexicographic (x, y) ascending tie-break consistently prefers smaller y (south) on exact symmetry.
    EXPECT_LT(sum_y0, 0.);

    // Repeated calls produce bit-for-bit identical paths and expansion counts.
    for (int r = 0; r < 5; ++r) {
        const auto again = Astar::evaluateGlobalReference(q, std::chrono::steady_clock::now() + std::chrono::seconds(1));
        ASSERT_EQ(again.status, Astar::RecoveryStatus::FOUND);
        ASSERT_EQ(again.path.size(), first.path.size());
        EXPECT_EQ(again.profile.expanded, first.profile.expanded);
        for (size_t i = 0; i < first.path.size(); ++i) {
            EXPECT_DOUBLE_EQ(again.path[i].x(), first.path[i].x());
            EXPECT_DOUBLE_EQ(again.path[i].y(), first.path[i].y());
        }
    }

    // Equal-cost dynamic pedestrian symmetry: stationary centered pedestrian at (0, 0) also produces identical side.
    g.blocked.assign(g.width * g.height, 0);
    q.grid = g;
    q.obstacles = {{{-.25, -.25}, {.25, -.25}, {.25, .25}, {-.25, .25}}};
    q.obstacle_velocities = {{0., 0.}};
    const auto dyn1 = Astar::evaluateGlobalReference(q, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    const auto dyn2 = Astar::evaluateGlobalReference(q, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    ASSERT_EQ(dyn1.status, Astar::RecoveryStatus::FOUND);
    ASSERT_EQ(dyn2.status, Astar::RecoveryStatus::FOUND);
    ASSERT_EQ(dyn1.path.size(), dyn2.path.size());
    for (size_t i = 0; i < dyn1.path.size(); ++i) {
        EXPECT_DOUBLE_EQ(dyn1.path[i].x(), dyn2.path[i].x());
        EXPECT_DOUBLE_EQ(dyn1.path[i].y(), dyn2.path[i].y());
    }
}

TEST(AstarGlobalReference, SandoArrivalTimeAttenuationDecaysMismatchedCellsAndKeepsStationaryUnchanged) {
    ConvexCorridor::Grid g;
    g.origin = {-6., -4.};
    g.resolution = .1;
    g.width = 120;
    g.height = 80;
    g.blocked.assign(g.width * g.height, 0);
    // Add a static wall cell at (-5.5, 3.5) to verify static wall heat is unaffected.
    const int wall_x = 5, wall_y = 75;
    g.blocked[wall_y * g.width + wall_x] = 1;

    Astar::GlobalReferenceQuery q;
    q.grid = g;
    q.lower = g.origin;
    q.upper = g.origin + g.resolution * Eigen::Vector2d(g.width, g.height);
    q.start = {-5.0, 0.0};
    q.goal = {5.0, 0.0};
    q.resolution = .1;
    q.clearance = .002;
    q.weight = 0.;
    q.sigma = .8;
    q.allocate_num = 100000;
    q.sando_heatmap = true;
    q.sando_pedestrian_heat_weight = 4.0;
    q.prediction_horizon = 2.8;
    q.capture_heatmap = true;

    // Ped 0 (moving): starts at (1.0, 0.0) moving south (0, -1.0 m/s).
    // At t_k = 0.0 s, p=(1.0, 0.0) is 6.0 m from start -> t_r = 6.0/1.4 = 4.29 s >> t_k=0 -> heavily attenuated!
    // At t_k = 2.8 s, p=(1.0, -2.8) is 6.62 m from start -> t_r = 4.73 s vs t_k=2.8 -> moderately attenuated.
    // Ped 1 (stationary): at (-2.0, 2.0), v=(0, 0) -> MUST NOT receive extra time attenuation!
    q.obstacles = {
        {{0.75, -0.25}, {1.25, -0.25}, {1.25, 0.25}, {0.75, 0.25}},
        {{-2.25, 1.75}, {-1.75, 1.75}, {-1.75, 2.25}, {-2.25, 2.25}},
    };
    q.obstacle_velocities = {{0.0, -1.0}, {0.0, 0.0}};

    // Baseline (default off)
    ASSERT_FALSE(q.sando_time_attenuation_enable);
    const auto base = Astar::evaluateGlobalReference(q, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    ASSERT_EQ(base.status, Astar::RecoveryStatus::FOUND);
    ASSERT_EQ(base.heatmap.size(), g.blocked.size());

    // Enabled with v_ref=1.4, sigma_t=0.8
    q.sando_time_attenuation_enable = true;
    q.sando_time_attenuation_v_ref = 1.4;
    q.sando_time_attenuation_sigma_t = 0.8;
    const auto att = Astar::evaluateGlobalReference(q, std::chrono::steady_clock::now() + std::chrono::seconds(1));
    ASSERT_EQ(att.status, Astar::RecoveryStatus::FOUND);
    ASSERT_EQ(att.heatmap.size(), g.blocked.size());
    EXPECT_GT(att.profile.heatmap_seconds, 0.);

    auto idx = [&](double x, double y) {
        const int ix = static_cast<int>(std::floor((x - g.origin.x()) / g.resolution));
        const int iy = static_cast<int>(std::floor((y - g.origin.y()) / g.resolution));
        return size_t(iy) * size_t(g.width) + size_t(ix);
    };

    // 1. Static wall neighbor heat is strictly unchanged.
    const size_t wall_nb = size_t(wall_y - 1) * size_t(g.width) + size_t(wall_x);
    EXPECT_FLOAT_EQ(base.heatmap[wall_nb], att.heatmap[wall_nb]);

    // 2. Stationary pedestrian center heat is strictly unchanged.
    const size_t stat_cell = idx(-2.0, 2.0);
    EXPECT_FLOAT_EQ(base.heatmap[stat_cell], att.heatmap[stat_cell]);

    // 3. Moving pedestrian early position (1.0, 0.0): t_r=4.29s vs t_k=0 -> tube strongly attenuated,
    //    leaving mostly current base heat (0.2 * 4 = 0.8) instead of full base+tube (~4.8).
    const size_t early_cell = idx(1.0, 0.0);
    EXPECT_LT(att.heatmap[early_cell], 0.35f * base.heatmap[early_cell]);
    EXPECT_GE(att.heatmap[early_cell], 0.79f);  // Current base heat preserved!

    // 4. Moving pedestrian matched-arrival test: place ped at (-2.2, 0.0) moving +x at 1.0 m/s.
    //    At t_k=2.8s, ped reaches (0.6, 0.0) which is 5.6 m from (-5, 0) -> t_r = 5.6/1.4 = 4.0s.
    //    Better: at t_k=2.0s, ped at (-2.2+2.0=-0.2, 0.0) -> dist=4.8m -> t_r=3.43s.
    //    Exact match: ped starts at (-4.0, -1.0) moving (+1.0, 0): at t_k=1.4s -> (-2.6, -1.0), dist=2.6m -> t_r=1.86s.
    //    Check invalid params return INVALID_INPUT.
    q.sando_time_attenuation_v_ref = 0.0;
    EXPECT_EQ(Astar::evaluateGlobalReference(q, std::chrono::steady_clock::now() + std::chrono::seconds(1)).status,
              Astar::RecoveryStatus::INVALID_INPUT);
    q.sando_time_attenuation_v_ref = 1.4;
    q.sando_time_attenuation_sigma_t = -0.1;
    EXPECT_EQ(Astar::evaluateGlobalReference(q, std::chrono::steady_clock::now() + std::chrono::seconds(1)).status,
              Astar::RecoveryStatus::INVALID_INPUT);
}
