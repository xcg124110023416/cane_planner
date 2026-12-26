#include <gtest/gtest.h>
#include <path_searching/convex_corridor.h>
#include <iostream>
using C=cane_planner::ConvexCorridor;
using V=Eigen::Vector2d;
using Path=std::vector<V>;
static C::Grid grid(double offset=0.) { C::Grid g;g.origin=V::Constant(offset);g.width=48;g.height=24;g.resolution=.25;g.blocked.assign(48*24,0);return g; }
static C::Result run(const Path&p,const C::Grid&g,C::Config cfg=C::Config()) { C c;c.setConfig(cfg);return c.buildStatic(p,g); }
static void good(const C::Result&r) {ASSERT_TRUE(r.feasible)<<C::failureReasonName(r.failure_reason)<<" s="<<r.failure_s;ASSERT_FALSE(r.segments.empty());for(auto&s:r.segments){EXPECT_GE(s.vertices.size(),3u);EXPECT_GT(C::polygonArea(s.vertices),0.);} }
TEST(Firi, SignedClearanceOfOneCertifiedRegion) {
    C::Segment square;
    square.halfspaces = {{V(1,0),1.}, {V(-1,0),1.}, {V(0,1),1.}, {V(0,-1),1.}};
    EXPECT_DOUBLE_EQ(1., C::clearance(square, V::Zero()));
    EXPECT_DOUBLE_EQ(0., C::clearance(square, V(1., .5)));
    EXPECT_DOUBLE_EQ(-.25, C::clearance(square, V(1.25, 0.)));
    EXPECT_EQ(-std::numeric_limits<double>::infinity(), C::clearance(square, V(NAN, 0.)));
    square.static_feasible = false;
    EXPECT_EQ(-std::numeric_limits<double>::infinity(), C::clearance(square, V::Zero()));
}
TEST(Firi, DenseStraight) {Path dense;for(int i=0;i<=500;++i)dense.push_back(V(1+i*.02,3));C::Config c;c.max_regions=600;auto a=run({V(1,3),V(11,3)},grid()),b=run(dense,grid(),c);good(a);good(b);EXPECT_LE(a.segments.size(),7u);EXPECT_LE(b.segments.size(),7u);std::cout<<"straight raw=10/500 final="<<a.segments.size()<<"/"<<b.segments.size()<<" seconds="<<a.elapsed_seconds<<"/"<<b.elapsed_seconds<<'\n';}
TEST(Firi, Corners) {for(auto&p:std::vector<Path>{{V(1,1),V(1,5),V(11,5)},{V(1,1),V(5,5),V(10,1)},{V(1,1),V(4,1),V(4,5),V(8,5),V(8,1),V(11,1)}}){auto r=run(p,grid());good(r);EXPECT_GT(r.min_overlap_area,0.);EXPECT_GE(r.min_overlap_depth,1e-6);}}
TEST(Firi, WholeCellDetour) {auto g=grid();for(int y=6;y<17;++y)for(int x=20;x<24;++x)g.blocked[y*48+x]=1;auto r=run({V(1,2),V(4,2),V(4,5),V(8,5),V(11,2)},g);good(r);for(auto&s:r.segments){for(int y=6;y<17;++y)for(int x=20;x<24;++x){bool sep=false;for(auto&h:s.halfspaces){double gap=1e9;for(auto&p:Path{V(x*.25,y*.25),V((x+1)*.25,y*.25),V((x+1)*.25,(y+1)*.25),V(x*.25,(y+1)*.25)})gap=std::min(gap,h.normal.dot(p)-h.offset);sep|=gap>=.002-1e-7;}EXPECT_TRUE(sep);}}std::cout<<"detour seconds="<<r.elapsed_seconds<<" regions="<<r.segments.size()<<std::endl;}
TEST(Firi, NearWallNarrow) {auto g=grid();for(int y=0;y<24;++y)if(y<10||y>=13)for(int x=0;x<48;++x)g.blocked[y*48+x]=1;good(run({V(1,2.65),V(11,2.65)},g));}
TEST(Firi, GeometricOnlyThinPassage) {C::Grid g;g.width=220;g.height=10;g.resolution=.05;g.blocked.assign(2200,1);for(int x=0;x<220;++x)g.blocked[4*220+x]=0;good(run({V(.5,.225),V(10,.225)},g));}
TEST(Firi, CellCrossingNotCenter) {auto g=grid();g.blocked[8*48+20]=1;auto r=run({V(1,2.02),V(11,2.02)},g);EXPECT_FALSE(r.feasible);EXPECT_TRUE(r.segments.empty());}
TEST(Firi, UnknownAndMapEdge) {auto g=grid();for(int y=0;y<24;++y)g.blocked[y*48+20]=255;EXPECT_FALSE(run({V(1,3),V(11,3)},g).feasible);for(auto&p:std::vector<Path>{{V(-.1,1),V(3,1)},{V(1,1),V(13,1)},{V(0,1),V(1,1)}})EXPECT_FALSE(run(p,grid()).feasible);}
TEST(Firi, InvalidAndBudgets) {for(auto&p:std::vector<Path>{{},{V(1,1)},{V(1,1),V(1,1)},{V(1,1),V(NAN,2)}})EXPECT_FALSE(run(p,grid()).feasible);C::Config c;c.max_regions=1;EXPECT_EQ(run({V(1,3),V(11,3)},grid(),c).failure_reason,C::FailureReason::BUDGET);c=C::Config();c.max_seconds=1e-12;EXPECT_EQ(run({V(1,3),V(11,3)},grid(),c).failure_reason,C::FailureReason::BUDGET);c=C::Config();c.max_segment_length=10;EXPECT_EQ(run({V(1,3),V(11,3)},grid(),c).failure_reason,C::FailureReason::INVALID_INPUT);c=C::Config();c.optimizer_iterations=1;EXPECT_FALSE(run({V(1,3),V(11,3)},grid(),c).feasible);}
TEST(Firi, NoCutCornerGap) {auto g=grid();g.blocked[8*48+20]=1;EXPECT_FALSE(run({V(1,2.02),V(11,2.02),V(1,2.02)},g).feasible);}
TEST(FiriAdaptive, FreeDetourDoesNotRequireOneConvexSeedAcrossCorner) {
    const Path path{V(2.8,3.3),V(3.3,3.3),V(3.3,2.8),V(4,2.8)};
    const Path obstacle{V(3,3),V(3.25,3),V(3.25,3.25),V(3,3.25)};
    for(bool dynamic:{false,true}) {
        auto g=grid();if(!dynamic)g.blocked[12*48+12]=1;
        C generator;C::Config cfg;
        const std::vector<Path> polygons=dynamic?std::vector<Path>{obstacle}:std::vector<Path>{};
        generator.setConfig(cfg);ASSERT_TRUE(generator.buildStatic(path,g,polygons).feasible);
        cfg.adaptive_sampling=true;generator.setConfig(cfg);
        const auto result=generator.buildStatic(path,g,polygons);
        ASSERT_TRUE(result.feasible)<<dynamic<<" "<<C::failureReasonName(result.failure_reason);
        for(size_t i=1;i<path.size();++i)for(int j=0;j<=100;++j) {
            const V p=path[i-1]+(j/100.)*(path[i]-path[i-1]);
            EXPECT_TRUE(std::any_of(result.segments.begin(),result.segments.end(),[&](const C::Segment& s){return C::contains(s,p);}));
        }
        for(const auto& s:result.segments) {
            bool separated=false;
            for(const auto& h:s.halfspaces) {
                double gap=1e9;for(const auto& p:obstacle)gap=std::min(gap,h.normal.dot(p)-h.offset);
                separated=separated || gap>=cfg.clearance-1e-7;
            }
            EXPECT_TRUE(separated);
        }
    }
}
TEST(Firi, TranslationAndAreaThreshold) {auto base=run({V(1,3),V(11,3)},grid());good(base);for(double o:{-9000.,9000.}){auto r=run({V(1+o,3+o),V(11+o,3+o)},grid(o));good(r);EXPECT_EQ(r.segments.size(),base.segments.size());EXPECT_NEAR(r.min_overlap_area,base.min_overlap_area,1e-6);}for(double o:{0.,9000.,1e9}){Path v{V(o,o),V(o+3.098,o),V(o+3.098,o+5.996),V(o,o+5.996)};EXPECT_NEAR(C::polygonArea(v),3.098*5.996,2e-6);EXPECT_EQ(C::polygonArea({V(o,o),V(o+1,o+1),V(o+2,o+2)}),0.);}}
TEST(Firi, ScaleEnvelope) {EXPECT_EQ(run({V(1e9+1,1e9+3),V(1e9+11,1e9+3)},grid(1e9)).failure_reason,C::FailureReason::UNSUPPORTED_SCALE);auto g=grid();g.resolution=.001;EXPECT_EQ(run({V(1,1),V(2,1)},g).failure_reason,C::FailureReason::UNSUPPORTED_SCALE);}

TEST(Firi, OriginalEdgeEndpointCertificates) {
    const Path path{V(1,1),V(1,4),V(4,4),V(5,3),V(5,1)};
    auto r=run(path,grid());good(r);
    std::vector<double> arc{0.};for(size_t i=1;i<path.size();++i)arc.push_back(arc.back()+(path[i]-path[i-1]).norm());
    double covered=0.;
    for(const auto& region:r.segments) {
        EXPECT_GE(region.s0,covered);covered=region.s1;
        if(region.s1==region.s0)continue;
        size_t edge=0;while(edge+1<arc.size()&&arc[edge+1]<=region.s0+1e-12)++edge;
        ASSERT_LT(edge+1,path.size());EXPECT_LE(region.s1,arc[edge+1]+1e-12);
        EXPECT_LE(region.s1-region.s0,1.+1e-12);
        for(double s:{region.s0,region.s1}) {
            const V point=path[edge]+(path[edge+1]-path[edge])*((s-arc[edge])/(arc[edge+1]-arc[edge]));
            EXPECT_TRUE(C::contains(region,point,1e-8));
        }
    }
    EXPECT_NEAR(covered,arc.back(),1e-12);
}
TEST(Firi, DensePathBudgetRemainsBounded) {
    Path path;for(int i=0;i<=500;++i)path.push_back(V(1+i*.02,3));
    const auto r=run(path,grid());EXPECT_FALSE(r.feasible);
    EXPECT_EQ(r.failure_reason,C::FailureReason::BUDGET);EXPECT_TRUE(r.segments.empty());
}
TEST(FiriAdaptive, FarObstructionRetainsOnlyCertifiedPrefix) {
    const Path path{V(1,3.1),V(11,3.1)};
    const Path obstacle{V(7,3),V(7.25,3),V(7.25,3.25),V(7,3.25)};
    for(bool dynamic:{false,true}) {
        auto g=grid();if(!dynamic)g.blocked[12*48+28]=1;
        const std::vector<Path> polygons=dynamic?std::vector<Path>{obstacle}:std::vector<Path>{};
        C generator;C::Config cfg;cfg.adaptive_sampling=true;cfg.footprint.enabled=true;generator.setConfig(cfg);
        EXPECT_FALSE(generator.buildStatic(path,g,polygons).feasible);
        const auto prefix=generator.buildPrefix(path,g,polygons);
        ASSERT_TRUE(prefix.feasible)<<C::failureReasonName(prefix.failure_reason);
        EXPECT_FALSE(prefix.complete);EXPECT_EQ(C::FailureReason::NONE,prefix.failure_reason);
        EXPECT_EQ(dynamic?C::FailureReason::DYNAMIC_REFERENCE_BLOCKED:C::FailureReason::REFERENCE_OCCUPIED,prefix.truncation_reason);
        EXPECT_GT(prefix.covered_length,3.);EXPECT_LT(prefix.covered_length,6.);
        EXPECT_TRUE(C::containsFootprint(prefix.segments.front(),path.front(),
            cane_planner::HumanCaneFootprint::relative(cfg.footprint,0.)));
        for(double s=0.;s<=prefix.covered_length;s+=.01) {
            const V p=path.front()+V(s,0);
            EXPECT_TRUE(std::any_of(prefix.segments.begin(),prefix.segments.end(),[&](const C::Segment& r){return C::contains(r,p);}));
        }
        for(const auto& r:prefix.segments)EXPECT_FALSE(C::contains(r,V(7.1,3.1)));
        // Invalid geometry and expired work must not become a usable prefix.
        EXPECT_FALSE(generator.buildPrefix(path,g,{Path{V(8,3)}}).feasible);
        cfg.max_seconds=1e-12;generator.setConfig(cfg);
        const auto expired=generator.buildPrefix(path,g,polygons);
        EXPECT_FALSE(expired.feasible);EXPECT_TRUE(expired.segments.empty());
        cfg.max_seconds=.5;generator.setConfig(cfg);
        auto root_blocked=g;root_blocked.blocked[12*48+4]=1;
        const auto blocked=generator.buildPrefix(path,root_blocked,polygons);
        EXPECT_FALSE(blocked.feasible);EXPECT_TRUE(blocked.segments.empty());
    }
}
TEST(FiriAdaptive, DenseAndSparseUseCoverageRatherThanEveryEdge) {
    C::Config c;c.adaptive_sampling=true;c.footprint.enabled=true;
    Path dense;for(int i=0;i<=500;++i)dense.push_back(V(1+i*.02,3));
    const auto a=run({V(1,3),V(11,3)},grid(),c),b=run(dense,grid(),c);
    good(a);good(b);EXPECT_LE(a.generated_regions,8);EXPECT_LE(b.generated_regions,8);
    EXPECT_EQ(a.generated_regions,b.generated_regions);
    for(const auto& p:dense) {
        EXPECT_TRUE(std::any_of(b.segments.begin(),b.segments.end(),[&](const C::Segment& r){return C::contains(r,p);}));
    }
    std::cout<<"adaptive sparse/dense generated="<<a.generated_regions<<"/"<<b.generated_regions<<" ms="<<1000*a.elapsed_seconds<<"/"<<1000*b.elapsed_seconds<<std::endl;
}
TEST(FiriAdaptive, CornersAndCurrentHullKeepWholeCellCertificates) {
    C::Config c;c.adaptive_sampling=true;c.footprint.enabled=true;
    const Path path{V(1,1),V(4,1),V(4,4),V(9,4)};
    const auto result=run(path,grid(),c);good(result);
    for(size_t e=0;e+1<path.size();++e) {
        const V d=path[e+1]-path[e];
        for(int j=0;j<=100;++j) {
            const V p=path[e]+d*(j/100.);
            EXPECT_TRUE(std::any_of(result.segments.begin(),result.segments.end(),[&](const C::Segment& r){return C::contains(r,p);}));
        }
    }
    auto blocked=grid();blocked.blocked[4*48+6]=1; // Ahead of root; center itself remains free.
    EXPECT_FALSE(run({V(1,1.1),V(2,1.1)},blocked,c).feasible);
    c.max_regions=1;EXPECT_EQ(C::FailureReason::BUDGET,run(path,grid(),c).failure_reason);
}
TEST(FiriAdaptive, ExactReferenceLengthAndProjectionConnector) {
    const Path route{V(0,0),V(5,0),V(5,5)};
    const auto limited=C::referencePath(route,0,V(1,1),6.);
    ASSERT_EQ(4u,limited.size());EXPECT_EQ(V(1,1),limited.front());EXPECT_EQ(V(1,0),limited[1]);EXPECT_EQ(V(5,1),limited.back());
    EXPECT_EQ(route.back(),C::referencePath(route,0,V(1,1),0.).back());
    EXPECT_TRUE(C::referencePath(route,2,V::Zero(),3.).empty());
}
TEST(Firi, OnlyActualHullIsProtectedAgainstStaticCells) {
    auto g=grid();g.blocked[4*48+20]=1; // [5,5.25] x [1,1.25]
    for(bool adaptive:{false,true}) {
        C::Config c;c.adaptive_sampling=adaptive;c.footprint.enabled=true;
        const Path path{V(1,1.1),V(4.5,1.1)};
        const auto result=run(path,g,c);good(result);
        const auto shape=cane_planner::HumanCaneFootprint::relative(c.footprint,c.root_yaw);
        EXPECT_TRUE(C::containsFootprint(result.segments.front(),path.front(),shape));
        // The final COM is free, while its future cane reaches the occupied cell.
        EXPECT_FALSE(std::any_of(result.segments.begin(),result.segments.end(),
            [&](const C::Segment& r){return C::containsFootprint(r,path.back(),shape);}));
        // Moving that same hull to the ACTUAL root must still prevent generation.
        const auto blocked=run({path.back(),V(4.6,1.1)},g,c);
        EXPECT_FALSE(blocked.feasible);EXPECT_EQ(C::FailureReason::REFERENCE_OCCUPIED,blocked.failure_reason);
        auto near_root=grid();near_root.blocked[4*48+6]=1;
        const Path short_reference{V(1,1.1),V(1.3,1.1)};
        EXPECT_FALSE(run(short_reference,near_root,c).feasible);
        c.root_yaw=1.5707963267948966; // actual cane points up, reference points right
        const auto turned=run(short_reference,near_root,c);good(turned);
        EXPECT_TRUE(C::containsFootprint(turned.segments.front(),short_reference.front(),
            cane_planner::HumanCaneFootprint::relative(c.footprint,c.root_yaw)));
    }
}
TEST(FiriAdaptive, ForwardReferenceCannotStallBetweenSideObstacles) {
    // Minimized from the office-map report: only one straight reference edge
    // and two side cells are needed for point-seeded inflation to stagnate.
    C::Grid g;g.origin=V(-5.8,-4.9);g.resolution=.1;g.width=69;g.height=138;
    g.blocked.assign(g.width*g.height,0);g.blocked[70*g.width+22]=1;g.blocked[70*g.width+45]=1;
    const Path path{V(-2.7987651824951172,5.8231840133666992),V(-1.9987651824951171,-1.8454451367348308)};
    C::Config c;c.adaptive_sampling=true;c.footprint.enabled=true;c.root_yaw=-1.5644005537033081;
    const auto result=run(path,g,c);
    ASSERT_TRUE(result.feasible)<<C::failureReasonName(result.failure_reason)<<" s="<<result.failure_s;
    EXPECT_LE(result.generated_regions,12);EXPECT_GE(result.min_overlap_depth,1e-6);
    for(int i=0;i<=200;++i) {
        const V p=path.front()+(path.back()-path.front())*(i/200.);
        EXPECT_TRUE(std::any_of(result.segments.begin(),result.segments.end(),
            [&](const C::Segment& r){return C::contains(r,p);}));
    }
}
TEST(TimeLayeredCorridor, DenseReferenceKeepsFirstThreeBoundedSegmentsAndReducesRedundancy) {
    Path path;
    for(int i=0;i<=45;++i)path.emplace_back(1.+.13*i,3.);
    C generator;
    const auto preview=generator.buildTimeLayers(path,grid(),{},5,1.,8,.35);
    ASSERT_EQ(6u,preview.reference.size());
    EXPECT_EQ(path.front(),preview.reference.front());
    EXPECT_NEAR(6.,preview.reference.back().x(),1e-9);
    for(size_t i=1;i<preview.reference.size();++i)
        EXPECT_NEAR(1.,(preview.reference[i]-preview.reference[i-1]).norm(),1e-9);
    ASSERT_EQ(4u,preview.layers.size());
    EXPECT_NEAR(2.8,preview.layers.back().end,1e-9);
    EXPECT_TRUE(preview.allLayersComplete());
    size_t total_regions=0;
    for(size_t i=0;i<preview.layers.size();++i) {
        const auto& layer=preview.layers[i];
        EXPECT_NEAR(.7*i,layer.start,1e-9);
        EXPECT_NEAR(.7*(i+1),layer.end,1e-9);
        EXPECT_TRUE(layer.feasible);
        EXPECT_TRUE(layer.complete);
        EXPECT_EQ(C::FailureReason::NONE,layer.failure_reason);
        EXPECT_NEAR(5.,layer.covered_length,1e-6);
        ASSERT_FALSE(layer.regions.empty());
        // Adaptive coverage (local_radius=1.5 m) reduces redundant regions compared with 5 fixed segments.
        EXPECT_LE(layer.regions.size(),4u);
        EXPECT_NEAR(0.,layer.regions.front().s0,1e-9);
        EXPECT_NEAR(5.,layer.regions.back().s1,1e-6);
        for(size_t k=1;k<layer.regions.size();++k)
            EXPECT_NEAR(layer.regions[k-1].s1,layer.regions[k].s0,1e-9);
        total_regions+=layer.regions.size();
    }
    const auto spatial=preview.spatialUnion();
    good(spatial);
    EXPECT_TRUE(spatial.complete);
    EXPECT_EQ(total_regions,spatial.segments.size());
    EXPECT_EQ(static_cast<int>(total_regions),spatial.generated_regions);
}

TEST(TimeLayeredCorridor, SingleRegionCoversFullShortReference) {
    const Path path{V(2.,3.),V(2.8,3.),V(3.4,3.)};
    C generator;
    const auto preview=generator.buildTimeLayers(path,grid(),{},5,1.,4,.35);
    ASSERT_EQ(4u,preview.layers.size());
    EXPECT_TRUE(preview.allLayersComplete());
    for(const auto& layer : preview.layers) {
        ASSERT_EQ(1u,layer.regions.size());
        EXPECT_TRUE(layer.complete);
        EXPECT_NEAR(0.,layer.regions.front().s0,1e-9);
        EXPECT_NEAR(1.4,layer.regions.front().s1,1e-6);
        EXPECT_NEAR(1.4,layer.covered_length,1e-6);
    }
}

TEST(TimeLayeredCorridor, BentReferenceCoversContinuouslyWithoutSkipping) {
    auto map=grid();
    map.blocked[12*48+12]=1;
    const Path path{V(2.8,3.1),V(2.8,3.4),V(3.4,3.4),V(3.4,3.1)};
    C generator;
    const auto preview=generator.buildTimeLayers(path,map,{},3,1.,1,.28);
    ASSERT_EQ(path,preview.reference);
    ASSERT_EQ(1u,preview.layers.size());
    const auto& layer=preview.layers.front();
    ASSERT_TRUE(layer.feasible);
    ASSERT_TRUE(layer.complete);
    ASSERT_FALSE(layer.regions.empty());
    // Dense check along every edge of the bent polyline: zero uncovered gaps.
    for(size_t e=0;e+1<path.size();++e) {
        for(int k=0;k<=40;++k) {
            const V pt=path[e]+(path[e+1]-path[e])*(k/40.);
            EXPECT_TRUE(std::any_of(layer.regions.begin(),layer.regions.end(),
                [&](const C::Segment& r){return C::contains(r,pt,1e-6);}));
        }
    }
    const auto spatial=preview.spatialUnion();
    good(spatial);
    EXPECT_TRUE(spatial.complete);
}

TEST(TimeLayeredCorridor, DifferentLayersProduceDifferentRegionCountsAndKeepCertifiedPrefix) {
    // Pedestrian crosses the middle of the reference path during layer 1 (0.4-0.8 s),
    // leaving layer 0 and layer 2 unobstructed.
    const Path path{V(1.,3.),V(2.,3.),V(3.,3.),V(4.,3.)};
    const C::MovingPolygon pedestrian{{V(2.4,2.3),V(2.6,2.3),V(2.6,2.5),V(2.4,2.5)},V(0.,1.)};
    C generator;
    const auto preview=generator.buildTimeLayers(path,grid(),{pedestrian},3,1.,3,.4);
    ASSERT_EQ(path,preview.reference);
    ASSERT_EQ(3u,preview.layers.size());
    const auto& l0=preview.layers[0];
    const auto& l1=preview.layers[1];
    const auto& l2=preview.layers[2];
    ASSERT_EQ(1u,l1.swept_obstacles.size());
    EXPECT_NEAR(.12,C::polygonArea(l1.swept_obstacles.front()),1e-9);
    // Layer 0 and layer 2 cover the entire 3 m path cleanly.
    EXPECT_TRUE(l0.complete);
    EXPECT_TRUE(l2.complete);
    // Layer 1 is dynamically blocked mid-path: retains certified prefix up to the blockage, never falls back.
    EXPECT_TRUE(l1.feasible);
    EXPECT_FALSE(l1.complete);
    EXPECT_GT(l1.covered_length,0.5);
    EXPECT_LT(l1.covered_length,2.0);
    EXPECT_TRUE(l1.failure_reason==C::FailureReason::DYNAMIC_REFERENCE_BLOCKED ||
                l1.failure_reason==C::FailureReason::NO_PROGRESS ||
                l1.failure_reason==C::FailureReason::NUMERICAL_FAILURE)
        << C::failureReasonName(l1.failure_reason);
    EXPECT_TRUE(l1.failure_position_valid);
    // Spatial union still covers the entire reference path geometrically via layers 0 and 2.
    const auto spatial=preview.spatialUnion();
    good(spatial);
    EXPECT_TRUE(spatial.complete);
    EXPECT_NEAR(3.,spatial.covered_length,1e-6);

    // Also test a lateral pedestrian that constricts only one time layer so layers have different region counts.
    const C::MovingPolygon lateral{{V(2.3,3.25),V(2.7,3.25),V(2.7,3.65),V(2.3,3.65)},V(0.,-1.8)};
    const auto varied=generator.buildTimeLayers(path,grid(),{lateral},3,1.,4,.35);
    ASSERT_EQ(4u,varied.layers.size());
    bool has_diff=false;
    for(size_t i=1;i<varied.layers.size();++i)
        if(varied.layers[i].regions.size()!=varied.layers[0].regions.size())has_diff=true;
    EXPECT_TRUE(has_diff);
}

TEST(TimeLayeredCorridor, FirstLayerFirstRegionProtectsHumanCaneFootprint) {
    C generator;
    auto cfg=generator.getConfig();
    cfg.footprint.enabled=true;
    cfg.footprint.body_radius=.25;
    cfg.footprint.cane_length=.65;
    cfg.footprint.front_radius=.12;
    cfg.footprint.margin=.03;
    cfg.root_yaw=0.25;
    generator.setConfig(cfg);
    const Path path{V(2.,3.),V(3.,3.),V(4.,3.),V(5.,3.)};
    const auto preview=generator.buildTimeLayers(path,grid(),{},3,1.,4,.35);
    ASSERT_EQ(4u,preview.layers.size());
    ASSERT_FALSE(preview.layers.front().regions.empty());
    const auto rel=cane_planner::HumanCaneFootprint::relative(cfg.footprint,cfg.root_yaw);
    EXPECT_TRUE(C::containsFootprint(preview.layers.front().regions.front(),path.front(),rel,1e-6));
    EXPECT_TRUE(preview.layer0ContainsFootprint(path.front(),rel));
}

TEST(TimeLayeredCorridor, NoProgressTerminatesWithoutLoopOrFixedFallback) {
    // Two symmetric obstacles meet in a V-wedge right ahead of seed (2.0, 3.0):
    // each obstacle stays > clearance away from (2.0, 3.0) so FIRI/MVIE succeeds
    // in the open rear half-space, while their separating planes pinch forward
    // progress along +x to <= 1e-7, deterministically triggering NO_PROGRESS.
    C generator;
    const auto cfg=generator.getConfig();
    const Path path{V(2.,3.),V(3.,3.),V(4.,3.)};
    const double tip_x=2.0+cfg.clearance+1e-9;
    const C::MovingPolygon upper{{V(tip_x,3.0+1e-4),V(tip_x+.5,3.0+1e-4),V(tip_x+.5,3.6),V(tip_x,3.6)},V::Zero()};
    const C::MovingPolygon lower{{V(tip_x,2.4),V(tip_x+.5,2.4),V(tip_x+.5,3.0-1e-4),V(tip_x,3.0-1e-4)},V::Zero()};
    const auto preview=generator.buildTimeLayers(path,grid(),{upper,lower},2,1.,2,.35);
    ASSERT_EQ(2u,preview.layers.size());
    for(const auto& layer : preview.layers) {
        EXPECT_FALSE(layer.complete);
        EXPECT_TRUE(layer.regions.empty());
        EXPECT_FALSE(layer.feasible);
        EXPECT_EQ(C::FailureReason::NO_PROGRESS,layer.failure_reason)
            << C::failureReasonName(layer.failure_reason);
        EXPECT_TRUE(layer.failure_position_valid);
        EXPECT_NEAR(0.,layer.failure_s,1e-9);
    }
    const auto spatial=preview.spatialUnion();
    EXPECT_FALSE(spatial.feasible);
    EXPECT_EQ(C::FailureReason::NO_PROGRESS,spatial.failure_reason)
        << C::failureReasonName(spatial.failure_reason);
}

TEST(TimeLayeredCorridor, SpatialUnionIncludesRootFromALaterLayerAndHandlesEmptyLayer) {
    const Path path{V(2.,3.),V(3.,3.)};
    const C::MovingPolygon pedestrian{{V(1.9,2.95),V(2.1,2.95),V(2.1,3.05),V(1.9,3.05)},V(0.,-1.)};
    C generator;
    const auto preview=generator.buildTimeLayers(path,grid(),{pedestrian},1,1.,2,.4);
    ASSERT_EQ(2u,preview.layers.size());
    EXPECT_FALSE(preview.layers.front().feasible);
    EXPECT_TRUE(preview.layers.front().regions.empty());
    EXPECT_TRUE(preview.layers.back().feasible);
    EXPECT_TRUE(preview.layers.back().complete);
    EXPECT_FALSE(preview.allLayersComplete());
    const auto spatial=preview.spatialUnion();
    good(spatial);
    EXPECT_TRUE(spatial.complete);
    EXPECT_DOUBLE_EQ(1.,spatial.covered_length);
    EXPECT_EQ(preview.layers.back().regions.size(),spatial.segments.size());
    EXPECT_TRUE(std::any_of(spatial.segments.begin(),spatial.segments.end(),
        [&](const C::Segment& segment){return C::contains(segment,path.front());}));
}

TEST(TimeLayeredCorridor, SpatialUnionChecksGeometricCoverageAcrossNonAlignedLayers) {
    // Construct two layers manually where layer 0 covers [0, 1.6] in 1 region,
    // layer 1 is empty, and layer 2 covers [1.4, 3.0] in 1 region.
    auto makeBox=[](double x0,double x1,double y0,double y1) {
        C::Segment s;
        s.center=V(.5*(x0+x1),.5*(y0+y1));
        s.halfspaces={{V(1,0),x1},{V(-1,0),-x0},{V(0,1),y1},{V(0,-1),-y0}};
        s.vertices={V(x0,y0),V(x1,y0),V(x1,y1),V(x0,y1)};
        s.static_feasible=true;
        return s;
    };
    C::TimeLayers tl;
    tl.reference={V(0.,0.),V(1.,0.),V(2.,0.),V(3.,0.)};
    C::TimeLayer l0; l0.start=0.; l0.end=.7; l0.regions={makeBox(-1.,1.6,-1.,1.)}; l0.feasible=true; l0.covered_length=1.6;
    C::TimeLayer l1; l1.start=.7; l1.end=1.4; l1.failure_reason=C::FailureReason::DYNAMIC_REFERENCE_BLOCKED;
    C::TimeLayer l2; l2.start=1.4; l2.end=2.1; l2.regions={makeBox(1.4,3.5,-1.,1.)}; l2.feasible=true; l2.covered_length=0.;
    tl.layers={l0,l1,l2};
    const auto u=tl.spatialUnion();
    EXPECT_TRUE(u.feasible);
    EXPECT_TRUE(u.complete);
    EXPECT_NEAR(3.,u.covered_length,1e-9);
    EXPECT_EQ(2u,u.segments.size());

    // Leave a genuine uncovered gap [1.6, 1.8]: spatial union must NOT claim complete.
    tl.layers[2].regions={makeBox(1.8,3.5,-1.,1.)};
    const auto u_gap=tl.spatialUnion();
    EXPECT_TRUE(u_gap.feasible);
    EXPECT_FALSE(u_gap.complete);
    EXPECT_NEAR(1.6,u_gap.covered_length,1e-7);
}

int main(int argc,char**argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
