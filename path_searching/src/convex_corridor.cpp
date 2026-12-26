// Attributed 2D FIRI adaptation of GCOPTER firi.hpp, Zhepei Wang (2021).
// Pinned upstream e0444f6d47b84f972ced91746b05feb36ce1fd4f; see FIRI_NOTICE.
// Whole-cell finite angular restrictive inflation + constrained 2D MVIE using
// installed NLopt SLSQP. Not unchanged upstream point-obstacle/3D L-BFGS code.
#include <path_searching/convex_corridor.h>
#include <path_searching/pedestrian_polygon.h>
#include <nlopt.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <iomanip>
#include <sstream>
namespace cane_planner {
constexpr size_t ConvexCorridor::kMaxPedestrians;
namespace {
using V = Eigen::Vector2d;
using M = Eigen::Matrix2d;
using C = ConvexCorridor;
using H = C::Halfspace;
using Poly = std::vector<V>;
using Cell = std::array<V, 4>;
using Clock = std::chrono::steady_clock;
struct Failure { C::FailureReason reason; };
void require(bool ok, C::FailureReason reason) { if (!ok) throw Failure{reason}; }
void deadline(Clock::time_point end) { require(Clock::now() < end, C::FailureReason::BUDGET); }
double slack(const H& h, const V& p) { return h.offset-h.normal.dot(p); }
Poly vertices(const std::vector<H>& hs, double inset = 0.) {
    Poly v;
    for (size_t i=0; i<hs.size(); ++i) for (size_t j=0; j<i; ++j) {
        M a; a.row(0)=hs[i].normal; a.row(1)=hs[j].normal;
        if (std::abs(a.determinant()) <= 1e-10) continue;
        const V p = a.inverse()*V(hs[i].offset-inset, hs[j].offset-inset);
        bool good = p.allFinite();
        for (const auto& h: hs) good = good && slack(h,p) >= inset-1e-8;
        for (const auto& q: v) if ((p-q).norm()<1e-8) good=false;
        if (good) v.push_back(p);
    }
    require(v.size()>=3, C::FailureReason::OUTPUT_CERTIFICATE);
    V c=V::Zero(); for (const auto& p:v) c+=p; c/=v.size();
    std::sort(v.begin(),v.end(),[&](const V&a,const V&b) {
        return std::atan2(a.y()-c.y(),a.x()-c.x()) < std::atan2(b.y()-c.y(),b.x()-c.x()); });
    return v;
}
struct Objective { Clock::time_point end; };
double objective(const std::vector<double>&x,std::vector<double>&g,void*data) {
    auto& d=*static_cast<Objective*>(data);
    // NLopt forwards C++ exceptions after stopping the native optimizer.
    if (Clock::now()>=d.end) throw nlopt::forced_stop();
    if (!g.empty()) std::fill(g.begin(),g.end(),0.);
    if (!g.empty()) { g[2]=-1./x[2]; g[4]=-1./x[4]; }
    return -std::log(x[2])-std::log(x[4]);
}
double ellipseConstraint(const std::vector<double>&x,std::vector<double>&g,void*data) {
    const auto& h=*static_cast<H*>(data); const double a=h.normal.x(),b=h.normal.y();
    const double u=a*x[2]+b*x[3], v=b*x[4], n=std::hypot(u,v);
    if (!g.empty()) { g[0]=a; g[1]=b; g[2]=a*u/n; g[3]=b*u/n; g[4]=b*v/n; }
    return a*x[0]+b*x[1]+n-h.offset;
}
void stage(C::Diagnostics& d, C::FailureStage s) {
    const int iteration=d.outer_iteration;
    d=C::Diagnostics(); d.stage=s; d.outer_iteration=iteration;
}
// Diagnostic-only evaluation, including a failed solver's last iterate.
// Invalid/nonfinite values stay explicitly unavailable, never a fabricated zero.
template<class Constraint>
void measureConstraints(std::vector<Constraint>& hs, const std::vector<double>& x,
                        double (*eval)(const std::vector<double>&,std::vector<double>&,void*),
                        C::Diagnostics& d) {
    d.constraint_violation_valid=false;
    d.max_constraint_violation=std::numeric_limits<double>::quiet_NaN();
    for(double v:x) if(!std::isfinite(v)) return;
    double worst=0.; std::vector<double> unused;
    for(auto& h:hs) { const double v=eval(x,unused,&h); if(!std::isfinite(v))return; worst=std::max(worst,v); }
    if(!hs.empty()) { d.max_constraint_violation=worst; d.constraint_violation_valid=true; }
}
template<class Optimizer>
void solve(Optimizer& opt, std::vector<double>&x, Clock::time_point end, C::Diagnostics& diag,
           bool mvie_candidate = false) {
    deadline(end); double cost;
    opt.set_maxtime(std::max(1e-6,std::chrono::duration<double>(end-Clock::now()).count()));
    try {
        const auto status=opt.optimize(x,cost);
        diag.solver_status=static_cast<int>(status); diag.solver_status_valid=true;
        require(status==nlopt::SUCCESS || status==nlopt::FTOL_REACHED || status==nlopt::XTOL_REACHED,
                status==nlopt::MAXTIME_REACHED ? C::FailureReason::BUDGET : C::FailureReason::NUMERICAL_FAILURE);
    } catch (const Failure&) { throw; }
      catch (const nlopt::forced_stop& e) {
        diag.solver_status=static_cast<int>(opt.last_optimize_result()); diag.solver_status_valid=true;
        diag.solver_exception=std::string(e.what()).substr(0,256); throw Failure{C::FailureReason::BUDGET};
      }
      catch (const nlopt::roundoff_limited& e) {
        diag.solver_status=static_cast<int>(opt.last_optimize_result()); diag.solver_status_valid=true;
        diag.solver_exception=std::string(e.what()).substr(0,256);
        // Only MVIE may pass its current iterate to the unchanged certificates.
        // This is not optimizer success, and separation remains fail-closed.
        require(mvie_candidate && diag.solver_status==nlopt::ROUNDOFF_LIMITED,
                C::FailureReason::NUMERICAL_FAILURE);
      }
      catch (const std::exception& e) {
        diag.solver_status=static_cast<int>(opt.last_optimize_result()); diag.solver_status_valid=true;
        diag.solver_exception=std::string(e.what()).substr(0,256); throw Failure{C::FailureReason::NUMERICAL_FAILURE};
      }
    deadline(end);
    for (double value:x) require(std::isfinite(value),C::FailureReason::NUMERICAL_FAILURE);
}
// Maximize min_v n.(v-center) / |L^T n| over unit normals with
// n.(v-seed_i) >= clearance. Offset is free, including negative support.
// Within each cell support sector the objective is a linear form divided by
// an ellipsoidal norm. Its only stationary directions are +/- Q^-1(v-center).
// All other maxima are on a sector or seed-feasibility boundary. Enumerating
// these finitely many directions is complete in 2D; no angular sampling or
// optimizer status is used as a geometric feasibility certificate.
template<class Obstacle>
H separate(const Obstacle& cell,const V&seed,const V&other,const V&center,const M&L,const C::Config&cfg,Clock::time_point end,C::Diagnostics& diag,const Poly& extra = {}) {
    stage(diag,C::FailureStage::OBSTACLE_SEPARATION_SOLVE);
    Poly seeds{seed,other};seeds.insert(seeds.end(),extra.begin(),extra.end());
    deadline(end);
    require(seed.allFinite() && other.allFinite() && center.allFinite() &&
            L.allFinite() && std::abs(L.determinant())>0,
            C::FailureReason::NUMERICAL_FAILURE);
    const M inverse=(L*L.transpose()).inverse();
    require(inverse.allFinite(),C::FailureReason::NUMERICAL_FAILURE);
    std::vector<V> candidates;
    auto add=[&](const V& n) {
        if(n.allFinite() && n.norm()>0) candidates.push_back(n.normalized());
    };
    for(size_t i=0;i<cell.size();++i) {
        require(cell[i].allFinite(),C::FailureReason::NUMERICAL_FAILURE);
        const V stationary=inverse*(cell[i]-center);
        add(stationary); add(-stationary);
        for(size_t j=0;j<i;++j) {
            const V d=cell[i]-cell[j]; const V tangent(-d.y(),d.x());
            add(tangent); add(-tangent);
        }
        for(const V& p : seeds) {
            const V d=cell[i]-p; const double distance=d.norm();
            if(distance<cfg.clearance) continue;
            const V axis=d/distance, tangent(-axis.y(),axis.x());
            const double cosine=cfg.clearance/distance;
            const double sine=std::sqrt(std::max(0.,(1.-cosine)*(1.+cosine)));
            add(cosine*axis+sine*tangent); add(cosine*axis-sine*tangent);
        }
    }
    double best=-std::numeric_limits<double>::infinity(); H result;
    bool found=false;
    for(const V& n:candidates) {
        deadline(end);
        double support=std::numeric_limits<double>::infinity();
        for(const V& v:cell) support=std::min(support,n.dot(v));
        const double b=support-cfg.clearance;
        // Independent normalized metric endpoint certificate (unchanged).
        bool feasible=true;for(const auto& p:seeds)feasible=feasible && n.dot(p)<=b+1e-9;
        if(!feasible)continue;
        const double denominator=(L.transpose()*n).norm();
        require(std::isfinite(denominator) && denominator>0,C::FailureReason::NUMERICAL_FAILURE);
        const double value=(support-n.dot(center))/denominator;
        require(std::isfinite(value),C::FailureReason::NUMERICAL_FAILURE);
        if(!found || value>best) { found=true; best=value; result={n,b}; }
    }
    require(found,C::FailureReason::REFERENCE_OCCUPIED);
    diag.stage=C::FailureStage::OUTPUT_CERTIFICATE;
    diag.constraint_violation_valid=true;
    diag.max_constraint_violation=0.;
    for(const auto& p:seeds)diag.max_constraint_violation=std::max(diag.max_constraint_violation,result.normal.dot(p)-result.offset);
    require(result.normal.allFinite() && std::isfinite(result.offset),C::FailureReason::OUTPUT_CERTIFICATE);
    for(const V& v:cell) require(result.normal.dot(v)-result.offset>=cfg.clearance-1e-7,
                                C::FailureReason::OUTPUT_CERTIFICATE);
    return result;
}
void certifyMvie(std::vector<H>& hs,const std::vector<double>& x,V& center,M& L) {
    for(double value:x)require(std::isfinite(value),C::FailureReason::OUTPUT_CERTIFICATE);
    // Retain the optimizer's positive-diagonal bounds explicitly, including
    // when roundoff returned a candidate rather than a successful solve.
    require(x[2]>=1e-7 && x[4]>=1e-7,C::FailureReason::OUTPUT_CERTIFICATE);
    std::vector<double> unused;
    for(auto&h:hs)require(ellipseConstraint(x,unused,&h)<=1e-7,C::FailureReason::OUTPUT_CERTIFICATE);
    center=V(x[0],x[1]);L<<x[2],0.,x[3],x[4]; double scale=1.;
    for(auto&h:hs)scale=std::min(scale,slack(h,center)/(L.transpose()*h.normal).norm());
    require(scale>0,C::FailureReason::OUTPUT_CERTIFICATE);L*=scale*(1.-1e-8);
}
void mvie(std::vector<H>&hs,V&center,M&L,const C::Config&cfg,Clock::time_point end,C::Diagnostics& diag) {
    stage(diag,C::FailureStage::MVIE_INIT_SLACK);
    double minimum=std::numeric_limits<double>::infinity(); bool finite=true;
    for(const auto& h:hs) { const double s=slack(h,center); finite=finite&&std::isfinite(s); minimum=std::min(minimum,s); }
    if(finite&&!hs.empty()) { diag.min_slack=minimum; diag.min_slack_valid=true; }
    double scale=1.;
    for(auto&h:hs) { const double s=slack(h,center); require(s>0,C::FailureReason::NUMERICAL_FAILURE);
        scale=std::min(scale,.9*s/(L.transpose()*h.normal).norm()); }
    L*=scale; std::vector<double>x{center.x(),center.y(),L(0,0),L(1,0),L(1,1)};
    nlopt::opt opt(nlopt::LD_SLSQP,5); Objective d{end}; opt.set_min_objective(objective,&d);
    const double inf=std::numeric_limits<double>::infinity(); opt.set_lower_bounds({-inf,-inf,1e-7,-inf,1e-7});
    for(auto&h:hs)opt.add_inequality_constraint(ellipseConstraint,&h,1e-9);
    opt.set_maxeval(cfg.optimizer_iterations);opt.set_ftol_abs(1e-9);opt.set_xtol_rel(1e-9);
    diag.stage=C::FailureStage::MVIE_SOLVE;
    try { solve(opt,x,end,diag,true); }
    catch(const Failure&) { measureConstraints(hs,x,ellipseConstraint,diag); throw; }
    measureConstraints(hs,x,ellipseConstraint,diag);
    diag.stage=C::FailureStage::OUTPUT_CERTIFICATE;
    certifyMvie(hs,x,center,L);
}
C::Segment inflate(const C::Grid&grid,const V&begin,const V&finish,const C::Config&cfg,Clock::time_point end,C::Diagnostics& diag,
                   const std::vector<Poly>& dynamic = {},const Poly& extra_world = {}) {
    diag=C::Diagnostics(); diag.stage=C::FailureStage::REGION_INIT;
    // Midpoint-local coordinates protect both endpoints of this original-edge seed.
    const V seed=(begin+finish)*.5, a_seed=begin-seed, b_seed=finish-seed;
    Poly protected_points;
    for(const auto& p:extra_world)protected_points.push_back(p-seed);
    const V lo=(grid.origin-seed).cwiseMax(V::Constant(-cfg.local_radius));
    const V hi=(grid.origin+grid.resolution*V(grid.width,grid.height)-seed).cwiseMin(V::Constant(cfg.local_radius));
    std::vector<H> bounds{{V(1,0),hi.x()-cfg.clearance},{V(-1,0),-lo.x()-cfg.clearance},
                         {V(0,1),hi.y()-cfg.clearance},{V(0,-1),-lo.y()-cfg.clearance}};
    for(auto&h:bounds) {
        require(h.offset>0 && slack(h,a_seed)>=0 && slack(h,b_seed)>=0,C::FailureReason::REFERENCE_OCCUPIED);
        for(const auto& p:protected_points)require(slack(h,p)>=0,C::FailureReason::REFERENCE_OCCUPIED);
    }
    std::vector<Cell> cells;
    for(int y=0;y<grid.height;++y) { deadline(end); for(int x=0;x<grid.width;++x) {
        if(!grid.blocked[y*grid.width+x])continue;
        V a=grid.origin-seed+grid.resolution*V(x,y), z=a+V::Constant(grid.resolution);
        if((z.array()<lo.array()).any() || (a.array()>hi.array()).any())continue;
        require(!((a.array()<=cfg.clearance).all()&&(z.array()>=-cfg.clearance).all()),C::FailureReason::REFERENCE_OCCUPIED);
        cells.push_back({a,V(z.x(),a.y()),z,V(a.x(),z.y())});
    }}
    std::vector<Poly> polygons;
    for(const auto& world:dynamic) {
        Poly local;for(const auto& p:world)local.push_back(p-seed);
        polygons.push_back(std::move(local));
    }
    V center=V::Zero(); M L=M::Identity()*.05; std::vector<H> hs;
    for(int it=0;it<cfg.iterations;++it) {
        diag.outer_iteration=it;
        hs=bounds; std::vector<size_t> remaining; for(size_t i=0;i<cells.size();++i)remaining.push_back(i);
        while(!remaining.empty()) {
            deadline(end); double best=std::numeric_limits<double>::infinity(); size_t id=remaining[0]; const M inv=L.inverse();
            for(size_t i:remaining)for(auto&v:cells[i]) { double d=(inv*(v-center)).norm();if(d<best){best=d;id=i;} }
            H h=separate(cells[id],a_seed,b_seed,center,L,cfg,end,diag,protected_points);hs.push_back(h);
            const auto old=remaining.size();
            remaining.erase(std::remove_if(remaining.begin(),remaining.end(),[&](size_t i){
                double gap=std::numeric_limits<double>::infinity();for(auto&v:cells[i])gap=std::min(gap,-slack(h,v));
                return gap>=cfg.clearance-1e-8;
            }),remaining.end());
            require(remaining.size()<old,C::FailureReason::NO_PROGRESS);
        }
        for(const auto& polygon:polygons) {
            deadline(end);
            bool excluded=false;
            for(const auto& h:hs) {
                double gap=std::numeric_limits<double>::infinity();
                for(const auto& p:polygon)gap=std::min(gap,-slack(h,p));
                excluded=excluded || gap>=cfg.clearance-1e-8;
            }
            if(!excluded) {
                try {hs.push_back(separate(polygon,a_seed,b_seed,center,L,cfg,end,diag,protected_points));}
                catch(const Failure& f) {
                    if(f.reason==C::FailureReason::REFERENCE_OCCUPIED)throw Failure{C::FailureReason::DYNAMIC_REFERENCE_BLOCKED};
                    throw;
                }
            }
        }
        mvie(hs,center,L,cfg,end,diag);
    }
    diag.stage=C::FailureStage::OUTPUT_CERTIFICATE;
    diag.min_slack_valid=diag.constraint_violation_valid=false;
    diag.min_slack=diag.max_constraint_violation=std::numeric_limits<double>::quiet_NaN();
    double minimum=std::numeric_limits<double>::infinity();
    double worst=0.; bool finite=true;
    for(const auto& h:hs) {
        const double seed_slack=std::min(slack(h,a_seed),slack(h,b_seed));
        const double ellipse_slack=slack(h,center)-(L.transpose()*h.normal).norm();
        finite=finite&&std::isfinite(seed_slack)&&std::isfinite(ellipse_slack);
        minimum=std::min(minimum,std::min(seed_slack,ellipse_slack));
        worst=std::max(worst,-ellipse_slack);
    }
    if(finite&&!hs.empty()) {
        diag.min_slack=minimum;diag.min_slack_valid=true;
        diag.max_constraint_violation=worst;diag.constraint_violation_valid=true;
    }
    Poly v=vertices(hs);require(C::polygonArea(v)>=1e-8,C::FailureReason::OUTPUT_CERTIFICATE);
    for(auto&h:hs) {
        require(slack(h,a_seed)>=-1e-8 && slack(h,b_seed)>=-1e-8,C::FailureReason::OUTPUT_CERTIFICATE);
        for(const auto& p:protected_points)require(slack(h,p)>=-1e-8,C::FailureReason::OUTPUT_CERTIFICATE);
        require(slack(h,center)-(L.transpose()*h.normal).norm()>=-1e-7,C::FailureReason::OUTPUT_CERTIFICATE);
    }
    for(auto&h:bounds)for(auto&p:v)require(slack(h,p)>=-1e-7,C::FailureReason::OUTPUT_CERTIFICATE);
    for(auto&cell:cells) {
        bool separated=false;for(auto&h:hs) { double gap=std::numeric_limits<double>::infinity();
            for(auto&p:cell) { gap=std::min(gap,-slack(h,p)); }
            separated=separated||gap>=cfg.clearance-1e-7; }
        require(separated,C::FailureReason::OUTPUT_CERTIFICATE);
    }
    for(const auto& polygon:polygons) {
        deadline(end);bool excluded=false;
        for(const auto& h:hs) {
            double gap=std::numeric_limits<double>::infinity();
            for(const auto& p:polygon)gap=std::min(gap,-slack(h,p));
            excluded=excluded || gap>=cfg.clearance-1e-7;
        }
        require(excluded,C::FailureReason::OUTPUT_CERTIFICATE);
    }
    C::Segment r;r.center=center+seed;r.vertices=v;for(auto&p:r.vertices)p+=seed;
    for(auto&h:hs) { h.offset+=h.normal.dot(seed); }
    r.halfspaces=hs;return r;
}
std::pair<double,double> overlap(const C::Segment&a,const C::Segment&b) {
    // Rebase intersection as well: area and line solves remain local.
    std::vector<H> hs=a.halfspaces;hs.insert(hs.end(),b.halfspaces.begin(),b.halfspaces.end());
    for(auto&h:hs)h.offset-=h.normal.dot(a.center);
    try {
        // 1e-6 m is 100 times the vertex feasibility tolerance (1e-8 m).
        // A strictly verified witness disk, not a physical footprint requirement.
        constexpr double interior=1e-6;
        double ar=C::polygonArea(vertices(hs));Poly inner=vertices(hs,2*interior);V c=V::Zero();for(auto&p:inner)c+=p;c/=inner.size();
        double depth=std::numeric_limits<double>::infinity();for(auto&h:hs)depth=std::min(depth,slack(h,c));
        require(std::isfinite(ar) && ar>0 && depth>=interior,C::FailureReason::NO_OVERLAP);return {ar,depth};
    }catch(const Failure&){throw Failure{C::FailureReason::NO_OVERLAP};}
}
// Clip original edges, never chords between distant path points. Intervals are
// closed and merged without a gap tolerance; only the existing 1e-8 m plane
// certificate tolerance is used. s0/s1 bound the test, not evidence of coverage.
bool coversPath(const Poly& path, const std::vector<double>& arc,
                const std::vector<const C::Segment*>& regions,
                double begin, double finish, Clock::time_point end) {
    for(size_t e=0;e+1<path.size();++e) {
        deadline(end);
        if(arc[e+1]<begin || arc[e]>finish)continue;
        const double length=arc[e+1]-arc[e];
        const double lo=std::max(0.,(begin-arc[e])/length);
        const double hi=std::min(1.,(finish-arc[e])/length);
        std::vector<std::pair<double,double>> intervals;
        for(const auto* r:regions) {
            deadline(end);
            double a=lo,b=hi;
            const V p=path[e]-r->center,d=path[e+1]-path[e];
            for(const auto& h:r->halfspaces) {
                const double room=(h.offset-h.normal.dot(r->center))-h.normal.dot(p)+1e-8;
                const double slope=h.normal.dot(d);
                if(slope>0.)b=std::min(b,room/slope);
                else if(slope<0.)a=std::max(a,room/slope);
                else if(room<0.) {a=1.;b=0.;break;}
            }
            if(a<=b)intervals.emplace_back(a,b);
        }
        std::sort(intervals.begin(),intervals.end());
        double covered=lo;
        bool found=false;
        for(const auto& interval:intervals) {
            if(interval.first>covered)break;
            covered=std::max(covered,interval.second);found=true;
        }
        if(!found || covered<hi)return false;
    }
    return true;
}

// GCOPTER shortCut's backward, earliest-predecessor selection, strengthened
// with original-path coverage and the same positive-interior join certificate.
// Retain endpoint regions and their original protected-seed s0/s1 metadata.
void pruneRegions(std::vector<C::Segment>& regions, const Poly& path,
                  const std::vector<double>& arc, Clock::time_point end,
                  C::Diagnostics& diagnostics) {
    deadline(end);
    std::vector<size_t> keep{regions.size()-1};
    for(size_t i=regions.size()-1;i>0;) {
        size_t selected=i-1;
        for(size_t j=0;j+1<i;++j) {
            deadline(end);
            stage(diagnostics,C::FailureStage::OVERLAP);
            try { overlap(regions[j],regions[i]); }
            catch(const Failure& f) {if(f.reason!=C::FailureReason::NO_OVERLAP)throw;continue;}
            stage(diagnostics,C::FailureStage::COVERAGE);
            if(coversPath(path,arc,{&regions[j],&regions[i]},regions[j].s0,regions[i].s1,end)) {
                selected=j;break;
            }
        }
        keep.push_back(selected);i=selected;
    }
    std::vector<C::Segment> retained;
    for(auto it=keep.rbegin();it!=keep.rend();++it)retained.push_back(std::move(regions[*it]));
    regions=std::move(retained);
    stage(diagnostics,C::FailureStage::COVERAGE);
    std::vector<const C::Segment*> refs;
    for(const auto& r:regions)refs.push_back(&r);
    require(coversPath(path,arc,refs,0.,arc.back(),end),C::FailureReason::OUTPUT_CERTIFICATE);
    deadline(end);
}
}
bool ConvexCorridor::contains(const Segment&s,const V&p,double tol) {
    if(!p.allFinite()||s.halfspaces.size()<3)return false;
    for(auto&h:s.halfspaces)if(slack(h,p)<-tol)return false;
    return true;
}
double ConvexCorridor::clearance(const Segment& s, const V& p) {
    const double infinity = std::numeric_limits<double>::infinity();
    if (!s.static_feasible || s.halfspaces.size() < 3 || !p.allFinite()) return -infinity;
    double minimum = infinity;
    for (const auto& h : s.halfspaces) {
        const double gap = slack(h, p);
        if (!std::isfinite(gap)) return -infinity;
        minimum = std::min(minimum, gap);
    }
    return minimum;
}

std::vector<C::BoundaryEdge> ConvexCorridor::unionBoundary(const std::vector<Segment>& regions) {
    constexpr double tolerance = 1e-8;
    std::vector<BoundaryEdge> boundary;
    std::vector<std::pair<double, double>> covered;
    for (const auto& region : regions) {
        Poly polygon;
        try {
            // Use the same halfspaces in live plans and serialized replay.
            polygon = vertices(region.halfspaces);
        } catch (const Failure&) {
            return {};
        }
        for (size_t i = 0; i < polygon.size(); ++i) {
            const V a = polygon[i];
            const V edge = polygon[(i+1)%polygon.size()] - a;
            if (edge.squaredNorm() <= tolerance*tolerance) continue;
            const V midpoint = a + .5*edge;
            V outward(edge.y(), -edge.x());
            if (outward.dot(midpoint-region.center) < 0.) outward = -outward;
            covered.clear();
            for (const auto& neighbor : regions) {
                if (&neighbor == &region) continue;
                double lo = 0., hi = 1.;
                // Clip this edge to the neighboring region. A coincident face
                // covers the edge only if the neighbor fills its outward side.
                for (const auto& h : neighbor.halfspaces) {
                    const double room = slack(h, a);
                    const double slope = h.normal.dot(edge);
                    const double eps = tolerance * h.normal.norm();
                    if (std::abs(slope) <= eps) {
                        if (room < -eps || (room <= eps && h.normal.dot(outward) > 0.)) {
                            hi = lo;
                            break;
                        }
                    } else if (slope > 0.) {
                        hi = std::min(hi, room/slope);
                    } else {
                        lo = std::max(lo, room/slope);
                    }
                    if (lo >= hi) break;
                }
                if (lo < hi) covered.emplace_back(lo, hi);
            }
            std::sort(covered.begin(), covered.end());
            auto append = [&](double lo, double hi) {
                if ((hi-lo)*edge.norm() <= tolerance) return;
                const V start = a + lo*edge;
                const V end = a + hi*edge;
                boundary.push_back({start, end, Eigen::AlignedBox<double, 2>(start.cwiseMin(end), start.cwiseMax(end))});
            };
            double uncovered = 0.;
            for (const auto& interval : covered) {
                append(uncovered, interval.first);
                uncovered = std::max(uncovered, interval.second);
            }
            append(uncovered, 1.);
        }
    }
    return boundary;
}

namespace {
double squaredPointSegmentDistance(const V& p, const V& start, const V& edge, double edge_squared) {
    const V delta = p-start;
    const double t = std::max(0., std::min(1., delta.dot(edge)/edge_squared));
    return (delta-t*edge).squaredNorm();
}

Eigen::AlignedBox<double, 2> footprintBounds(const V& position, const Poly& relative) {
    Eigen::AlignedBox<double, 2> bounds;
    for (const auto& v : relative) bounds.extend(v + position);
    return bounds;
}

bool intersectsFootprint(const Poly& relative, const V& start, const V& edge, double inset) {
    // Clip a segment to the filled CCW polygon. A small inset distinguishes
    // a boundary that cuts through the footprint from a tangential contact.
    double lo = 0., hi = 1.;
    for (size_t i = 0; i < relative.size(); ++i) {
        const V& vertex = relative[i];
        const V side = relative[(i+1)%relative.size()]-vertex;
        const V delta = start-vertex;
        double room = side.x()*delta.y() - side.y()*delta.x();
        if (inset > 0.) room -= inset*side.norm();
        const double slope = side.x()*edge.y() - side.y()*edge.x();
        if (slope > 0.) lo = std::max(lo, -room/slope);
        else if (slope < 0.) hi = std::min(hi, -room/slope);
        else if (room < 0.) return false;
        if (lo > hi) return false;
    }
    return true;
}
}

double ConvexCorridor::squaredDistanceToBoundary(const std::vector<BoundaryEdge>& boundary, const V& p) {
    double best = std::numeric_limits<double>::infinity();
    for (const auto& segment : boundary) {
        if (segment.bounds.squaredExteriorDistance(p) >= best) continue;
        const V edge = segment.b-segment.a;
        best = std::min(best,squaredPointSegmentDistance(p,segment.a,edge,edge.squaredNorm()));
    }
    return best;
}

bool ConvexCorridor::containsFootprintInUnion(const std::vector<Segment>& regions,
    const std::vector<BoundaryEdge>& boundary, const V& position, const Polygon& relative) {
    if (relative.size()<3 || boundary.empty() || !position.allFinite()) return false;
    // The footprint contains its origin. From that interior point it cannot
    // reach the exterior without an exposed union edge entering the footprint.
    if (!std::any_of(regions.begin(),regions.end(),[&](const Segment& region){return contains(region,position,1e-8);}))
        return false;
    const auto bounds = footprintBounds(position,relative);
    for (const auto& segment : boundary)
        if (bounds.intersects(segment.bounds) &&
            intersectsFootprint(relative,segment.a-position,segment.b-segment.a,1e-8)) return false;
    return true;
}

double ConvexCorridor::footprintClearance(const std::vector<BoundaryEdge>& boundary,
                                         const V& position, const Polygon& relative, double cap) {
    if (relative.empty()) return cap;
    double best = cap*cap;
    const auto bounds = footprintBounds(position,relative);
    for (const auto& segment : boundary) {
        if (bounds.squaredExteriorDistance(segment.bounds) >= best) continue;
        const V a = segment.a-position, b = segment.b-position, edge = b-a;
        const double edge_squared = edge.squaredNorm();
        if (relative.size() > 1 && intersectsFootprint(relative,a,edge,0.)) return 0.;
        for (size_t i = 0; i < relative.size(); ++i) {
            const V& v = relative[i];
            best = std::min(best, squaredPointSegmentDistance(v, a, edge, edge_squared));
            if (relative.size() == 1) break;
            const V side = relative[(i+1)%relative.size()]-v;
            const double side_squared = side.squaredNorm();
            best = std::min(best, squaredPointSegmentDistance(a, v, side, side_squared));
            best = std::min(best, squaredPointSegmentDistance(b, v, side, side_squared));
        }
    }
    return std::sqrt(best);
}
std::vector<Eigen::Vector2d> ConvexCorridor::referencePath(const Poly& route,size_t index,const V& root,double length) {
    if(index>=route.size() || route.size()-index<2 || !root.allFinite() || !std::isfinite(length) || length<0.)return {};
    Poly result{root};double remaining=length>0.?length:std::numeric_limits<double>::infinity();
    const V edge=route[index+1]-route[index];
    if(!edge.allFinite() || edge.squaredNorm()<1e-18)return {};
    const V projection=route[index]+std::max(0.,std::min(1.,(root-route[index]).dot(edge)/edge.squaredNorm()))*edge;
    auto append=[&](const V& p) {
        const V delta=p-result.back();const double distance=delta.norm();
        if(!p.allFinite())return false;
        if(distance<1e-9)return true;
        if(distance>remaining){result.push_back(result.back()+delta*(remaining/distance));remaining=0.;return false;}
        result.push_back(p);remaining-=distance;return remaining>1e-9;
    };
    if(!append(projection))return result;
    for(size_t i=index+1;i<route.size();++i)if(!append(route[i]))break;
    return result;
}
bool ConvexCorridor::containsFootprint(const Segment& s,const V& p,const Poly& relative,double tol) {
    if(!p.allFinite() || relative.empty() || s.halfspaces.size()<3)return false;
    for(const auto& v:relative)if(!v.allFinite())return false;
    for(const auto& h:s.halfspaces)
        if(slack(h,p)-HumanCaneFootprint::support(relative,h.normal)<-tol)return false;
    return true;
}
double ConvexCorridor::violation(const Segment&s,const V&p) {
    if(!p.allFinite()||s.halfspaces.size()<3)return std::numeric_limits<double>::infinity();
    double v=0.;for(auto&h:s.halfspaces)v=std::max(v,-slack(h,p));return v;
}
double ConvexCorridor::polygonArea(const Poly&v) {
    if(v.size()<3)return 0.;
    double a=0.;for(size_t i=0;i<v.size();++i){V p=v[i]-v[0],q=v[(i+1)%v.size()]-v[0];a+=p.x()*q.y()-p.y()*q.x();}return std::abs(a)*.5;
}
const char* ConvexCorridor::failureReasonName(FailureReason r) {
#define NAME(x) case FailureReason::x: return #x
    switch(r){NAME(NONE);NAME(INVALID_INPUT);NAME(REFERENCE_OCCUPIED);NAME(DEGENERATE_PATH);NAME(NO_OVERLAP);NAME(NO_PROGRESS);NAME(NUMERICAL_FAILURE);NAME(OUTPUT_CERTIFICATE);NAME(BUDGET);NAME(UNSUPPORTED_SCALE);NAME(UNSUPPORTED_BACKEND);NAME(DYNAMIC_REFERENCE_BLOCKED);NAME(DYNAMIC_DATA_INVALID);NAME(MAP_CHANGED);}
#undef NAME
    return "UNKNOWN";
}
const char* ConvexCorridor::failureStageName(FailureStage s) {
#define NAME(x) case FailureStage::x: return #x
    switch(s){NAME(NONE);NAME(INPUT);NAME(REGION_INIT);NAME(OBSTACLE_SEPARATION_SOLVE);NAME(MVIE_INIT_SLACK);NAME(MVIE_SOLVE);NAME(OUTPUT_CERTIFICATE);NAME(COVERAGE);NAME(OVERLAP);}
#undef NAME
    return "UNKNOWN";
}
std::string ConvexCorridor::diagnosticsText(const Result& r) {
    const auto& d=r.diagnostics; std::ostringstream ss; ss << std::setprecision(17);
    ss << " stage=" << failureStageName(d.stage) << " outer_iteration=" << d.outer_iteration
       << " solver_status_valid=" << d.solver_status_valid << " solver_status=" << d.solver_status
       << " solver_exception=" << std::quoted(d.solver_exception)
       << " min_slack_valid=" << d.min_slack_valid << " min_slack=";
    if(d.min_slack_valid)ss << d.min_slack; else ss << "NA";
    ss << " constraint_violation_valid=" << d.constraint_violation_valid << " max_constraint_violation=";
    if(d.constraint_violation_valid)ss << d.max_constraint_violation; else ss << "NA";
    return ss.str();
}
ConvexCorridor::Result ConvexCorridor::buildStatic(const Poly&path,const Grid&grid,const std::vector<Poly>& dynamic,
                                                 const V* support_foot) const {
    return build(path,grid,dynamic,false,support_foot);
}
ConvexCorridor::Result ConvexCorridor::buildPrefix(const Poly&path,const Grid&grid,const std::vector<Poly>& dynamic) const {
    return build(path,grid,dynamic,true);
}

bool ConvexCorridor::TimeLayers::allLayersComplete() const {
    if (layers.empty()) return false;
    return std::all_of(layers.begin(), layers.end(),
                       [](const TimeLayer& layer) { return layer.complete; });
}

bool ConvexCorridor::TimeLayers::layer0ContainsFootprint(const V& root, const Polygon& relative) const {
    if (layers.empty() || layers.front().regions.empty() || !root.allFinite()) return false;
    const auto& regs = layers.front().regions;
    if (std::any_of(regs.begin(), regs.end(), [&](const Segment& seg) {
            return containsFootprint(seg, root, relative, 1e-6);
        })) {
        return true;
    }
    if (relative.size() >= 3 &&
        containsFootprintInUnion(regs, unionBoundary(regs), root, relative)) {
        return true;
    }
    return false;
}

ConvexCorridor::Result ConvexCorridor::TimeLayers::spatialUnion() const {
    Result result;
    result.has_dynamic_input = has_dynamic_input;
    const TimeLayer* first_failed_layer = nullptr;
    for (const auto& layer : layers) {
        if (!layer.swept_obstacles.empty()) result.has_dynamic_input = true;
        for (const auto& region : layer.regions) {
            if (region.static_feasible && region.halfspaces.size() >= 3 && region.center.allFinite()) {
                result.segments.push_back(region);
                ++result.generated_regions;
            }
        }
        if (!first_failed_layer && !layer.complete && layer.failure_reason != FailureReason::NONE) {
            first_failed_layer = &layer;
        }
    }
    result.feasible = !result.segments.empty();
    if (result.feasible && reference.size() >= 2) {
        bool prefix_complete = true;
        double covered_length = 0.;
        for (size_t e = 0; e + 1 < reference.size(); ++e) {
            const V d = reference[e + 1] - reference[e];
            const double len = d.norm();
            if (len <= 1e-12) continue;
            std::vector<std::pair<double, double>> intervals;
            intervals.reserve(result.segments.size());
            for (const auto& r : result.segments) {
                double a = 0., b = 1.;
                const V p = reference[e] - r.center;
                for (const auto& h : r.halfspaces) {
                    const double room = (h.offset - h.normal.dot(r.center)) - h.normal.dot(p) + 1e-8;
                    const double slope = h.normal.dot(d);
                    if (slope > 0.) b = std::min(b, room / slope);
                    else if (slope < 0.) a = std::max(a, room / slope);
                    else if (room < 0.) { a = 1.; b = 0.; break; }
                    if (a > b) break;
                }
                if (a <= b) intervals.emplace_back(a, b);
            }
            std::sort(intervals.begin(), intervals.end());
            double covered = 0.;
            bool found = false;
            for (const auto& iv : intervals) {
                if (iv.first > covered + 1e-10) break;
                covered = std::max(covered, iv.second);
                found = true;
            }
            if (!found || covered < 1. - 1e-10) {
                if (found) covered_length += len * std::max(0., std::min(1., covered));
                prefix_complete = false;
                break;
            }
            covered_length += len;
        }
        result.covered_length = covered_length;
        result.complete = prefix_complete;
        if (!prefix_complete) {
            result.truncation_reason = first_failed_layer
                ? first_failed_layer->failure_reason
                : FailureReason::OUTPUT_CERTIFICATE;
        }
    } else if (!result.feasible) {
        if (first_failed_layer) {
            result.failure_reason = first_failed_layer->failure_reason;
            result.failure_s = first_failed_layer->failure_s;
            result.failure_position = first_failed_layer->failure_position;
            result.failure_position_valid = first_failed_layer->failure_position_valid;
            result.diagnostics = first_failed_layer->diagnostics;
        } else {
            result.failure_reason = FailureReason::INVALID_INPUT;
        }
    }
    result.elapsed_seconds = elapsed_seconds;
    return result;
}

ConvexCorridor::TimeLayers ConvexCorridor::buildTimeLayers(const Poly& path, const Grid& grid,
    const std::vector<MovingPolygon>& obstacles, int max_segments, double max_length,
    int prediction_steps, double step_time) const {
    TimeLayers out;
    if(path.size()<2 || max_segments<1 || max_segments>16 || prediction_steps<1 || prediction_steps>32 ||
       !std::isfinite(max_length) || max_length<.001 || max_length>=2.*(cfg_.local_radius-cfg_.clearance) ||
       !std::isfinite(step_time) || step_time<=0. || !std::isfinite(prediction_steps*step_time) ||
       !std::isfinite(cfg_.max_seconds) || cfg_.max_seconds<=0. || !std::isfinite(cfg_.clearance) || cfg_.clearance<=0. ||
       !grid.origin.allFinite() || !std::isfinite(grid.resolution) || grid.resolution<.01 ||
       grid.width<=0 || grid.height<=0 || grid.blocked.size()!=size_t(grid.width)*grid.height ||
       obstacles.size()>kMaxPedestrians || std::any_of(path.begin(),path.end(),[](const V& point){
           return !point.allFinite() || point.cwiseAbs().maxCoeff()>1e4;
       }))return out;
    for(const auto& obstacle:obstacles)
        if(!obstacle.velocity.allFinite() || !(obstacle.velocity.norm()<=10.) || obstacle.hull.size()<3 ||
           obstacle.hull.size()>32 || std::any_of(obstacle.hull.begin(),obstacle.hull.end(),[](const V& point){
               return !point.allFinite() || point.cwiseAbs().maxCoeff()>1e4;
           }))return out;
    out.has_dynamic_input = !obstacles.empty();
    const auto began=Clock::now();
    const auto end=began+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(cfg_.max_seconds));

    auto clear_chord=[&](const V& a,const V& b) {
        // For an axis-aligned cell and a segment, the two map axes and the
        // segment normal suffice. Expand the cell before testing the chord.
        const V mid=.5*(a+b), delta=b-a, normal(-delta.y(),delta.x());
        const V pad=V::Constant(cfg_.clearance+1e-9);
        const V lo=(a.cwiseMin(b)-pad-grid.origin)/grid.resolution;
        const V hi=(a.cwiseMax(b)+pad-grid.origin)/grid.resolution;
        if((lo.array()<0.).any() || (hi.array()>=V(grid.width,grid.height).array()).any())return false;
        const Eigen::Vector2i first=lo.array().floor().cast<int>(),last=hi.array().floor().cast<int>();
        const double extent=(.5*grid.resolution+pad.x())*normal.cwiseAbs().sum();
        for(int y=first.y();y<=last.y();++y)for(int x=first.x();x<=last.x();++x) {
            if(!grid.blocked[size_t(y)*grid.width+x])continue;
            const V center=grid.origin+grid.resolution*V(x+.5,y+.5);
            if(std::abs(normal.dot(center-mid))<=extent)return false;
        }
        for(const auto& obstacle:obstacles) {
            Poly local;
            for(const auto& point:obstacle.hull)local.push_back(point-a);
            Diagnostics diagnostic;
            try {separate(local,V::Zero(),delta,V::Zero(),M::Identity(),cfg_,end,diagnostic);}
            catch(const Failure&) {return false;}
        }
        return true;
    };

    // Greedily join A* vertices with a clear chord, stop at the segment cap,
    // and take the first max_segments from the live pose toward the goal.
    out.reference.push_back(path.front());
    size_t next=1;
    while(next<path.size() && out.reference.size()<=size_t(max_segments) && Clock::now()<end) {
        const V anchor=out.reference.back();
        const size_t first=next;
        V last=anchor;
        while(next<path.size() && Clock::now()<end) {
            const V delta=path[next]-anchor;
            const double length=delta.norm();
            if(length>max_length || !clear_chord(anchor,path[next]))break;
            last=path[next++];
        }
        if((last-anchor).squaredNorm()<1e-16) {
            if(next>=path.size())break;
            const V delta=path[next]-anchor;
            const double length=delta.norm();
            if(length<1e-8) {++next;continue;}
            // Retain an original edge when no shortcut works. FIRI reports
            // whether that seed is blocked in each individual time window.
            last=anchor+delta*std::min(1.,max_length/length);
            if(length<=max_length)++next;
        } else if(next<path.size() && next>first) {
            // A vertex exactly at the cap is preferable to a short final
            // remainder when the next edge crosses the cap.
            const V delta=path[next]-last;
            const V start=last-anchor;
            const double squared=delta.squaredNorm();
            const double dot=start.dot(delta);
            if(squared>1e-16 && (path[next]-anchor).norm()>max_length) {
                const double t=(-dot+std::sqrt(std::max(0.,dot*dot+squared*(max_length*max_length-start.squaredNorm()))))/squared;
                const V clipped=last+std::max(0.,std::min(1.,t))*delta;
                if(clear_chord(anchor,clipped))last=clipped;
            }
        }
        out.reference.push_back(last);
    }

    const size_t segments=out.reference.size()-1;
    if(segments==0) {out.reference.clear();return out;}
    std::vector<double> arc;
    arc.reserve(out.reference.size());
    arc.push_back(0.);
    for(size_t j=0;j<segments;++j)arc.push_back(arc.back()+(out.reference[j+1]-out.reference[j]).norm());
    const double total_length=arc.back();
    if(total_length<=1e-9) {out.reference.clear();return out;}

    auto settings=cfg_;
    settings.adaptive_sampling=false;
    const int layers=std::min(4,prediction_steps);
    for(int index=0;index<layers;++index) {
        // Group whole MPPI steps while preserving the end of the prediction horizon.
        const int first_step=index*prediction_steps/layers;
        const int last_step=(index+1)*prediction_steps/layers;
        TimeLayer layer;
        layer.start=first_step*step_time;
        layer.end=last_step*step_time;
        for(const auto& obstacle:obstacles) {
            Poly points;
            for(const auto& vertex:obstacle.hull) {
                points.push_back(vertex+layer.start*obstacle.velocity);
                points.push_back(vertex+layer.end*obstacle.velocity);
            }
            auto hull=PedestrianPolygon::convexHull(points);
            // Near-collinear vertices from a translation can violate FIRI's
            // strict convexity tolerance. Use an enclosing rectangle in that case.
            bool strict=hull.size()>=3 && hull.size()<=32;
            for(size_t i=0;strict && i<hull.size();++i) {
                const V edge=hull[(i+1)%hull.size()]-hull[i];
                if(edge.norm()<=1e-8) {strict=false;break;}
                for(size_t j=0;j<hull.size();++j)if(j!=i && j!=(i+1)%hull.size()) {
                    const V offset=hull[j]-hull[i];
                    if(edge.x()*offset.y()-edge.y()*offset.x()<=1e-10) {strict=false;break;}
                }
            }
            if(!strict) {
                Eigen::AlignedBox<double,2> bounds;
                for(const auto& point:points)bounds.extend(point);
                const V lo=bounds.min(),hi=bounds.max();
                hull={lo,V(hi.x(),lo.y()),hi,V(lo.x(),hi.y())};
            }
            layer.swept_obstacles.push_back(std::move(hull));
        }

        // Pure adaptive convex coverage per time layer (Na Algorithm 3):
        // start at s=0, inflate at r(s), advance to farthest continuously covered
        // arc length along the common reference polyline, and repeat without
        // endpoint compensation or fixed-segment fallback.
        double pos=0.;
        int count=0;
        double attempt_s=0.;
        V attempt_pos=out.reference.front();
        Diagnostics last_diag;
        try {
            while(pos<total_length-1e-8) {
                deadline(end);
                require(++count<=settings.max_regions,FailureReason::BUDGET);
                const size_t e=std::min(
                    segments-1,
                    static_cast<size_t>(std::upper_bound(arc.begin(),arc.end(),pos)-arc.begin()-1));
                const double edge_len=arc[e+1]-arc[e];
                const V seed=edge_len>1e-12
                    ? (out.reference[e]+(out.reference[e+1]-out.reference[e])*((pos-arc[e])/edge_len)).eval()
                    : out.reference[e];
                attempt_s=pos;
                attempt_pos=seed;
                Poly root;
                if(index==0 && layer.regions.empty() && cfg_.footprint.enabled) {
                    root=HumanCaneFootprint::world(cfg_.footprint,out.reference.front(),cfg_.root_yaw);
                }
                last_diag=Diagnostics();
                Segment reg=inflate(grid,seed,seed,settings,end,last_diag,layer.swept_obstacles,root);
                double finish=pos;
                for(size_t j=e;j<segments;++j) {
                    const V d=out.reference[j+1]-out.reference[j];
                    const double len=arc[j+1]-arc[j];
                    if(len<=1e-12) {finish=arc[j+1];continue;}
                    const double start=std::max(0.,std::min(1.,(finish-arc[j])/len));
                    double hi=1.;
                    for(const auto& h:reg.halfspaces) {
                        const double slope=h.normal.dot(d);
                        const double room=h.offset-h.normal.dot(out.reference[j]);
                        require(room-start*slope>=-1e-7,FailureReason::OUTPUT_CERTIFICATE);
                        if(slope>0.) hi=std::min(hi,room/slope);
                    }
                    if(hi<1.-1e-10) {
                        finish=std::max(finish,arc[j]+len*hi);
                        break;
                    }
                    finish=arc[j+1];
                }
                require(finish>pos+1e-7,FailureReason::NO_PROGRESS);
                reg.s0=pos;
                reg.s1=finish;
                layer.regions.push_back(std::move(reg));
                layer.covered_length=finish;
                pos=finish;
            }
            layer.feasible=!layer.regions.empty();
            layer.complete=layer.feasible && (layer.covered_length>=total_length-1e-8);
            if(layer.complete) {
                layer.failure_reason=FailureReason::NONE;
                layer.failure_position_valid=false;
                layer.diagnostics=Diagnostics();
            }
        } catch(const Failure& f) {
            layer.feasible=!layer.regions.empty();
            layer.complete=false;
            layer.failure_reason=f.reason;
            layer.failure_s=attempt_s;
            layer.failure_position=attempt_pos;
            layer.failure_position_valid=true;
            layer.diagnostics=last_diag;
        }
        out.layers.push_back(std::move(layer));
    }
    out.elapsed_seconds=std::chrono::duration<double>(Clock::now()-began).count();
    return out;
}

ConvexCorridor::Result ConvexCorridor::build(const Poly&path,const Grid&grid,const std::vector<Poly>& dynamic,bool allow_prefix,
                                           const V* support_foot) const {
    Result out;out.has_dynamic_input=!dynamic.empty();out.diagnostics.stage=FailureStage::INPUT;const auto began=Clock::now();const auto&c=cfg_;
    std::vector<double> arc;Clock::time_point end;
    try {
        require(path.size()>=2 && grid.width>0 && grid.height>0 && grid.width<=10000 && grid.height<=10000 &&
                grid.blocked.size()==size_t(grid.width)*size_t(grid.height),FailureReason::INVALID_INPUT);
        require(HumanCaneFootprint::validConfig(c.footprint) && std::isfinite(c.root_yaw),FailureReason::INVALID_INPUT);
        for(double x:{c.local_radius,c.clearance,c.max_segment_length,c.max_seconds,grid.resolution})
            require(std::isfinite(x)&&x>0,FailureReason::INVALID_INPUT);
        require(c.iterations>0&&c.iterations<=100&&c.optimizer_iterations>0&&c.optimizer_iterations<=10000&&c.max_regions>0&&c.max_regions<=1000&&
                c.clearance<c.local_radius && c.max_segment_length<2*(c.local_radius-c.clearance),FailureReason::INVALID_INPUT);
        require(grid.origin.allFinite(),FailureReason::INVALID_INPUT);
        V upper=grid.origin+grid.resolution*V(grid.width,grid.height);
        require(grid.resolution>=.01 && grid.resolution*std::max(grid.width,grid.height)<=100. &&
                grid.origin.cwiseAbs().maxCoeff()<=1e4 && upper.cwiseAbs().maxCoeff()<=1e4 &&
                c.local_radius>=.01&&c.local_radius<=100.&&c.clearance>=1e-4&&c.max_segment_length>=1e-4,
                FailureReason::UNSUPPORTED_SCALE);
        arc.push_back(0.);
        for(size_t i=0;i<path.size();++i){require(path[i].allFinite(),FailureReason::INVALID_INPUT);require(path[i].cwiseAbs().maxCoeff()<=1e4,FailureReason::UNSUPPORTED_SCALE);
            if(i){double d=(path[i]-path[i-1]).norm();require(d>=1e-9,FailureReason::DEGENERATE_PATH);arc.push_back(arc.back()+d);}}
        Poly root;
        if(c.footprint.enabled)root=HumanCaneFootprint::world(c.footprint,path.front(),c.root_yaw);
        if(support_foot) {
            require(support_foot->allFinite(),FailureReason::INVALID_INPUT);
            root.push_back(*support_foot);
        }
        end=began+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(c.max_seconds));
        require(dynamic.size()<=kMaxPedestrians,FailureReason::DYNAMIC_DATA_INVALID);
        for(const auto& polygon:dynamic) {
            require(polygon.size()>=3 && polygon.size()<=32,FailureReason::DYNAMIC_DATA_INVALID);
            for(const auto& p:polygon)require(p.allFinite() && p.cwiseAbs().maxCoeff()<=1e4 &&
                (p-polygon.front()).norm()<=20,FailureReason::DYNAMIC_DATA_INVALID);
            // Strictly convex CCW input: one support plane represents the whole
            // obstacle, never unrelated point-wise separating planes.
            for(size_t i=0;i<polygon.size();++i) {
                const V a=polygon[(i+1)%polygon.size()]-polygon[i];
                require(a.norm()>1e-8,FailureReason::DYNAMIC_DATA_INVALID);
                for(size_t j=0;j<polygon.size();++j) {
                    if(j==i || j==(i+1)%polygon.size())continue;
                    const V b=polygon[j]-polygon[i];
                    require(a.x()*b.y()-a.y()*b.x()>1e-10,FailureReason::DYNAMIC_DATA_INVALID);
                }
            }
        }
        // Check the entire protected local reference before numerical inflation:
        // a later crossing must not be obscured by an earlier MVIE failure.
        for(size_t edge=0;edge+1<path.size() && !dynamic.empty() && !(allow_prefix && c.adaptive_sampling);++edge) {
            out.failure_segment_index=edge;out.failure_s=arc[edge];
            out.failure_position=path[edge];out.failure_position_valid=true;
            Poly protected_points;
            if(edge==0)for(const auto& p:root)protected_points.push_back(p-path.front());
            for(const auto& world:dynamic) {
                Poly local;for(const auto& p:world)local.push_back(p-path[edge]);
                try {separate(local,V::Zero(),path[edge+1]-path[edge],V::Zero(),M::Identity(),c,end,out.diagnostics,protected_points);}
                catch(const Failure& f) {
                    if(f.reason==FailureReason::REFERENCE_OCCUPIED)throw Failure{FailureReason::DYNAMIC_REFERENCE_BLOCKED};
                    throw;
                }
            }
        }
        out.min_overlap_area=out.min_overlap_depth=std::numeric_limits<double>::infinity();
        auto append=[&](Segment r) {
            deadline(end);
            require(out.segments.size()<size_t(c.max_regions),FailureReason::BUDGET);
            if(!out.segments.empty()) {
                stage(out.diagnostics,FailureStage::OVERLAP);
                const auto o=overlap(out.segments.back(),r);
                out.min_overlap_area=std::min(out.min_overlap_area,o.first);
                out.min_overlap_depth=std::min(out.min_overlap_depth,o.second);
            }
            out.segments.push_back(std::move(r));++out.generated_regions;
        };
        if(c.adaptive_sampling) {
            double position=0.;
            while(position<arc.back()) {
                deadline(end);
                require(out.segments.size()<size_t(c.max_regions),FailureReason::BUDGET);
                size_t edge=std::min(path.size()-2,size_t(std::upper_bound(arc.begin(),arc.end(),position)-arc.begin()-1));
                const V delta=path[edge+1]-path[edge];
                const V point=path[edge]+delta*((position-arc[edge])/(arc[edge+1]-arc[edge]));
                // Protect a bounded forward portion of the ORIGINAL polyline,
                // using reference points, not predicted human-cane envelopes.
                // Only the actual current pose belongs to this spatial corridor.
                double seed_finish=std::min(arc.back(),position+std::min(c.max_segment_length,.5*c.local_radius));
                out.failure_s=position;out.failure_position=point;out.failure_position_valid=true;
                out.failure_segment_index=out.generated_regions;
                Segment region;
                // A free bent polyline need not have a free convex hull. Split
                // the protected interval, down to this original straight edge,
                // before rejecting it. Keep the actual root hull at every retry.
                const double minimum_finish=std::min(seed_finish,arc[edge+1]);
                for(;;) {
                    Poly protected_world;
                    for(size_t e=edge;e+1<path.size() && arc[e]<seed_finish;++e) {
                        deadline(end);
                        const V d=path[e+1]-path[e];const double length=arc[e+1]-arc[e];
                        for(double s:{std::max(position,arc[e]),std::min(seed_finish,arc[e+1])})
                            protected_world.push_back(path[e]+d*((s-arc[e])/length));
                    }
                    if(out.segments.empty())
                        protected_world.insert(protected_world.end(),root.begin(),root.end());
                    if(protected_world.size()>2)protected_world=PedestrianPolygon::convexHull(std::move(protected_world));
                    try {region=inflate(grid,point,point,c,end,out.diagnostics,dynamic,protected_world);break;}
                    catch(const Failure& f) {
                        if((f.reason!=FailureReason::REFERENCE_OCCUPIED && f.reason!=FailureReason::DYNAMIC_REFERENCE_BLOCKED &&
                            f.reason!=FailureReason::OUTPUT_CERTIFICATE) ||
                           seed_finish<=minimum_finish+1e-9)throw;
                        seed_finish=std::max(minimum_finish,position+.5*(seed_finish-position));
                    }
                }
                stage(out.diagnostics,FailureStage::COVERAGE);
                double covered=position;
                for(size_t e=edge;e+1<path.size();++e) {
                    const V d=path[e+1]-path[e];const double length=arc[e+1]-arc[e];
                    double a=std::max(0.,(covered-arc[e])/length),b=1.;
                    const double start=a;
                    for(const auto& h:region.halfspaces) {
                        const double room=(h.offset-h.normal.dot(region.center))-h.normal.dot(path[e]-region.center)+1e-8;
                        const double slope=h.normal.dot(d);
                        if(slope>0)b=std::min(b,room/slope);
                        else if(slope<0)a=std::max(a,room/slope);
                        else if(room<0){a=1.;b=0.;break;}
                    }
                    if(a>start || b<start)break;
                    covered=b>=1.?arc[e+1]:arc[e]+length*b;
                    if(b<1.)break;
                }
                require(covered>position+1e-6,FailureReason::NO_PROGRESS);
                region.s0=position;region.s1=covered;
                append(std::move(region));
                if(covered>=arc.back())break;
                position=covered-std::min(.25,.5*(covered-position));
            }
            stage(out.diagnostics,FailureStage::COVERAGE);
            std::vector<const Segment*> refs;for(const auto& r:out.segments)refs.push_back(&r);
            require(coversPath(path,arc,refs,0.,arc.back(),end),FailureReason::OUTPUT_CERTIFICATE);
        } else for(size_t edge=0;edge+1<path.size();++edge) {
            const double length=arc[edge+1]-arc[edge];
            const double count=std::ceil(length/c.max_segment_length);
            require(count<=c.max_regions,FailureReason::BUDGET);
            const int pieces=static_cast<int>(count);
            for(int j=0;j<pieces;++j) {
                deadline(end);
                require(out.segments.size()<size_t(c.max_regions),FailureReason::BUDGET);
                const V a=path[edge]+(path[edge+1]-path[edge])*(double(j)/pieces);
                const V b=j+1==pieces?path[edge+1]:path[edge]+(path[edge+1]-path[edge])*(double(j+1)/pieces);
                out.failure_segment_index=out.segments.size();
                out.failure_s=arc[edge]+length*j/pieces;
                out.failure_position=a;out.failure_position_valid=true;
                Segment r=inflate(grid,a,b,c,end,out.diagnostics,dynamic,edge==0 && j==0 ? root : Poly{});
                r.s0=out.failure_s;r.s1=arc[edge]+length*(j+1)/pieces;
                if(!out.segments.empty()) {
                    bool connected=true;
                    try { overlap(out.segments.back(),r); }
                    catch(const Failure& f) { if(f.reason!=FailureReason::NO_OVERLAP)throw;connected=false; }
                    if(!connected) {
                        require(out.segments.size()+2<=size_t(c.max_regions),FailureReason::BUDGET);
                        Segment connection=inflate(grid,a,a,c,end,out.diagnostics,dynamic);
                        connection.s0=connection.s1=r.s0;
                        append(std::move(connection));
                    }
                }
                append(std::move(r));
            }
        }
        stage(out.diagnostics,FailureStage::COVERAGE);
        if(!c.adaptive_sampling)pruneRegions(out.segments,path,arc,end,out.diagnostics);
        out.min_overlap_area=out.min_overlap_depth=std::numeric_limits<double>::infinity();
        for(size_t i=1;i<out.segments.size();++i) {
            deadline(end);
            stage(out.diagnostics,FailureStage::OVERLAP);
            const auto o=overlap(out.segments[i-1],out.segments[i]);
            out.min_overlap_area=std::min(out.min_overlap_area,o.first);
            out.min_overlap_depth=std::min(out.min_overlap_depth,o.second);
        }
        deadline(end);
        out.feasible=true;out.complete=true;out.covered_length=arc.back();
        require(out.feasible,FailureReason::BUDGET);out.failure_segment_index=-1;out.failure_position_valid=false;
        out.diagnostics=Diagnostics();
        if(out.segments.size()==1)out.min_overlap_area=out.min_overlap_depth=0.;
    }catch(const Failure&f){
        out.failure_reason=f.reason;
        // No prefix on invalid input, expired budget or numerical failure. A
        // geometric suffix failure may retain only independently certified
        // original-path coverage and positive-interior joins from the root.
        if(allow_prefix && c.adaptive_sampling && !out.segments.empty() &&
           (f.reason==FailureReason::REFERENCE_OCCUPIED || f.reason==FailureReason::DYNAMIC_REFERENCE_BLOCKED ||
            f.reason==FailureReason::OUTPUT_CERTIFICATE || f.reason==FailureReason::NO_PROGRESS ||
            f.reason==FailureReason::NO_OVERLAP)) {
            try {
                const double covered=out.segments.back().s1;
                std::vector<const Segment*> refs;for(const auto& r:out.segments)refs.push_back(&r);
                require(covered>1e-6 && coversPath(path,arc,refs,0.,covered,end),FailureReason::OUTPUT_CERTIFICATE);
                out.min_overlap_area=out.min_overlap_depth=std::numeric_limits<double>::infinity();
                for(size_t i=1;i<out.segments.size();++i) {
                    deadline(end);const auto o=overlap(out.segments[i-1],out.segments[i]);
                    out.min_overlap_area=std::min(out.min_overlap_area,o.first);
                    out.min_overlap_depth=std::min(out.min_overlap_depth,o.second);
                }
                deadline(end);out.feasible=true;out.covered_length=covered;
                out.truncation_reason=f.reason;out.failure_reason=FailureReason::NONE;
                if(out.segments.size()==1)out.min_overlap_area=out.min_overlap_depth=0.;
            }catch(const Failure& certificate){out.failure_reason=certificate.reason;out.feasible=false;}
        }
        if(!out.feasible){out.segments.clear();out.complete=false;out.covered_length=0.;out.min_overlap_area=out.min_overlap_depth=0.;}
    }
    out.elapsed_seconds=std::chrono::duration<double>(Clock::now()-began).count();return out;
}
}
