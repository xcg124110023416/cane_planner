#include <path_searching/astar.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace cane_planner {
namespace {
using V = Eigen::Vector2d;
using Poly = std::vector<V>;

// 2D adaptation of SANDO's HGP heat map. Near motion and predicted positions
// are combined per pedestrian, then the hottest obstacle wins at each cell.
bool buildSandoHeatmap(const Astar::GlobalReferenceQuery& query,
                      std::chrono::steady_clock::time_point deadline, std::vector<float>& heat) {
    const auto& grid=query.grid;
    const double wall_radius=.5, tube_radius=.5, max_base_radius=.8;
    heat.assign(grid.blocked.size(),0.f);
    const bool time_atten_active = query.sando_time_attenuation_enable &&
        std::isfinite(query.sando_time_attenuation_v_ref) && query.sando_time_attenuation_v_ref > 0. &&
        std::isfinite(query.sando_time_attenuation_sigma_t) && query.sando_time_attenuation_sigma_t > 0.;
    const double inv_v_ref = time_atten_active ? (1.0 / query.sando_time_attenuation_v_ref) : 0.0;
    const double inv_two_sigma_t2 = time_atten_active ?
        (0.5 / (query.sando_time_attenuation_sigma_t * query.sando_time_attenuation_sigma_t)) : 0.0;
    auto paint=[&](const V& lo,const V& hi,double radius,double strength,std::vector<float>& target,
                   bool apply_time_atten=false,double t_k=0.) {
        const V first=((lo-grid.origin-V::Constant(radius))/grid.resolution).array().floor()
            .matrix().cwiseMax(V::Zero());
        const V last=((hi-grid.origin+V::Constant(radius))/grid.resolution).array().floor()
            .matrix().cwiseMin(V(grid.width-1,grid.height-1));
        if((first.array()>last.array()).any())return true;
        for(int y=int(first.y());y<=int(last.y());++y) {
            if(std::chrono::steady_clock::now()>=deadline)return false;
            for(int x=int(first.x());x<=int(last.x());++x) {
                const size_t index=y*grid.width+x;
                if(grid.blocked[index])continue;
                const V point=grid.origin+grid.resolution*V(x+.5,y+.5);
                const double distance=(lo-point).cwiseMax(point-hi).cwiseMax(V::Zero()).norm();
                const double falloff=std::max(0.,1.-distance/radius);
                if(falloff<=0.)continue;
                double val=strength*falloff*falloff;
                if(apply_time_atten) {
                    const double t_r=(point-query.start).norm()*inv_v_ref;
                    const double dt=t_r-t_k;
                    val*=std::exp(-(dt*dt)*inv_two_sigma_t2);
                }
                target[index]=std::max(target[index],float(val));
            }
        }
        return true;
    };
    for(int y=0;y<grid.height;++y) {
        if(std::chrono::steady_clock::now()>=deadline)return false;
        for(int x=0;x<grid.width;++x) {
            const int i=y*grid.width+x;
            if(!grid.blocked[i])continue;
            const bool boundary=(x>0 && !grid.blocked[i-1]) ||
                (x+1<grid.width && !grid.blocked[i+1]) ||
                (y>0 && !grid.blocked[i-grid.width]) ||
                (y+1<grid.height && !grid.blocked[i+grid.width]);
            if(!boundary)continue;
            const V center=grid.origin+grid.resolution*V(x+.5,y+.5);
            if(!paint(center,center,wall_radius,1.,heat))return false;
        }
    }
    const float pedestrian_weight=std::min(query.sando_pedestrian_heat_weight,
        .5*std::numeric_limits<float>::max());
    if(query.obstacles.empty() || pedestrian_weight==0.f)return true;
    const double horizon=query.prediction_horizon;
    const int samples=std::max(5,int(std::min(9.,std::ceil(horizon/.5)))+1);
    const double decay_time=std::max(.001,.5*horizon);
    std::vector<float> base(heat.size()),tube(heat.size());
    for(size_t k=0;k<query.obstacles.size();++k) {
        V lo=query.obstacles[k].front(),hi=lo;
        for(const auto& p:query.obstacles[k]) {lo=lo.cwiseMin(p);hi=hi.cwiseMax(p);}
        std::fill(base.begin(),base.end(),0.f);
        std::fill(tube.begin(),tube.end(),0.f);
        const double reach=std::min(max_base_radius,.5*(hi-lo).maxCoeff()+.5*horizon);
        if(!paint(lo,hi,reach,.2,base))return false;
        const bool moving_ped = time_atten_active && query.obstacle_velocities[k].squaredNorm() > 1e-12;
        for(int j=0;j<samples;++j) {
            const double t=horizon*j/(samples-1);
            const V shift=query.obstacle_velocities[k]*t;
            if(!paint(lo+shift,hi+shift,tube_radius,std::exp(-t/decay_time),tube,moving_ped,t))return false;
        }
        for(size_t i=0;i<heat.size();++i)
            heat[i]=std::max(heat[i],pedestrian_weight*std::min(2.f,base[i]+tube[i]));
    }
    return true;
}

class GlobalGeometry {
public:
    Poly local;
    std::vector<Poly> obstacles;
    Eigen::Vector2d origin;
    double resolution=0.,margin=0.;
    Eigen::Vector2i size;
    std::vector<uint8_t> blocked;
    std::vector<int> occupancy_prefix;
    std::chrono::steady_clock::time_point deadline;
    struct Support {V axis;double lo,hi;};
    struct Shape {Poly vertices;std::vector<Support> axes;std::vector<std::vector<Support>> obstacle_axes;};
    std::map<double,Shape> shapes;
    using SweepKey=Eigen::Matrix<double,5,1>;
    std::unordered_map<SweepKey,bool,matrix_hash<SweepKey>> certificates;
    bool expired() const {return std::chrono::steady_clock::now()>=deadline;}
    const Shape& shape(double yaw) {
        auto found=shapes.find(yaw);if(found!=shapes.end())return found->second;
        Shape prepared;const Eigen::Rotation2Dd rotate(yaw);
        for(const auto& v:local)prepared.vertices.push_back(rotate*v);
        auto add=[&](V axis) {
            const double n=axis.norm();if(n<1e-10)return;axis/=n;
            Support support{axis,std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};
            for(const auto& v:prepared.vertices){const double d=axis.dot(v);support.lo=std::min(support.lo,d);support.hi=std::max(support.hi,d);}
            prepared.axes.push_back(support);
        };
        add(V(1,0));add(V(0,1));
        for(size_t i=0;i<prepared.vertices.size();++i) {
            const V e=prepared.vertices[(i+1)%prepared.vertices.size()]-prepared.vertices[i];add(V(-e.y(),e.x()));
        }
        for(const auto& obstacle:obstacles) {
            prepared.obstacle_axes.emplace_back();
            auto add_obstacle_axis=[&](V axis) {
                const double n=axis.norm();if(n<1e-10)return;axis/=n;
                double rlo=std::numeric_limits<double>::infinity(),rhi=-rlo,olo=rlo,ohi=rhi;
                for(const auto& v:prepared.vertices){const double x=axis.dot(v);rlo=std::min(rlo,x);rhi=std::max(rhi,x);}
                for(const auto& v:obstacle){const double x=axis.dot(v);olo=std::min(olo,x);ohi=std::max(ohi,x);}
                prepared.obstacle_axes.back().push_back({axis,olo-rhi,ohi-rlo});
            };
            for(const auto& s:prepared.axes)add_obstacle_axis(s.axis);
            for(size_t i=0;i<obstacle.size();++i){const V e=obstacle[(i+1)%obstacle.size()]-obstacle[i];add_obstacle_axis(V(-e.y(),e.x()));}
        }
        return shapes.emplace(yaw,std::move(prepared)).first->second;
    }
    bool obstacleFree(const Shape& shape,const V& a,const V& b) const {
        for(size_t i=0;i<obstacles.size();++i)
            if(!obstacleFree(shape,shape.obstacle_axes[i],obstacles[i],a,b,margin))return false;
        return true;
    }
    bool obstacleFree(const Shape& shape,const std::vector<Support>& axes,const Poly& obstacle,
                      const V& a,const V& b,double clearance) const {
        for(const auto& s:axes) {
            const double da=s.axis.dot(a),db=s.axis.dot(b);
            if(s.lo-std::max(da,db)>clearance+1e-9 || std::min(da,db)-s.hi>clearance+1e-9)return true;
        }
        const V d=b-a;V axis(-d.y(),d.x());const double n=axis.norm();
        if(n<1e-10)return false;
        axis/=n;
        double rlo=std::numeric_limits<double>::infinity(),rhi=-rlo,olo=rlo,ohi=rhi;
        for(const auto& v:shape.vertices){const double x=axis.dot(v);rlo=std::min(rlo,x);rhi=std::max(rhi,x);}
        for(const auto& v:obstacle){const double x=axis.dot(v);olo=std::min(olo,x);ohi=std::max(ohi,x);}
        const double da=axis.dot(a),db=axis.dot(b);
        return olo-(rhi+std::max(da,db))>clearance+1e-9 || rlo+std::min(da,db)-ohi>clearance+1e-9;
    }
    bool cellFree(const Shape& shape,const V& a,const V& b,const V& center) const {
        auto separated=[&](const Support& s) {
            const double r=.5*resolution*s.axis.cwiseAbs().sum();
            const double c=s.axis.dot(center),da=s.axis.dot(a),db=s.axis.dot(b);
            return c-r-(s.hi+std::max(da,db))>margin+1e-9 ||
                s.lo+std::min(da,db)-(c+r)>margin+1e-9;
        };
        for(const auto& axis:shape.axes)if(separated(axis))return true;
        const V d=b-a;V axis(-d.y(),d.x());const double n=axis.norm();
        if(n<1e-10)return false;
        axis/=n;
        Support extra{axis,std::numeric_limits<double>::infinity(),-std::numeric_limits<double>::infinity()};
        for(const auto& v:shape.vertices){const double x=axis.dot(v);extra.lo=std::min(extra.lo,x);extra.hi=std::max(extra.hi,x);}
        return separated(extra);
    }
    bool edge(const V& a,const V& b,double yaw) {
        if(expired())return false;
        SweepKey key;key<<a.x(),a.y(),b.x(),b.y(),yaw;
        const auto found=certificates.find(key);
        if(found!=certificates.end())return found->second;
        const bool free=checkEdge(a,b,yaw);
        certificates.emplace(key,free);return free;
    }
    bool checkEdge(const V& a,const V& b,double yaw) {
        const auto& prepared=shape(yaw);const auto& p=prepared.vertices;
        if(!obstacleFree(prepared,a,b))return false;
        V lo=a.cwiseMin(b),hi=a.cwiseMax(b),slo=p.front(),shi=slo;
        for(const auto& v:p){slo=slo.cwiseMin(v);shi=shi.cwiseMax(v);}
        lo+=slo-V::Constant(margin);hi+=shi+V::Constant(margin);
        const Eigen::Vector2i first=((lo-origin)/resolution).array().floor().cast<int>();
        const Eigen::Vector2i last=((hi-origin)/resolution).array().floor().cast<int>();
        if((first.array()<0).any() || (last.array()>=size.array()).any())return false;
        const int stride=size.x()+1;
        auto count=[&](int x,int y){return occupancy_prefix[y*stride+x];};
        if(count(last.x()+1,last.y()+1)-count(first.x(),last.y()+1)-
           count(last.x()+1,first.y())+count(first.x(),first.y())==0)return true;
        for(int y=first.y();y<=last.y();++y)for(int x=first.x();x<=last.x();++x) {
            if(expired())return false;
            if(!blocked[y*size.x()+x])continue;
            const V cell=origin+resolution*V(x,y);
            if(!cellFree(prepared,a,b,cell+V::Constant(.5*resolution)))return false;
        }
        return true;
    }

};
}

bool Astar::snapshotGlobalReference(GlobalReferenceQuery& q,
    const CollisionDetection::ObservationWindow* observation) const {
    if(!collision_)return false;
    q.lower=origin_;q.upper=map_max_2d_;q.resolution=resolution_;
    q.clearance=corridor_edge_clearance_;q.weight=w_clearance_;q.sigma=clearance_sigma_;
    q.allocate_num=allocate_num_;
    Eigen::Vector2i size;std::string reason;const auto began=std::chrono::steady_clock::now();
    q.observed_cells.setEmpty();
    if(!collision_->getStaticCorridorGrid(q.lower,q.upper,q.grid.origin,q.grid.resolution,
        size,q.grid.blocked,reason,nullptr,observation,&q.observed_cells))return false;
    q.grid.width=size.x();q.grid.height=size.y();
    q.grid_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();
    return true;
}

Astar::RecoveryResult Astar::searchGlobalReference(const V& start,const V& goal,const Poly& obstacle,
    std::chrono::steady_clock::time_point deadline) {
    GlobalReferenceQuery q;q.start=start;q.goal=goal;
    if(!obstacle.empty())q.obstacles.push_back(obstacle);
    if(!snapshotGlobalReference(q))return RecoveryResult();
    auto result=evaluateGlobalReference(q,deadline);result.seconds+=q.grid_seconds;return result;
}

Astar::RecoveryResult Astar::evaluateGlobalReference(const GlobalReferenceQuery& q,
    std::chrono::steady_clock::time_point deadline) {
    RecoveryResult result;const auto began=std::chrono::steady_clock::now();
    const auto& start=q.start;const auto& goal=q.goal;
    const double resolution_=q.resolution,corridor_edge_clearance_=q.clearance;
    const double w_clearance_=q.weight,clearance_sigma_=q.sigma;
    const int allocate_num_=q.allocate_num;
    const auto& origin_=q.lower;const auto& map_max_2d_=q.upper;
    std::vector<float> heat;
    bool heatmap_complete=false;
    auto finish=[&](RecoveryStatus status) {
        result.status=status;result.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();
        if(status!=RecoveryStatus::FOUND)result.path.clear();
        if(q.capture_heatmap && heatmap_complete)result.heatmap=std::move(heat);
        return std::move(result);
    };
    const bool has_forecast=!q.sando_heatmap && q.pedestrian_weight>0. && !q.obstacle_velocities.empty();
    const bool has_heat_forecast=q.sando_heatmap && !q.obstacles.empty();
    if(!start.allFinite() || !goal.allFinite() ||
       q.obstacles.size()>ConvexCorridor::kMaxPedestrians ||
       std::any_of(q.obstacles.begin(),q.obstacles.end(),[](const Poly& p){return !validRecoveryPolygon(p);}) ||
       !std::isfinite(q.pedestrian_weight) || q.pedestrian_weight<0. ||
       (q.sando_heatmap && (!std::isfinite(q.sando_pedestrian_heat_weight) || q.sando_pedestrian_heat_weight<0.)) ||
       (q.sando_heatmap && q.sando_time_attenuation_enable &&
        (!std::isfinite(q.sando_time_attenuation_v_ref) || q.sando_time_attenuation_v_ref<=0. ||
         !std::isfinite(q.sando_time_attenuation_sigma_t) || q.sando_time_attenuation_sigma_t<=0.)) ||
       ((has_forecast || has_heat_forecast) && (q.obstacle_velocities.size()!=q.obstacles.size() ||
        (has_forecast && (!std::isfinite(q.reference_speed) || q.reference_speed<=0.)) ||
        !std::isfinite(q.prediction_horizon) || q.prediction_horizon<=0. ||
        std::any_of(q.obstacle_velocities.begin(),q.obstacle_velocities.end(),
                    [](const V& v){return !v.allFinite();}))) ||
       allocate_num_<2 || !std::isfinite(resolution_) || resolution_<.01 ||
       !origin_.allFinite() || !map_max_2d_.allFinite() || (map_max_2d_.array()<=origin_.array()).any() ||
       !std::isfinite(corridor_edge_clearance_) || corridor_edge_clearance_<0 ||
       !std::isfinite(w_clearance_) || w_clearance_<0 || !std::isfinite(clearance_sigma_) || clearance_sigma_<=0 ||
       !q.grid.origin.allFinite() || !std::isfinite(q.grid.resolution) || q.grid.resolution<.01 ||
       q.grid.width<=0 || q.grid.height<=0 || int64_t(q.grid.width)*q.grid.height>1000000 ||
       q.grid.blocked.size()!=size_t(q.grid.width)*q.grid.height)
        return finish(RecoveryStatus::INVALID_INPUT);
    const bool predict=has_forecast && std::any_of(q.obstacle_velocities.begin(),q.obstacle_velocities.end(),
                                                  [](const V& v){return !v.isZero(0.);});
    // Search a point reference. Future pedestrian hulls affect ranking only.
    GlobalGeometry geometry;geometry.local={V::Zero()};
    geometry.obstacles=q.obstacles;geometry.deadline=deadline;
    geometry.margin=corridor_edge_clearance_+resolution_; // routing room for the point reference
    // Search every selected-map bin, independent of any previous route/window.
    const V lower=origin_,upper=map_max_2d_;
    if((start.array()<lower.array()).any() || (start.array()>=upper.array()).any() ||
       (goal.array()<lower.array()).any() || (goal.array()>=upper.array()).any())return finish(RecoveryStatus::INVALID_INPUT);
    if(geometry.expired())return finish(RecoveryStatus::TIMEOUT);
    geometry.origin=q.grid.origin;geometry.resolution=q.grid.resolution;
    geometry.size=Eigen::Vector2i(q.grid.width,q.grid.height);geometry.blocked=q.grid.blocked;
    result.profile.grid_calls=1;result.profile.grid_seconds=q.grid_seconds;
    geometry.occupancy_prefix.assign((geometry.size.x()+1)*(geometry.size.y()+1),0);
    for(int y=0;y<geometry.size.y();++y) {
        if(geometry.expired())return finish(RecoveryStatus::TIMEOUT);
        int row=0;const int stride=geometry.size.x()+1;
        for(int x=0;x<geometry.size.x();++x) {
            row+=geometry.blocked[y*geometry.size.x()+x]!=0;
            geometry.occupancy_prefix[(y+1)*stride+x+1]=geometry.occupancy_prefix[y*stride+x+1]+row;
        }
    }
    CorridorDistanceField field;
    if(q.sando_heatmap) {
        const auto heat_started=std::chrono::steady_clock::now();
        if(!buildSandoHeatmap(q,deadline,heat))return finish(RecoveryStatus::TIMEOUT);
        result.profile.heatmap_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-heat_started).count();
        heatmap_complete=true;
    } else if(w_clearance_>0 && !field.build(geometry.origin,geometry.resolution,geometry.size,geometry.blocked)) {
        return finish(RecoveryStatus::NO_PATH);
    }
    if(!geometry.edge(start,start,0.))return finish(geometry.expired()?RecoveryStatus::TIMEOUT:RecoveryStatus::NO_PATH);

    struct State {Eigen::Vector2i key;V position;double g,length;int parent;};
    struct Open {
        double f,h;
        int x,y;
        bool goal;
        int state;
        bool operator<(const Open& b) const {
            if(f!=b.f) return f>b.f;
            if(h!=b.h) return h>b.h;
            if(x!=b.x) return x>b.x;
            if(y!=b.y) return y>b.y;
            if(goal!=b.goal) return !goal;
            return state>b.state;
        }
    };
    std::vector<State> states;states.reserve(std::min(allocate_num_,100000));
    std::unordered_map<Eigen::Vector2i,int,matrix_hash<Eigen::Vector2i>> indices;
    std::priority_queue<Open> open;
    const double start_h=(goal-start).norm();
    states.push_back({{0,0},start,0.,0.,-1});indices.emplace(states[0].key,0);
    open.push({start_h,start_h,0,0,false,0});
    const auto& point_shape=geometry.shape(0.);
    auto edge_cost=[&](const State& from,const V& b,double length) {
        ++result.profile.soft_calls;const auto start=std::chrono::steady_clock::now();
        if(q.sando_heatmap) {
            const Eigen::Vector2i index=((b-geometry.origin)/geometry.resolution).array().floor().cast<int>();
            const double cost=length+10.*resolution_*heat[index.y()*geometry.size.x()+index.x()];
            result.profile.soft_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
            return cost;
        }
        const V& a=from.position;
        double penalty=0.;
        if(w_clearance_>0) {
            const double step=std::min(.02,std::min(.5*geometry.resolution,clearance_sigma_/16.));
            const int count=std::max(1,int(std::ceil(length/step)));
            for(int i=0;i<count;++i) {
                if(geometry.expired())return std::numeric_limits<double>::infinity();
                const double distance=field.distance(a+(double(i)+.5)/count*(b-a));
                const double t=std::max(0.,1.-std::max(0.,distance-geometry.margin)/clearance_sigma_);
                penalty+=t*t/count;
            }
        }
        double pedestrian_cost=0.;
        if(predict && length>0.) {
            const double t0=from.length/q.reference_speed;
            const double t1=std::min(q.prediction_horizon,t0+length/q.reference_speed);
            if(t0<t1) {
                const V end=a+(b-a)*std::min(1.,(t1-t0)*q.reference_speed/length);
                for(size_t i=0;i<q.obstacle_velocities.size();++i) {
                    const V& velocity=q.obstacle_velocities[i];
                    if(velocity.isZero(0.) || q.obstacles[i].empty())continue;
                    // In the pedestrian's moving frame this is a segment against
                    // a fixed hull. The test covers times between the endpoints.
                    if(!geometry.obstacleFree(point_shape,point_shape.obstacle_axes[i],q.obstacles[i],
                                              a-velocity*t0,end-velocity*t1,0.)) {
                        pedestrian_cost=q.pedestrian_weight*length;
                        break;
                    }
                }
            }
        }
        result.profile.soft_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        return length*(1.+w_clearance_*penalty)+pedestrian_cost;
    };
    auto transition=[&](const State& s,const V& p) {
        ++result.profile.hard_calls;const auto start=std::chrono::steady_clock::now();
        const bool free=geometry.edge(s.position,p,0.);
        result.profile.hard_seconds+=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return free;
    };
    int reached=-1;
    while(!open.empty() && !geometry.expired()) {
        const auto top=open.top();open.pop();
        if(top.goal) {reached=top.state;break;}
        const State current=states[top.state];
        if(indices.at(current.key)!=top.state)continue;
        ++result.profile.expanded;
        const double goal_length=(goal-current.position).norm();
        if(goal_length<=1.5*resolution_ && transition(current,goal)) {
            if((!predict && !q.sando_heatmap) || goal_length==0.) {reached=top.state;break;}
            const double cost=current.g+edge_cost(current,goal,goal_length);
            if(std::isfinite(cost))open.push({cost,0.,current.key.x(),current.key.y(),true,top.state});
        }
        for(int direction=0;direction<8;++direction) {
            static const std::array<Eigen::Vector2i,8> offsets{{{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1},{0,-1},{1,-1}}};
            const Eigen::Vector2i cell=current.key+offsets[direction];
            const V p=start+resolution_*cell.cast<double>();
            if((p.array()<lower.array()).any() || (p.array()>upper.array()).any())continue;
            const Eigen::Vector2i key=cell;auto known=indices.find(key);
            const double length=(p-current.position).norm();
            const double lower_cost=current.g+length;
            if(known!=indices.end() && lower_cost>=states[known->second].g)continue;
            if(!transition(current,p))continue;
            const double cost=current.g+edge_cost(current,p,length);
            if(!std::isfinite(cost) || (known!=indices.end() && cost>=states[known->second].g))continue;
            if(states.size()>=size_t(allocate_num_))return finish(RecoveryStatus::NO_PATH);
            const int index=states.size();
            // Preserve old parents: a descendant's arrival time was computed
            // using that specific path, even if its parent cell is reached again.
            states.push_back({key,p,cost,current.length+length,top.state});
            if(known==indices.end())indices.emplace(key,index);
            else known->second=index;
            const double h=(goal-p).norm();
            open.push({cost+h,h,key.x(),key.y(),false,index});
        }
    }
    if(geometry.expired())return finish(RecoveryStatus::TIMEOUT);
    if(reached<0)return finish(RecoveryStatus::NO_PATH);
    Poly detour;
    for(int i=reached;i>=0;i=states[i].parent)detour.push_back(states[i].position);
    std::reverse(detour.begin(),detour.end());
    if((detour.back()-goal).norm()>1e-9)detour.push_back(goal);
    else detour.back()=goal;
    result.path=std::move(detour);
    return finish(RecoveryStatus::FOUND);
}

bool Astar::evaluatePolylinesOnSnapshot(
    const GlobalReferenceQuery& q,
    const std::vector<Eigen::Vector2d>& old_path,
    const std::vector<Eigen::Vector2d>& new_path,
    PolylineEvaluation& old_eval,
    PolylineEvaluation& new_eval) {
    old_eval = PolylineEvaluation();
    new_eval = PolylineEvaluation();
    if (!q.grid.origin.allFinite() || !std::isfinite(q.grid.resolution) || q.grid.resolution < .01 ||
        q.grid.width <= 0 || q.grid.height <= 0 ||
        q.grid.blocked.size() != size_t(q.grid.width) * q.grid.height)
        return false;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
    std::vector<float> heat;
    if (q.sando_heatmap) {
        if (!buildSandoHeatmap(q, deadline, heat)) return false;
    } else {
        heat.assign(q.grid.blocked.size(), 0.f);
    }

    GlobalGeometry geometry;
    geometry.local = {V::Zero()};
    geometry.obstacles = q.obstacles;
    geometry.deadline = deadline;
    geometry.margin = q.clearance + q.resolution;
    geometry.origin = q.grid.origin;
    geometry.resolution = q.grid.resolution;
    geometry.size = Eigen::Vector2i(q.grid.width, q.grid.height);
    geometry.blocked = q.grid.blocked;
    geometry.occupancy_prefix.assign((geometry.size.x() + 1) * (geometry.size.y() + 1), 0);
    for (int y = 0; y < geometry.size.y(); ++y) {
        int row = 0;
        const int stride = geometry.size.x() + 1;
        for (int x = 0; x < geometry.size.x(); ++x) {
            row += geometry.blocked[y * geometry.size.x() + x] != 0;
            geometry.occupancy_prefix[(y + 1) * stride + x + 1] =
                geometry.occupancy_prefix[y * stride + x + 1] + row;
        }
    }
    const auto& point_shape = geometry.shape(0.);

    auto eval_one = [&](const std::vector<V>& path, PolylineEvaluation& out) {
        if (path.size() < 2) {
            out.valid = false;
            out.feasible = false;
            out.infeasible_reason = "EMPTY";
            return;
        }
        out.valid = true;
        out.feasible = true;
        out.infeasible_reason = "OK";
        constexpr double kSubStep = 0.02;  // Discretization-invariant arc-length quadrature
        bool first_nonzero_seg = true;
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            const V& a = path[i];
            const V& b = path[i + 1];
            const double seg_len = (b - a).norm();
            if (!std::isfinite(seg_len) || seg_len < 1e-9) continue;

            if (out.feasible) {
                if (!geometry.obstacleFree(point_shape, a, b)) {
                    out.feasible = false;
                    out.infeasible_reason = "PED_BOX_BLOCKED";
                } else if (!geometry.edge(a, b, 0.)) {
                    out.feasible = false;
                    out.infeasible_reason = "STATIC_BLOCKED";
                }
            }

            const int n_sub = std::max(1, static_cast<int>(std::ceil(seg_len / kSubStep)));
            const double ds = seg_len / n_sub;
            double seg_heat = 0.;
            for (int m = 0; m < n_sub; ++m) {
                const V mid = a + ((double(m) + 0.5) / n_sub) * (b - a);
                const Eigen::Vector2i idx = ((mid - geometry.origin) / geometry.resolution).array().floor().cast<int>();
                double hval = 0.;
                if (idx.x() >= 0 && idx.x() < geometry.size.x() &&
                    idx.y() >= 0 && idx.y() < geometry.size.y()) {
                    hval = heat[idx.y() * geometry.size.x() + idx.x()];
                }
                // Matches A* edge cost: ds + 10 * res * heat per step of length res => 10 * heat * ds
                seg_heat += 10.0 * hval * ds;
            }
            out.length_cost += seg_len;
            out.heat_cost += seg_heat;
            if (first_nonzero_seg) {
                out.connector_length = seg_len;
                out.connector_heat = seg_heat;
                first_nonzero_seg = false;
            }
        }
        out.total_cost = out.length_cost + out.heat_cost;
    };

    eval_one(old_path, old_eval);
    eval_one(new_path, new_eval);
    return old_eval.valid && new_eval.valid;
}
}
