#ifndef _ASTAR_H_
#define _ASTAR_H_

#include <Eigen/Eigen>
#include <iostream>
#include <map>
#include <string>
#include <unordered_map>
#include <boost/functional/hash.hpp>
#include <queue>
#include <chrono>

#include <ros/console.h>
#include <ros/ros.h>

#include <path_searching/matrix_hash.h>
#include <plan_env/collision_detection.h>
#include <plan_env/corridor_distance_field.h>
#include <path_searching/convex_corridor.h>
// #include <plan_env/edt_environment.h>

using namespace std;
namespace cane_planner
{

#define IN_CLOSE_SET 'a'
#define IN_OPEN_SET 'b'
#define NOT_EXPAND 'c'
#define inf 1 >> 30

  // node 中需要保存的数据
  class Node
  {
  public:
    /* -------------------- */
    Eigen::Vector2i index;
    Eigen::Vector2d position;
    double g_score, f_score;
    Node *parent;
    char node_state;

    double time; // dyn
    int time_idx;

    /* -------------------- */
    Node()
    {
      parent = NULL;
      node_state = NOT_EXPAND;
    }
    ~Node(){};
  };
  typedef Node *NodePtr;

  class NodeComparator0
  {
  public:
    bool operator()(NodePtr node1, NodePtr node2)
    {
      return node1->f_score > node2->f_score;
    }
  };

  //用hash表来存close_set
  class NodeHashTable
  {
  private:
    /* data */
    std::unordered_map<Eigen::Vector2i, NodePtr, matrix_hash<Eigen::Vector2i>> data_2d_;
    std::unordered_map<Eigen::Vector3i, NodePtr, matrix_hash<Eigen::Vector3i>> data_3d_;

  public:
    NodeHashTable(/* args */)
    {
    }
    ~NodeHashTable()
    {
      clear();
    }
    void insert(Eigen::Vector2i idx, NodePtr node)
    {
      data_2d_.insert(make_pair(idx, node));
    }
    void insert(Eigen::Vector2i idx, int time_idx, NodePtr node)
    {
      data_3d_.insert(make_pair(Eigen::Vector3i(idx(0), idx(1), time_idx), node));
    }

    NodePtr find(Eigen::Vector2i idx)
    {
      auto iter = data_2d_.find(idx);
      return iter == data_2d_.end() ? NULL : iter->second;
    }
    NodePtr find(Eigen::Vector2i idx, int time_idx)
    {
      auto iter = data_3d_.find(Eigen::Vector3i(idx(0), idx(1), time_idx));
      return iter == data_3d_.end() ? NULL : iter->second;
    }
    void clear()
    {
      data_2d_.clear();
      data_3d_.clear();
    }
  };

  class Astar
  {
  private:
    friend class AstarEdgeTestAccess;
    /* ---------- main data structure ---------- */
    vector<NodePtr> path_node_pool_;
    int use_node_num_, iter_num_;
    NodeHashTable expanded_nodes_;
    std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator0> open_set_;
    std::vector<NodePtr> path_nodes_;

    /* ---------- record data ---------- */
    // EDTEnvironment::Ptr edt_environment_;
    CollisionDetection::Ptr collision_;
    bool has_path_ = false;

    /* ---------- parameter ---------- */
    /* search */
    double lambda_heu_;
    double horizon_;
    int allocate_num_ = 0;
    double tie_breaker_;
    /* clearance-aware cost */
    double w_clearance_ = 0.0;
    double clearance_sigma_ = 0.8;
    bool use_static_global_map_ = false;
    // Negative disables the planner-3 native-cell contract for legacy callers.
    double corridor_edge_clearance_ = -1.0;
    bool append_goal_ = false;
    Eigen::Vector2d exact_goal_;
    const std::vector<Eigen::Vector2d>* recovery_polygon_ = nullptr; // query-scoped, never map state
    std::chrono::steady_clock::time_point recovery_deadline_;
    struct SearchProfile {
      double hard_seconds=0.,soft_seconds=0.,grid_seconds=0.,heatmap_seconds=0.;
      size_t hard_calls=0,soft_calls=0,grid_calls=0,expanded=0,soft_skipped=0;
    };
    SearchProfile recovery_profile_;
    bool recovery_timed_out_ = false;
    bool recoveryDeadline();
    std::unordered_map<Eigen::Vector2i, CorridorDistanceField, matrix_hash<Eigen::Vector2i>> comfort_fields_;
    double corridorComfortDistance(const Eigen::Vector2d& position);
    bool corridorEdgeFree(const Eigen::Vector2d& a, const Eigen::Vector2d& b);
    double corridorEdgeCost(const Eigen::Vector2d& a, const Eigen::Vector2d& b);
    double corridorHeuristic(const Eigen::Vector2d& a, const Eigen::Vector2d& b) const;
    /* map */
    double resolution_, inv_resolution_, time_resolution_, inv_time_resolution_;
    Eigen::Vector2d origin_, map_size_2d_, map_max_2d_;
    double time_origin_;

    /* helper */
    Eigen::Vector2i posToIndex(Eigen::Vector2d pt);
    void retrievePath(NodePtr end_node);
    // not using
    int timeToIndex(double time);

    /* heuristic function */
    double getDiagHeu(Eigen::Vector2d x1, Eigen::Vector2d x2);
    double getManhHeu(Eigen::Vector2d x1, Eigen::Vector2d x2);
    double getEuclHeu(Eigen::Vector2d x1, Eigen::Vector2d x2);

  public:
    Astar(){};
    ~Astar();

    enum
    {
      REACH_END = 1,
      NO_PATH = 2
    };

    /* main API */
    void setCorridorEdgeClearance(double clearance) { corridor_edge_clearance_ = clearance; comfort_fields_.clear(); }
    void setParam(ros::NodeHandle &nh);
    void init();
    void reset();
    bool search(Eigen::Vector2d start_pt, Eigen::Vector2d end_pt, bool dynamic = false,
               double time_start = -1.0);

    enum class RecoveryStatus { FOUND, NO_PATH, TIMEOUT, INVALID_INPUT, INCOMPLETE_PATH };
    struct RecoveryResult {
      RecoveryStatus status = RecoveryStatus::NO_PATH;
      std::vector<Eigen::Vector2d> path;
      double seconds = 0.;
      SearchProfile profile;
      std::vector<float> heatmap; // optional, in query.grid order
    };
    // Complete value snapshot. Evaluation never reads an Astar or live map.
    struct GlobalReferenceQuery {
      ConvexCorridor::Grid grid;
      Eigen::AlignedBox2i observed_cells; // half-open indices when simulating local observation
      Eigen::Vector2d lower, upper, start, goal;
      std::vector<std::vector<Eigen::Vector2d>> obstacles;
      // Velocities in obstacle order. Polygons are already at the request epoch.
      std::vector<Eigen::Vector2d> obstacle_velocities;
      double pedestrian_weight=0., reference_speed=0., prediction_horizon=0.;
      bool sando_heatmap=false;
      double sando_pedestrian_heat_weight=1.;
      bool sando_time_attenuation_enable=false;
      double sando_time_attenuation_v_ref=1.4;
      double sando_time_attenuation_sigma_t=0.8;
      bool capture_heatmap=false;
      double resolution=.1, clearance=.002, weight=0., sigma=.8;
      int allocate_num=0;
      double grid_seconds=0.;
    };
    bool snapshotGlobalReference(GlobalReferenceQuery&,
        const CollisionDetection::ObservationWindow* observation = nullptr) const;
    static RecoveryResult evaluateGlobalReference(const GlobalReferenceQuery&,
        std::chrono::steady_clock::time_point deadline);
    struct PolylineEvaluation {
      bool valid = false;
      bool feasible = false;
      std::string infeasible_reason = "UNCHECKED";
      double length_cost = 0.;
      double heat_cost = 0.;
      double total_cost = 0.;
      double connector_length = 0.;
      double connector_heat = 0.;
    };
    static bool evaluatePolylinesOnSnapshot(
        const GlobalReferenceQuery& query,
        const std::vector<Eigen::Vector2d>& old_path,
        const std::vector<Eigen::Vector2d>& new_path,
        PolylineEvaluation& old_eval,
        PolylineEvaluation& new_eval);
    // Spatial guidance only: the caller must check the resulting timed trajectory.
    // Full selected-map search from actual CoM to exact goal, with an optional current hull.
    RecoveryResult searchGlobalReference(const Eigen::Vector2d& start, const Eigen::Vector2d& goal,
        const std::vector<Eigen::Vector2d>& obstacle,
        std::chrono::steady_clock::time_point deadline);
    RecoveryResult searchRecovery(const Eigen::Vector2d& start, const Eigen::Vector2d& goal,
        const std::vector<Eigen::Vector2d>& polygon, std::chrono::steady_clock::time_point deadline);
    static bool polygonEdgeFree(const Eigen::Vector2d& a, const Eigen::Vector2d& b,
        const std::vector<Eigen::Vector2d>& polygon, double clearance);
    static bool validRecoveryPolygon(const std::vector<Eigen::Vector2d>& polygon);
    // void setEnvironment(const EDTEnvironment::Ptr &env);
    void setCollision(const CollisionDetection::Ptr &col);
    std::vector<Eigen::Vector2d> getPath();
    std::vector<NodePtr> getVisitedNodes();

    typedef shared_ptr<Astar> Ptr;
  };

} // namespace cane_planner

#endif
