#include <path_searching/kinodynamic_astar.h>
#include <sstream>

using namespace std;
using namespace Eigen;

namespace cane_planner
{
    KinodynamicAstar::~KinodynamicAstar()
    {
        for (int i = 0; i < allocate_num_; i++)
        {
            delete path_node_pool_[i];
        }
    }

    bool KinodynamicAstar::search(Eigen::Vector3d start_pos, Eigen::Vector3d start_state,
                                  Eigen::Vector3d end_pos, char fixed_next_support_leg,
                                  int start_step_num)
    {
        /* ---------- initialize --------*/
        start_pos(2) = 0.0;
        use_node_num_ = 0;
        last_search_status_ = STATUS_NONE;
        last_use_node_num_ = 0;
        last_iter_num_ = 0;
        last_4d_close_hits_ = 0;
        last_4d_close_yaw_15_ = 0;
        last_4d_close_yaw_30_ = 0;
        last_4d_open_hits_ = 0;
        last_4d_open_yaw_15_ = 0;
        last_4d_open_yaw_30_ = 0;

        if (pedestrian_prediction_enable_ && !isDynamicObservationValid())
        {
            last_search_status_ = STATUS_INVALID_DYNAMIC_OBS;
            ROS_WARN_THROTTLE(1.0,
                              "[Kin-Astar] Pedestrian prediction rejected invalid/stale observation "
                              "(valid=%d age=%.3fs max_age=%.3fs pos=%zu vel=%zu size=%zu).",
                              dyn_obs_valid_ ? 1 : 0, dyn_obs_age_sec_, pedestrian_max_age_,
                              dynObstaclesPos_.size(), dynObstaclesVel_.size(), dynObstaclesSize_.size());
            return false;
        }

        if (human_cane_footprint_enable_ && collision_)
        {
            collision_->refreshUninflatedStaticCache();
        }

        auto push_root = [&](char prev_support_leg) {
            KdNodePtr root = path_node_pool_[use_node_num_++];
            root->parent = NULL;
            root->iter_state = start_state;
            root->support_feet = prev_support_leg;
            root->support_pos << start_pos(0), start_pos(1);
            root->com_pos << start_pos;
            root->com_path.clear();
            root->input = Eigen::Vector3d::Zero();
            root->time_update_once = 0.0;
            root->elapsed_time = 0.0;
            root->index.head<2>() = stateToIndex(start_pos);
            root->index(2) = static_cast<int>(root->support_feet);
            root->index_4d << root->index(0), root->index(1), root->index(2), timeToIndex(0.0);
            root->g_score = 0.0;
            root->step_num = start_step_num;
            root->f_score = lambda_heu_ * getDiagHeu(start_pos, end_pos);
            root->kdnode_state = IN_OPEN_SET;
            open_set_.push(root);
            if (pedestrian_prediction_enable_)
                expanded_nodes_.insert(root->index_4d, root);
            else
                expanded_nodes_.insert(root->index, root);
        };

        if (fixed_next_support_leg == LEFT_LEG || fixed_next_support_leg == RIGHT_LEG)
        {
            // LFPC::reset flips cur_support_leg, so pass the opposite leg to keep
            // the upcoming step on fixed_next_support_leg.
            const char prev_leg = (fixed_next_support_leg == LEFT_LEG) ? RIGHT_LEG : LEFT_LEG;
            push_root(prev_leg);
        }
        else
        {
            // Starting from rest: preserve original bidirectional left/right foot start.
            push_root(LEFT_LEG);
            push_root(RIGHT_LEG);
        }

        // end set
        Eigen::Vector2i end_index;
        end_index = stateToIndex(end_pos);
        // TODO(1): Heuristic compute
        // cur_node->f_score = lambda_heu_ * getDiagHeu(start_pos, end_pos);
        // cur_node->kdnode_state = IN_OPEN_SET;

        // open_set_.push(cur_node);
        // use_node_num_ += 1;

        // expanded_nodes_.insert(cur_node->index, cur_node);

        KdNodePtr terminate_node = NULL;

        // num of can't find path
        // int num_feasible = 0, num_close = 0, num_collision = 0, num_outedf = 0;
        int num_feasible = 0, num_close = 0, num_collision = 0;

        // Build WPG's constant motion-primitive input list once per search.
        vector<Eigen::Vector3d> inputs;
        {
            const double pi_res = 1 / 3.0;
            Eigen::Vector3d um;
            // Match the fixed LFPC gait in paired simulations. Legacy WPG
            // samples three longitudinal offsets and a single lateral offset.
            const double first_al = fixed_gait_ ? max_al_ : max_al_ - 0.1;
            for (double al = first_al; al < max_al_ + 1e-3; al += 0.05)
                for (double api = -max_api_; api < max_api_ + 1e-2; api += max_api_ * pi_res)
                {
                    um << al, max_aw_, api;
                    inputs.push_back(um);
                }
        }

        /* ---------- search loop ---------- */
        while (!open_set_.empty())
        {
            KdNodePtr cur_node = open_set_.top();

            /* ---------- determine termination ---------- */
            bool near_end = reachesGoal(cur_node, end_pos);

            double reach_horizon = (cur_node->com_pos.head(3) - start_pos).norm();

            if (near_end)
            {
                std::cout << "[Kin-Astar]:---------------------- " << use_node_num_ << std::endl;
                last_search_status_ = STATUS_REACH_END;
                last_use_node_num_ = use_node_num_;
                last_iter_num_ = iter_num_;
                terminate_node = cur_node;
                retrievePath(terminate_node);
                return true;
            }
            if (reach_horizon >= horizon_)
            {
                double cur_near_end = (cur_node->com_pos.head(3) - end_pos).norm();
                double start_end = (start_pos - end_pos).norm();
                if (cur_near_end <= start_end)
                {
                    std::cout << "[Kin-Astar](horizon):---------------------- " << use_node_num_ << std::endl;
                    last_search_status_ = STATUS_HORIZON;
                    last_use_node_num_ = use_node_num_;
                    last_iter_num_ = iter_num_;
                    terminate_node = cur_node;
                    retrievePath(terminate_node);
                    return true;
                }
                else
                {
                    std::cout << "[Kin-Astar](horizon):---------------------- " << use_node_num_ << std::endl;
                    std::cout << "!---in horizion no find path--" << std::endl;
                }
            }

            /* ---------- pop node and add to close set ---------- */
            open_set_.pop();
            cur_node->kdnode_state = IN_CLOSE_SET;
            iter_num_ += 1;

            KdNode pur_state;
            Eigen::Vector3d um;

            /* ----------Explore the next gait point ---------- */
            // std::cout << "set input list" << std::endl;
            // std::cout << "new state explore,size: " << inputs.size() << std::endl;
            for (size_t i = 0; i < inputs.size(); i++)
            {
                // state transit,explore the next gait point.
                um = inputs[i];
                lfpc_model_->reset(cur_node->iter_state, cur_node->com_pos,
                                   cur_node->support_feet, cur_node->step_num);
                lfpc_model_->SetCtrlParams(um);
                lfpc_model_->updateOneStep();
                pur_state.com_pos = lfpc_model_->getCOMPos();//得到的是pur_state的com_pos_,即质心位置的轨迹点
                pur_state.com_path = lfpc_model_->getStepCOMPath();//由多个COM_pos_组成的容器
                pur_state.support_feet = lfpc_model_->getSupportFeet(); // 获取新的支撑腿
                pur_state.support_pos = lfpc_model_->getFootPosition();//得到的是pur_state的support_leg_pos_，即支撑腿位置的轨迹点
                const std::vector<double>& step_times = lfpc_model_->getStepCOMTimes();
                const double step_duration = !step_times.empty() ? step_times.back() : lfpc_model_->stepDuration();
                const double next_elapsed_time = cur_node->elapsed_time + step_duration;

                Eigen::Vector3d pro_state = pur_state.com_pos;
                Eigen::Vector3i pro_id;
                Eigen::Vector2i pos_id_2d = stateToIndex(pro_state); 
                pro_id << pos_id_2d(0), pos_id_2d(1), (int)pur_state.support_feet; // 将支撑腿信息也编码到索引中
                Eigen::Vector4i pro_id_4d = Eigen::Vector4i::Zero();
                if (pedestrian_prediction_enable_)
                    pro_id_4d << pro_id(0), pro_id(1), pro_id(2), timeToIndex(next_elapsed_time);

                // check if in feasible space
                if (pur_state.support_pos(0) <= origin_(0) || pur_state.support_pos(0) >= map_size_2d_(0) || pur_state.support_pos(1) <= origin_(1) || pur_state.support_pos(1) >= map_size_2d_(1))
                {
                    // std::cout << "outside map" << std::endl;
                    num_feasible++;
                    continue;
                }

                // Check if in close set
                KdNodePtr pro_node = pedestrian_prediction_enable_
                                         ? expanded_nodes_.find(pro_id_4d)
                                         : expanded_nodes_.find(pro_id);
                if (pro_node != NULL && pro_node->kdnode_state == IN_CLOSE_SET)
                {
                    if (pedestrian_prediction_enable_)
                    {
                        const double cand_yaw = lfpc_model_->getNextIterState()(2);
                        const double yaw_diff = std::abs(std::remainder(cand_yaw - pro_node->iter_state(2), 2.0 * M_PI));
                        ++last_4d_close_hits_;
                        if (yaw_diff > 15.0 * M_PI / 180.0) ++last_4d_close_yaw_15_;
                        if (yaw_diff > 30.0 * M_PI / 180.0) ++last_4d_close_yaw_30_;
                    }
                    // std::cout << "in close,num:" << num_close << std::endl;
                    num_close++;
                    continue;
                }

                // Check com and feet safety
                if (human_cane_footprint_enable_)
                {
                    // WPG-P-H: check full oriented human-cane convex hull against uninflated
                    // static occupancy and dynamic pedestrian boxes, including boundary turn sweep.
                    const double base_time_offset = pedestrian_prediction_enable_
                                                        ? (dyn_obs_age_sec_ + plan_latency_comp_sec_)
                                                        : 0.0;
                    const bool step_safe = checkStepFootprintSafety(
                        cur_node->com_pos.head<2>(),
                        cur_node->iter_state(2),
                        um(2),
                        pur_state.com_path,
                        step_times,
                        pur_state.com_pos.head<2>(),
                        step_duration,
                        base_time_offset + cur_node->elapsed_time,
                        true /*check_static*/,
                        pedestrian_prediction_enable_,
                        !pedestrian_prediction_enable_ && current_pedestrian_occupancy_enable_);
                    if (!step_safe)
                    {
                        num_collision++;
                        continue;
                    }
                }
                else
                {
                    Eigen::Vector3d pro_pos;
                    bool safe_flag = true;
                    // check if com pos in collision
                    for (size_t i = 0; i < pur_state.com_path.size(); i++)
                    {
                        pro_pos << pur_state.com_path[i];
                        if (!collision_->isTraversable(pro_pos(0), pro_pos(1)))
                        {
                            safe_flag = false;
                            break;
                        }
                    }
                    if (!safe_flag)
                    {
                        num_collision++;
                        continue;
                    }

                    // 行人占用硬碰撞约束：
                    // - 预测模式关闭（原始 WPG）：按当前位置检查，不读取行人速度。
                    // - 预测模式开启（WPG-P）：按轨迹各采样点的实际预计到达时间，
                    //   结合观测年龄与匀速预测公式 p_i(t) = p_i(t0) + v_i(t0)*(t - t0)
                    //   执行时间同步碰撞检查（沿用相同人体圆 + 裕量几何模型）。
                    if (pedestrian_prediction_enable_) {
                        bool ped_free = true;
                        const double base_time_offset = dyn_obs_age_sec_ + plan_latency_comp_sec_;
                        if (pur_state.com_path.empty()) {
                            ped_free = predictedPedestrianFree(
                                pur_state.com_pos.head(2), base_time_offset + next_elapsed_time);
                        } else {
                            const size_t n_samples = pur_state.com_path.size();
                            for (size_t k = 0; k < n_samples; ++k) {
                                const double tau_k = (k < step_times.size())
                                                         ? step_times[k]
                                                         : step_duration * (static_cast<double>(k + 1) / static_cast<double>(n_samples));
                                const double pred_dt = base_time_offset + cur_node->elapsed_time + tau_k;
                                if (!predictedPedestrianFree(pur_state.com_path[k].head(2), pred_dt)) {
                                    ped_free = false;
                                    break;
                                }
                            }
                        }
                        if (!ped_free) {
                            num_collision++;
                            continue;
                        }
                    } else if (current_pedestrian_occupancy_enable_) {
                        bool ped_free = true;
                        if (pur_state.com_path.empty()) {
                            ped_free = currentPedestrianFree(pur_state.com_pos.head(2));
                        } else {
                            for (size_t k = 0; k < pur_state.com_path.size(); ++k) {
                                if (!currentPedestrianFree(pur_state.com_path[k].head(2))) {
                                    ped_free = false;
                                    break;
                                }
                            }
                        }
                        if (!ped_free) {
                            num_collision++;
                            continue;
                        }
                    }
                }

                // 原有动态风险场模式保留，默认关闭。
                double total_dyn_penalty = 0;
                bool is_collision_person = false;
                if (dynamic_risk_enable_) {
                    const double hard_threshold = 0.85 * risk_field.getConfig().A_risk;
                    for (size_t i = 0; i < dynObstaclesSize_.size(); i++) {
                        Eigen::Vector2d obs_pos = dynObstaclesPos_[i].head(2);
                        Eigen::Vector2d obs_vel = dynObstaclesVel_[i].head(2);
                        double risk = risk_field.getIndividualCost(
                            pur_state.com_pos.head(2), obs_pos, obs_vel);
                        if (risk > hard_threshold) {
                            is_collision_person = true;
                            break;
                        }
                        total_dyn_penalty += risk;
                    }
                }
                if (is_collision_person) {
                    num_collision++;
                    continue;
                }

                // 单步移动代价
                double edge_move_cost = estimateHeuristic(um, pur_state.com_pos, cur_node->com_pos);
                // 单步动态风险代价（动态风险场关闭时为 0）
                double edge_risk_cost = weight_dyn_obs_ * total_dyn_penalty;

                double tmp_g_score = cur_node->g_score + edge_move_cost + edge_risk_cost;
                double tmp_f_score = tmp_g_score + lambda_heu_ * getDiagHeu(pur_state.com_pos, end_pos);
                
                
                // ==================== 添加动态障碍物代价到启发式函数 ====================
                // // 动态障碍物信息通过 setDynamicObstacles() 从 planner_manager 传入
                // double dynObsCost = getDynamicObstacleCost(
                //     pur_state.com_pos,
                //     dynObstaclesPos_,      // 成员变量：动态障碍物位置向量
                //     dynObstaclesVel_,      // 成员变量：动态障碍物速度向量
                //     dynObstaclesSize_,     // 成员变量：动态障碍物大小向量
                //     predHorizon_,          // 预测地平线
                //     ts_,                   // 时间采样间隔
                //     distThreshDynamic_     // 距离阈值
                // );
                // tmp_f_score += weight_dyn_obs_ * dynObsCost;  // 加权合并到总代价
                // ===================================================================
                if (pro_node == NULL)
                {
                    // std::cout << "find new pro_node" << std::endl;
                    pro_node = path_node_pool_[use_node_num_];
                    pro_node->index = pro_id;
                    pro_node->index_4d = pro_id_4d;
                    pro_node->f_score = tmp_f_score;
                    pro_node->g_score = tmp_g_score;
                    pro_node->parent = cur_node;
                    pro_node->kdnode_state = IN_OPEN_SET;
                    // update  state
                    pro_node->time_update_once = step_duration;
                    pro_node->elapsed_time = next_elapsed_time;
                    pro_node->input = um;
                    // pro_node->state = lfpc_model_->getState();
                    pro_node->iter_state = lfpc_model_->getNextIterState();
                    pro_node->com_pos = lfpc_model_->getCOMPos();
                    pro_node->support_feet = lfpc_model_->getSupportFeet();
                    pro_node->support_pos = lfpc_model_->getFootPosition();
                    pro_node->step_num = lfpc_model_->getStepNum();
                    pro_node->com_path = lfpc_model_->getStepCOMPath();
                    // push in set
                    open_set_.push(pro_node);
                    if (pedestrian_prediction_enable_)
                        expanded_nodes_.insert(pro_id_4d, pro_node);
                    else
                        expanded_nodes_.insert(pro_id, pro_node);
                    // add used node num
                    use_node_num_ += 1;
                    // std::cout << "---------------" << std::endl;
                    if (use_node_num_ == allocate_num_)
                    {
                        std::cout << "run out of memory." << std::endl;
                        last_search_status_ = STATUS_OUT_OF_MEMORY;
                        last_use_node_num_ = use_node_num_;
                        last_iter_num_ = iter_num_;
                        return false;
                    }
                }
                else if (pro_node->kdnode_state == IN_OPEN_SET)
                {
                    if (pedestrian_prediction_enable_)
                    {
                        const double cand_yaw = lfpc_model_->getNextIterState()(2);
                        const double yaw_diff = std::abs(std::remainder(cand_yaw - pro_node->iter_state(2), 2.0 * M_PI));
                        ++last_4d_open_hits_;
                        if (yaw_diff > 15.0 * M_PI / 180.0) ++last_4d_open_yaw_15_;
                        if (yaw_diff > 30.0 * M_PI / 180.0) ++last_4d_open_yaw_30_;
                    }
                    if (tmp_g_score < pro_node->g_score)
                    {
                        // std::cout << "update new_node" << std::endl;
                        pro_node->time_update_once = step_duration;
                        pro_node->elapsed_time = next_elapsed_time;
                        pro_node->input = um;
                        // pro_node->state = lfpc_model_->getState();
                        pro_node->iter_state = lfpc_model_->getNextIterState();
                        pro_node->com_pos = lfpc_model_->getCOMPos();
                        pro_node->support_feet = lfpc_model_->getSupportFeet();
                        pro_node->support_pos = lfpc_model_->getFootPosition();
                        pro_node->step_num = lfpc_model_->getStepNum();
                        pro_node->com_path = lfpc_model_->getStepCOMPath();

                        // update score
                        pro_node->f_score = tmp_f_score;
                        pro_node->g_score = tmp_g_score;
                        pro_node->parent = cur_node;
                        // std::cout << "f_score:" << tmp_f_score << " g_score:" << tmp_g_score << std::endl;
                    }
                }
                else
                {
                    std::cout << "error type in searching: " << pro_node->kdnode_state << std::endl;
                }
            }
        }

        /* ---------- open set empty, no path ---------- */
        last_search_status_ = STATUS_OPEN_SET_EMPTY;
        last_use_node_num_ = use_node_num_;
        last_iter_num_ = iter_num_;
        std::cout << "[Kin-Astar]:---------------------- " << std::endl;
        std::cout << "open set empty, no path!" << std::endl;
        std::cout << "use node num: " << use_node_num_ << std::endl;
        std::cout << "iter num: " << iter_num_ << std::endl;
        std::cout << "feasible num: " << num_feasible << std::endl;
        std::cout << "close num: " << num_close << std::endl;
        std::cout << "collision num: " << num_collision << std::endl;

        return false;
    }

    void KinodynamicAstar::stateTransit(Eigen::Vector3d &state1, Eigen::Vector3d &state2,
                                        Eigen::Vector3d input, int n)
    {
        double yaw_new = state1(2) + input(2);
        if (yaw_new > M_PI)
        {
            yaw_new -= M_PI;
        }
        else if (yaw_new < -M_PI)
        {
            yaw_new += M_PI;
        }

        state2(0) = state1(0) + cos(yaw_new) * input(0) - sin(yaw_new) * input(1);
        state2(1) = state1(1) + sin(yaw_new) * input(0) - pow(-1, n) * cos(yaw_new) * input(1);
        state2(2) = yaw_new;

        // TODO using LFPC to next step location

        // std::cout << "new px:" << state2(0) << std::endl;
        // std::cout << "new py:" << state2(1) << std::endl;
        // std::cout << "new yaw:" << state2(2) << std::endl;
    }

    Eigen::Vector2i KinodynamicAstar::posToIndex(Eigen::Vector2d pt)
    {
        Vector2i idx = ((pt - origin_) * inv_resolution_).array().floor().cast<int>();
        return idx;
    }
    Eigen::Vector2d KinodynamicAstar::stateToPos(Eigen::Vector3d state)
    {
        Vector2d pos;
        pos << state(0), state(1);
        return pos;
    }
    Eigen::Vector2i KinodynamicAstar::stateToIndex(Eigen::Vector3d state)
    {
        auto pos = stateToPos(state);
        Vector2i idx = posToIndex(pos);
        return idx;
    }

    void KinodynamicAstar::retrievePath(KdNodePtr end_node)
    {
        KdNodePtr cur_node = end_node;
        path_nodes_.push_back(cur_node);
        while (cur_node->parent != NULL)
        {
            cur_node = cur_node->parent;
            path_nodes_.push_back(cur_node);
        }
        // reverse path form begin to end;
        reverse(path_nodes_.begin(), path_nodes_.end());
    }

    std::vector<Eigen::Vector3d> KinodynamicAstar::getPath()
    {
        vector<Eigen::Vector3d> path;
        for (size_t i = 0; i < path_nodes_.size(); i++)
        {
            for (size_t j = 0; j < path_nodes_[i]->com_path.size(); j++)
            {
                path.push_back(path_nodes_[i]->com_path[j]);
            }
        }
        return path;
    }

    std::vector<Eigen::Vector3d> KinodynamicAstar::getComPos()
    {
        vector<Eigen::Vector3d> path;
        for (size_t i = 0; i < path_nodes_.size(); i++)
        {
            Eigen::Vector3d pos;
            pos << path_nodes_[i]->com_pos;
            path.push_back(pos);
        }
        return path;
    }
    std::vector<Eigen::Vector3d> KinodynamicAstar::getFeetPos()
    {
        vector<Eigen::Vector3d> path;
        for (size_t i = 0; i < path_nodes_.size(); i++)
        {
            Eigen::Vector3d pos;
            pos << path_nodes_[i]->support_pos, 0.0;
            path.push_back(pos);
        }
        return path;
    }

    std::vector<Eigen::Vector3d> KinodynamicAstar::getControlSequence() const
    {
        std::vector<Eigen::Vector3d> controls;
        if (path_nodes_.size() <= 1) return controls;
        controls.reserve(path_nodes_.size() - 1);
        for (size_t i = 1; i < path_nodes_.size(); ++i)
        {
            controls.push_back(path_nodes_[i]->input);
        }
        return controls;
    }

    char KinodynamicAstar::getFirstSupportLeg() const
    {
        if (path_nodes_.size() >= 2) return path_nodes_[1]->support_feet;
        if (!path_nodes_.empty()) return path_nodes_[0]->support_feet;
        return LEFT_LEG;
    }

    void KinodynamicAstar::setGoalTolerance(double tol)
    {
        if (std::isfinite(tol) && tol > 0.0) goal_tol_ = tol;
    }

    bool KinodynamicAstar::reachesGoal(const KdNodePtr cur_node,
                                       const Eigen::Vector3d& end_pos) const
    {
        const Eigen::Vector2d goal_2d = end_pos.head<2>();
        if ((cur_node->com_pos.head<2>() - goal_2d).norm() <= goal_tol_)
        {
            return true;
        }
        if (cur_node->parent == NULL || cur_node->com_path.empty())
        {
            return false;
        }
        // Check intermediate CoM segments with a small margin so continuous 20 ms
        // LFPC execution is guaranteed to sample inside the Euclidean arrival disk.
        const double seg_tol = std::max(0.0, goal_tol_ - 0.03);
        Eigen::Vector2d prev = cur_node->parent->com_pos.head<2>();
        for (const auto& pt3 : cur_node->com_path)
        {
            const Eigen::Vector2d pt = pt3.head<2>();
            const Eigen::Vector2d ab = pt - prev;
            const double ab2 = ab.squaredNorm();
            double t = 0.0;
            if (ab2 > 1e-12)
            {
                t = std::max(0.0, std::min(1.0, (goal_2d - prev).dot(ab) / ab2));
            }
            const Eigen::Vector2d proj = prev + t * ab;
            if ((proj - goal_2d).norm() <= seg_tol)
            {
                return true;
            }
            prev = pt;
        }
        return false;
    }

    int KinodynamicAstar::getSamples(double& ts, vector<Eigen::Vector3d>& point_set,
                                  vector<Eigen::Vector3d>& start_end_derivatives)
    {
        /* ---------- path duration ---------- */
        double T_sum = 0.0;
        KdNodePtr node = path_nodes_.back();
        while (node->parent != NULL)
        {
            T_sum += node->time_update_once;
            node = node->parent;
        }
        // cout << "T_sum:" << T_sum << endl;

        // Calculate boundary vel and acc
        Eigen::Vector3d end_vel, end_acc;
        double t;
        
        t = path_nodes_.back()->time_update_once;
        // cout << "initial t: " << t << endl;
        end_vel = node->iter_state;
        end_vel(2) = 0;
        // end_acc = path_nodes_.back()->input;

        // Get point samples
        int seg_num = floor(T_sum / ts);
        // seg_num = max(10, seg_num);
        // ts = T_sum / double(seg_num);
        // cout << "revised ts: " << ts << ", seg num: " << seg_num << endl;
        // ROS_WARN("Kinodynamic Astar get samples, revised ts: %f, seg num: %d", ts, seg_num);
        node = path_nodes_.back();

        for (double ti = T_sum; ti > -1e-5; ti -= ts)
        {
            // samples on searched traj
            // 注意：node->parent不能为NULL，因为这是从搜索树的末端往起点反向遍历
            if (node->parent == NULL)
            {
                ROS_WARN("getSamples: node->parent is NULL, cannot access input!");
                break;
            }
            
            Eigen::Vector3d um = node->input;
            Eigen::Vector3d iter_state = node->parent->iter_state;
            Eigen::Vector3d com_pos = node->parent->com_pos;
            char support_feet = node->parent->support_feet;
            int step_num = node->parent->step_num;

            lfpc_model_->reset(iter_state, com_pos, support_feet, step_num);
            lfpc_model_->SetCtrlParams(um);
            lfpc_model_->updateOneStepForOnce(t);
            
            point_set.push_back(lfpc_model_->getCOMPos());
            // cout<< "ti: " << ti << ", t: " << t << ", com_pos: " << lfpc_model_->getCOMPos().transpose() << endl;
            t -= ts;

            lfpc_model_->setThetaZero();
            // cout << "t: " << t << endl;
            if (t < -1e-5)  // ← 改为无条件检查
            {
                while (node->parent->parent != NULL && t < -1e-5)
                {
                    node = node->parent;
                    t += node->time_update_once;
                    // cout<< "parent node, new t: " << node->time_update_once << endl;
                }
                if(node->parent->parent == NULL)
                {
                    point_set.push_back(node->parent->com_pos);
                    // cout << "Kinodynamic Astar get samples finished." << endl;
                    break;
                }
                else
                {
                    continue;
                }
            }
        }
        reverse(point_set.begin(), point_set.end());

        // 只返回约束
        start_end_derivatives.push_back({0,0,0});        // 起点速度
        start_end_derivatives.push_back(end_vel);        // 终点速度（Z分量为0）
        start_end_derivatives.push_back({0,0,0});        // 起点加速度
        start_end_derivatives.push_back({0,0,0});        // 终点

        return seg_num;
    }

    void KinodynamicAstar::setParam(ros::NodeHandle &nh)
    {
        // 用于放大f_score的一个倍速
        nh.param("kinastar/lambda_heu", lambda_heu_, -1.0);
        // 这里的加上时间维度
        nh.param("kinastar/resolution_astar", resolution_, -1.0);
        inv_resolution_ = ceil(1 / resolution_);
        // 分配的最大可以搜索的数量；
        nh.param("kinastar/allocate_num", allocate_num_, -1);
        // 分配规划的区域限制
        nh.param("kinastar/horizon", horizon_, -1.0);
        // 人体动力学限制参数
        nh.param("kinastar/fixed_gait", fixed_gait_, false);
        nh.param("kinastar/max_al", max_al_, -1.0);//步长
        nh.param("kinastar/max_aw", max_aw_, -1.0);//步宽
        nh.param("kinastar/max_theta", max_api_, -1.0);//最大旋转弧度制
        // 动态障碍物相关参数
        nh.param("kinastar/weight_dyn_obs", weight_dyn_obs_, -1.0);
        nh.param("kinastar/weight_steering", weight_steering_, -1.0);
        nh.param("kinastar/pred_horizon", predHorizon_, -3.0);
        nh.param("kinastar/ts", ts_, -0.5);
        nh.param("kinastar/distThresh_Dynamic", distThreshDynamic_, -1.0);
        nh.param("kinastar/dynamic_risk_enable", dynamic_risk_enable_, false);
        nh.param("kinastar/current_pedestrian_occupancy_enable", current_pedestrian_occupancy_enable_, true);
        nh.param("kinastar/current_pedestrian_margin", current_pedestrian_margin_, 0.03);
        nh.param("kinastar/pedestrian_prediction_enable", pedestrian_prediction_enable_, false);
        nh.param("kinastar/pedestrian_prediction_horizon", pedestrian_prediction_horizon_, 2.8);
        if (!std::isfinite(pedestrian_prediction_horizon_)) pedestrian_prediction_horizon_ = 2.8;
        nh.param("kinastar/pedestrian_max_age", pedestrian_max_age_, 0.5);
        if (!std::isfinite(pedestrian_max_age_) || pedestrian_max_age_ <= 0.0) pedestrian_max_age_ = 0.5;
        double default_body_radius = 0.25;
        nh.param("human_cane/body_radius", default_body_radius, 0.25);
        nh.param("kinastar/robot_radius", robot_radius_, default_body_radius);
        if (!std::isfinite(robot_radius_) || robot_radius_ < 0.0) robot_radius_ = 0.25;
        nh.param("kinastar/human_cane_footprint_enable", human_cane_footprint_enable_, false);
        human_cane_cfg_.enabled = true;
        human_cane_cfg_.body_radius = robot_radius_;
        nh.param("human_cane/cane_length", human_cane_cfg_.cane_length, 0.65);
        nh.param("human_cane/front_radius", human_cane_cfg_.front_radius, 0.12);
        // Apply planning safety margin exactly once (aligned with WPG-P's 0.03 m margin).
        human_cane_cfg_.margin = std::max(0.0, current_pedestrian_margin_);
        if (!HumanCaneFootprint::validConfig(human_cane_cfg_))
        {
            ROS_WARN("[Kin-Astar] Invalid human-cane footprint config; restoring defaults.");
            human_cane_cfg_ = HumanCaneFootprint::Config{};
            human_cane_cfg_.enabled = true;
            human_cane_cfg_.margin = std::max(0.0, current_pedestrian_margin_);
        }
        footprint_cache_.clear();
        nh.param("manager/global_wp_arrival_radius", goal_tol_, 0.25);
        if (!std::isfinite(goal_tol_) || goal_tol_ <= 0.0) goal_tol_ = 0.25;

        nh.param("kinastar/ts_sample", tsSample_, -0.1);

        tie_breaker_ = 1.0 + 1.0 / 10000;

        kin_SamplePath_pub_ = nh.advertise<nav_msgs::Path>("/kin_astar/SamplePath", 20);
    }
    void KinodynamicAstar::init()
    {
        /* ---------- pre-allocated node ---------- */
        path_node_pool_.resize(allocate_num_);
        for (int i = 0; i < allocate_num_; i++)
        {
            path_node_pool_[i] = new KdNode;
        }

        use_node_num_ = 0;
        iter_num_ = 0;

        /* ---------- map params ---------- */
        this->inv_resolution_ = 1.0 / resolution_;
        Eigen::Vector3d ori, map_size_3d;
        collision_->getMapRegion(ori, map_size_3d);
        origin_ << ori(0), ori(1);
        map_size_2d_ << map_size_3d(0), map_size_3d(1);

        std::cout << "origin_: " << origin_.transpose() << std::endl;
        std::cout << "map size: " << map_size_2d_.transpose() << std::endl;

        /* ----------lfpc model params ---------- */
        // lfpc_model_->
    }
    void KinodynamicAstar::reset()
    {
        expanded_nodes_.clear();
        path_nodes_.clear();
        std::priority_queue<KdNodePtr, std::vector<KdNodePtr>, KdNodeComparator> empty_queue;
        open_set_.swap(empty_queue);

        for (int i = 0; i < use_node_num_; i++)
        {
            KdNodePtr node = path_node_pool_[i];
            node->parent = NULL;
            node->kdnode_state = NOT_EXPAND;
        }

        use_node_num_ = 0;
        iter_num_ = 0;
    }

    void KinodynamicAstar::setCollision(const CollisionDetection::Ptr &col)
    {
        this->collision_ = col;
    }

    void KinodynamicAstar::setModel(const LFPC::Ptr &col)
    {
        this->lfpc_model_ = col;
    }

    bool KinodynamicAstar::currentPedestrianFree(const Eigen::Vector2d& point) const
    {
        if (!point.allFinite()) return false;
        const size_t count = std::min(dynObstaclesPos_.size(), dynObstaclesSize_.size());
        const double human_radius = std::max(0.0, robot_radius_) + std::max(0.0, current_pedestrian_margin_);
        const double human_radius_sq = human_radius * human_radius;
        for (size_t i = 0; i < count; ++i) {
            const Eigen::Vector2d center = dynObstaclesPos_[i].head(2);
            const Eigen::Vector2d raw_size = dynObstaclesSize_[i].head(2).cwiseAbs();
            if (!center.allFinite()) continue;
            // DynamicObstacles.size is the full world-axis pedestrian bounding box.
            Eigen::Vector2d half = Eigen::Vector2d::Constant(0.25);
            if (raw_size.allFinite() && raw_size.minCoeff() > 1e-3)
                half = 0.5 * raw_size;
            // Exact circle (human body + margin) vs AABB (pedestrian footprint) check.
            const Eigen::Vector2d outside = ((point - center).cwiseAbs() - half).cwiseMax(0.0);
            if (outside.squaredNorm() <= human_radius_sq) return false;
        }
        return true;
    }

    void KinodynamicAstar::setDynamicObstacles(const std::vector<Eigen::Vector3d>& pos,
                                               const std::vector<Eigen::Vector3d>& vel,
                                               const std::vector<Eigen::Vector3d>& size)
    {
        this->dynObstaclesPos_ = pos;
        this->dynObstaclesVel_ = vel;
        this->dynObstaclesSize_ = size;
    }

    void KinodynamicAstar::setDynamicObstacleTiming(double obs_age_sec, bool obs_valid,
                                                    bool obs_required,
                                                    double plan_latency_comp_sec)
    {
        dyn_obs_age_sec_ = obs_age_sec;
        dyn_obs_valid_ = obs_valid;
        dyn_obs_required_ = obs_required;
        plan_latency_comp_sec_ =
            (std::isfinite(plan_latency_comp_sec) && plan_latency_comp_sec > 0.0)
                ? plan_latency_comp_sec
                : 0.0;
    }

    void KinodynamicAstar::setPedestrianPredictionConfig(bool enable, double horizon_sec, double max_age_sec)
    {
        pedestrian_prediction_enable_ = enable;
        pedestrian_prediction_horizon_ = std::isfinite(horizon_sec) ? horizon_sec : 2.8;
        pedestrian_max_age_ = (std::isfinite(max_age_sec) && max_age_sec > 0.0) ? max_age_sec : 0.5;
    }

    void KinodynamicAstar::setHumanCaneFootprintConfig(bool enable, const HumanCaneFootprint::Config& cfg)
    {
        human_cane_footprint_enable_ = enable;
        human_cane_cfg_ = cfg;
        human_cane_cfg_.enabled = true;
        if (!HumanCaneFootprint::validConfig(human_cane_cfg_))
        {
            human_cane_cfg_ = HumanCaneFootprint::Config{};
            human_cane_cfg_.enabled = true;
        }
        footprint_cache_.clear();
    }

    const CollisionDetection::ConvexFootprint2D& KinodynamicAstar::getCachedFootprint(double yaw) const
    {
        const double wrapped = std::remainder(yaw, 2.0 * M_PI);
        const int64_t key = static_cast<int64_t>(std::llround(wrapped * 1e6));
        auto it = footprint_cache_.find(key);
        if (it != footprint_cache_.end())
            return it->second;
        HumanCaneFootprint::Config cfg = human_cane_cfg_;
        cfg.enabled = true;
        const auto poly = HumanCaneFootprint::relative(cfg, wrapped);
        auto res = footprint_cache_.emplace(key, CollisionDetection::makeConvexFootprint2D(poly));
        return res.first->second;
    }

    bool KinodynamicAstar::staticFootprintFree(const Eigen::Vector2d& com, double yaw) const
    {
        if (!collision_ || !com.allFinite() || !std::isfinite(yaw))
            return false;
        return collision_->isStaticFootprintFreeUninflated(com, getCachedFootprint(yaw));
    }

    bool KinodynamicAstar::isStaticFootprintFree(const Eigen::Vector2d& com, double yaw) const
    {
        if (collision_) collision_->refreshUninflatedStaticCache();
        return staticFootprintFree(com, yaw);
    }

    bool KinodynamicAstar::currentPedestrianFootprintFree(const Eigen::Vector2d& com, double yaw) const
    {
        if (!com.allFinite() || !std::isfinite(yaw))
            return false;
        const auto& fp = getCachedFootprint(yaw);
        if (!fp.valid())
            return false;
        const size_t count = std::min(dynObstaclesPos_.size(), dynObstaclesSize_.size());
        for (size_t i = 0; i < count; ++i)
        {
            const Eigen::Vector2d center = dynObstaclesPos_[i].head(2);
            const Eigen::Vector2d raw_size = dynObstaclesSize_[i].head(2).cwiseAbs();
            if (!center.allFinite())
                continue;
            Eigen::Vector2d half = Eigen::Vector2d::Constant(0.25);
            if (raw_size.allFinite() && raw_size.minCoeff() > 1e-3)
                half = 0.5 * raw_size;
            if (fp.intersectsAABB(com, center, half))
                return false;
        }
        return true;
    }

    bool KinodynamicAstar::predictedPedestrianFootprintFree(
        const Eigen::Vector2d& com, double yaw, double dt_from_obs) const
    {
        if (!com.allFinite() || !std::isfinite(yaw) || !std::isfinite(dt_from_obs) || dt_from_obs < 0.0)
            return false;
        const auto& fp = getCachedFootprint(yaw);
        if (!fp.valid())
            return false;
        const size_t count = std::min(dynObstaclesPos_.size(),
                                      std::min(dynObstaclesVel_.size(), dynObstaclesSize_.size()));
        for (size_t i = 0; i < count; ++i)
        {
            const Eigen::Vector2d pos = dynObstaclesPos_[i].head(2);
            const Eigen::Vector2d vel = dynObstaclesVel_[i].head(2);
            const Eigen::Vector2d raw_size = dynObstaclesSize_[i].head(2).cwiseAbs();
            if (!pos.allFinite() || !vel.allFinite())
                return false;
            const double speed = vel.norm();
            if (speed > 1e-3 && pedestrian_prediction_horizon_ >= 0.0 &&
                dt_from_obs > pedestrian_prediction_horizon_ + 1e-9)
            {
                continue;
            }
            const Eigen::Vector2d pred_center = (speed > 1e-3) ? (pos + vel * dt_from_obs) : pos;
            Eigen::Vector2d half = Eigen::Vector2d::Constant(0.25);
            if (raw_size.allFinite() && raw_size.minCoeff() > 1e-3)
                half = 0.5 * raw_size;
            if (fp.intersectsAABB(com, pred_center, half))
                return false;
        }
        return true;
    }

    bool KinodynamicAstar::checkStepFootprintSafety(
        const Eigen::Vector2d& start_com,
        double yaw_prev,
        double delta_yaw,
        const std::vector<Eigen::Vector3d>& com_path,
        const std::vector<double>& step_times,
        const Eigen::Vector2d& end_com,
        double step_duration,
        double step_start_dt,
        bool check_static,
        bool use_prediction,
        bool use_current_ped) const
    {
        if (!start_com.allFinite() || !end_com.allFinite() ||
            !std::isfinite(yaw_prev) || !std::isfinite(delta_yaw))
            return false;

        const double yaw_new = yaw_prev + delta_yaw;
        const auto& fp_new = getCachedFootprint(yaw_new);
        if (!fp_new.valid())
            return false;

        auto ped_disk_free = [&](const Eigen::Vector2d& center, double radius, double dt) -> bool {
            if (!use_prediction && !use_current_ped)
                return true;
            const double r_sq = radius * radius;
            const size_t count = use_prediction
                                     ? std::min(dynObstaclesPos_.size(),
                                                std::min(dynObstaclesVel_.size(), dynObstaclesSize_.size()))
                                     : std::min(dynObstaclesPos_.size(), dynObstaclesSize_.size());
            for (size_t i = 0; i < count; ++i)
            {
                const Eigen::Vector2d pos = dynObstaclesPos_[i].head(2);
                if (!pos.allFinite())
                    return false;
                Eigen::Vector2d pred_center = pos;
                if (use_prediction)
                {
                    const Eigen::Vector2d vel = dynObstaclesVel_[i].head(2);
                    if (!vel.allFinite())
                        return false;
                    const double speed = vel.norm();
                    if (speed > 1e-3 && pedestrian_prediction_horizon_ >= 0.0 &&
                        dt > pedestrian_prediction_horizon_ + 1e-9)
                        continue;
                    if (speed > 1e-3)
                        pred_center = pos + vel * dt;
                }
                const Eigen::Vector2d raw_size = dynObstaclesSize_[i].head(2).cwiseAbs();
                Eigen::Vector2d half = Eigen::Vector2d::Constant(0.25);
                if (raw_size.allFinite() && raw_size.minCoeff() > 1e-3)
                    half = 0.5 * raw_size;
                const Eigen::Vector2d outside = ((center - pred_center).cwiseAbs() - half).cwiseMax(0.0);
                if (outside.squaredNorm() <= r_sq + 1e-9)
                    return false;
            }
            return true;
        };

        auto pose_free_fp = [&](const Eigen::Vector2d& pos, const CollisionDetection::ConvexFootprint2D& fp,
                                double dt, bool do_static, bool do_dyn) -> bool {
            if (do_static && (!collision_ || !collision_->isStaticFootprintFreeUninflated(pos, fp)))
                return false;
            if (!do_dyn)
                return true;
            if (use_prediction)
            {
                if (!pos.allFinite() || !std::isfinite(dt) || dt < 0.0)
                    return false;
                const size_t count = std::min(dynObstaclesPos_.size(),
                                              std::min(dynObstaclesVel_.size(), dynObstaclesSize_.size()));
                for (size_t i = 0; i < count; ++i)
                {
                    const Eigen::Vector2d p = dynObstaclesPos_[i].head(2);
                    const Eigen::Vector2d v = dynObstaclesVel_[i].head(2);
                    if (!p.allFinite() || !v.allFinite())
                        return false;
                    const double speed = v.norm();
                    if (speed > 1e-3 && pedestrian_prediction_horizon_ >= 0.0 &&
                        dt > pedestrian_prediction_horizon_ + 1e-9)
                        continue;
                    const Eigen::Vector2d pred_center = (speed > 1e-3) ? (p + v * dt) : p;
                    const Eigen::Vector2d raw_size = dynObstaclesSize_[i].head(2).cwiseAbs();
                    Eigen::Vector2d half = Eigen::Vector2d::Constant(0.25);
                    if (raw_size.allFinite() && raw_size.minCoeff() > 1e-3)
                        half = 0.5 * raw_size;
                    if (fp.intersectsAABB(pos, pred_center, half))
                        return false;
                }
                return true;
            }
            if (use_current_ped)
            {
                const size_t count = std::min(dynObstaclesPos_.size(), dynObstaclesSize_.size());
                for (size_t i = 0; i < count; ++i)
                {
                    const Eigen::Vector2d p = dynObstaclesPos_[i].head(2);
                    if (!p.allFinite())
                        continue;
                    const Eigen::Vector2d raw_size = dynObstaclesSize_[i].head(2).cwiseAbs();
                    Eigen::Vector2d half = Eigen::Vector2d::Constant(0.25);
                    if (raw_size.allFinite() && raw_size.minCoeff() > 1e-3)
                        half = 0.5 * raw_size;
                    if (fp.intersectsAABB(pos, p, half))
                        return false;
                }
            }
            return true;
        };

        // Boundary rotation sweep at step start (5 deg resolution, matching lfpc_execution.cpp).
        // Exact bounding-disk pruning skips intermediate angle checks when no obstacle lies within max_radius.
        constexpr double kSweepStepRad = 5.0 * 3.14159265358979323846 / 180.0;
        if (std::abs(delta_yaw) > 1e-6)
        {
            const bool need_static_sweep =
                check_static && (!collision_ || !collision_->isStaticDiskFreeUninflated(start_com, fp_new.max_radius));
            const bool need_dyn_sweep =
                (use_prediction || use_current_ped) && !ped_disk_free(start_com, fp_new.max_radius, step_start_dt);
            if (need_static_sweep || need_dyn_sweep)
            {
                const int n_rot = std::max(1, static_cast<int>(std::ceil(std::abs(delta_yaw) / kSweepStepRad)));
                for (int r = 1; r <= n_rot; ++r)
                {
                    const double yaw_r = yaw_prev + delta_yaw * (static_cast<double>(r) / static_cast<double>(n_rot));
                    const auto& fp_r = (r == n_rot) ? fp_new : getCachedFootprint(yaw_r);
                    if (!pose_free_fp(start_com, fp_r, step_start_dt, need_static_sweep, need_dyn_sweep))
                        return false;
                }
            }
        }
        else
        {
            if (!pose_free_fp(start_com, fp_new, step_start_dt, check_static, use_prediction || use_current_ped))
                return false;
        }

        // Normal walking motion samples along the support phase with fixed heading yaw_new.
        if (com_path.empty())
        {
            return pose_free_fp(end_com, fp_new, step_start_dt + step_duration,
                                check_static, use_prediction || use_current_ped);
        }
        const size_t n_samples = com_path.size();
        for (size_t k = 0; k < n_samples; ++k)
        {
            const double tau_k = (k < step_times.size())
                                     ? step_times[k]
                                     : step_duration * (static_cast<double>(k + 1) / static_cast<double>(n_samples));
            if (!pose_free_fp(com_path[k].head<2>(), fp_new, step_start_dt + tau_k,
                              check_static, use_prediction || use_current_ped))
                return false;
        }
        return true;
    }

    int KinodynamicAstar::timeToIndex(double elapsed_time) const
    {
        const double step_dt = (lfpc_model_ && lfpc_model_->stepDuration() > 1e-6)
                                   ? lfpc_model_->stepDuration()
                                   : 0.35;
        const double clamped_t = std::max(0.0, elapsed_time);
        if (pedestrian_prediction_horizon_ >= 0.0)
        {
            const int max_dynamic_bucket =
                static_cast<int>(std::ceil((pedestrian_prediction_horizon_ - 1e-9) / step_dt));
            if (clamped_t > pedestrian_prediction_horizon_ + 1e-6)
                return max_dynamic_bucket + 1;
        }
        return static_cast<int>(std::lround(clamped_t / step_dt));
    }

    bool KinodynamicAstar::isDynamicObservationValid() const
    {
        if (!dyn_obs_valid_) return false;
        if (dynObstaclesPos_.size() != dynObstaclesVel_.size() ||
            dynObstaclesPos_.size() != dynObstaclesSize_.size())
            return false;
        if (!std::isfinite(dyn_obs_age_sec_) || dyn_obs_age_sec_ < 0.0 ||
            dyn_obs_age_sec_ > pedestrian_max_age_ + 1e-9)
            return false;
        for (size_t i = 0; i < dynObstaclesPos_.size(); ++i)
        {
            if (!dynObstaclesPos_[i].head<2>().allFinite() ||
                !dynObstaclesVel_[i].head<2>().allFinite() ||
                !dynObstaclesSize_[i].head<2>().allFinite())
                return false;
            if (dynObstaclesVel_[i].head<2>().norm() > 10.0)
                return false;
        }
        return true;
    }

    bool KinodynamicAstar::predictedPedestrianFree(const Eigen::Vector2d& point, double dt_from_obs) const
    {
        if (!point.allFinite() || !std::isfinite(dt_from_obs) || dt_from_obs < 0.0)
            return false;
        const size_t count = std::min(dynObstaclesPos_.size(),
                                      std::min(dynObstaclesVel_.size(), dynObstaclesSize_.size()));
        const double human_radius = std::max(0.0, robot_radius_) + std::max(0.0, current_pedestrian_margin_);
        const double human_radius_sq = human_radius * human_radius;
        for (size_t i = 0; i < count; ++i)
        {
            const Eigen::Vector2d pos = dynObstaclesPos_[i].head(2);
            const Eigen::Vector2d vel = dynObstaclesVel_[i].head(2);
            const Eigen::Vector2d raw_size = dynObstaclesSize_[i].head(2).cwiseAbs();
            if (!pos.allFinite() || !vel.allFinite())
                return false;
            const double speed = vel.norm();
            if (speed > 1e-3 && pedestrian_prediction_horizon_ >= 0.0 &&
                dt_from_obs > pedestrian_prediction_horizon_ + 1e-9)
            {
                // Moving pedestrian beyond reliable CV prediction horizon:
                // avoid ungrounded long-range extrapolation or frozen ghost obstacles.
                continue;
            }
            const Eigen::Vector2d pred_center = (speed > 1e-3) ? (pos + vel * dt_from_obs) : pos;
            Eigen::Vector2d half = Eigen::Vector2d::Constant(0.25);
            if (raw_size.allFinite() && raw_size.minCoeff() > 1e-3)
                half = 0.5 * raw_size;
            const Eigen::Vector2d outside = ((point - pred_center).cwiseAbs() - half).cwiseMax(0.0);
            if (outside.squaredNorm() <= human_radius_sq)
                return false;
        }
        return true;
    }

    bool KinodynamicAstar::validateFirstStepAtExecution(double exec_obs_age_sec) const
    {
        if (!pedestrian_prediction_enable_) return true;
        if (!isDynamicObservationValid()) return false;
        if (!std::isfinite(exec_obs_age_sec) || exec_obs_age_sec < 0.0 ||
            exec_obs_age_sec > pedestrian_max_age_ + 1e-9)
            return false;
        if (path_nodes_.size() < 2) return false;
        const KdNodePtr first_step = path_nodes_[1];
        const double step_dur = (first_step->time_update_once > 1e-6)
                                    ? first_step->time_update_once
                                    : (lfpc_model_ ? lfpc_model_->stepDuration() : 0.35);
        if (human_cane_footprint_enable_)
        {
            const KdNodePtr root_step = path_nodes_[0];
            return checkStepFootprintSafety(
                root_step->com_pos.head<2>(),
                root_step->iter_state(2),
                first_step->input(2),
                first_step->com_path,
                {},
                first_step->com_pos.head<2>(),
                step_dur,
                exec_obs_age_sec,
                false /*check_static*/,
                true /*use_prediction*/,
                false /*use_current_ped*/);
        }
        if (first_step->com_path.empty())
        {
            return predictedPedestrianFree(first_step->com_pos.head(2), exec_obs_age_sec + step_dur);
        }
        const size_t n_samples = first_step->com_path.size();
        for (size_t k = 0; k < n_samples; ++k)
        {
            const double tau_k = step_dur * (static_cast<double>(k + 1) / static_cast<double>(n_samples));
            if (!predictedPedestrianFree(first_step->com_path[k].head(2), exec_obs_age_sec + tau_k))
                return false;
        }
        return true;
    }

    const char* KinodynamicAstar::getLastSearchStatusName() const
    {
        switch (last_search_status_)
        {
            case STATUS_REACH_END: return "REACH_END";
            case STATUS_HORIZON: return "HORIZON";
            case STATUS_OPEN_SET_EMPTY: return "OPEN_SET_EMPTY";
            case STATUS_OUT_OF_MEMORY: return "OUT_OF_MEMORY";
            case STATUS_INVALID_DYNAMIC_OBS: return "INVALID_DYNAMIC_OBS";
            default: return "NONE";
        }
    }

    std::vector<double> KinodynamicAstar::getNodeElapsedTimes() const
    {
        std::vector<double> times;
        times.reserve(path_nodes_.size());
        for (const auto& n : path_nodes_)
            times.push_back(n->elapsed_time);
        return times;
    }

    double KinodynamicAstar::getDiagHeu(Eigen::Vector3d x1, Eigen::Vector3d x2)
    {
        // 欧几里得距离
        double dist = (x1.head(2) - x2.head(2)).norm();
        return tie_breaker_ * dist;
    }

    double KinodynamicAstar::getManhHeu(Eigen::Vector3d x1, Eigen::Vector3d x2)
    {
        double dx = fabs(x1(0) - x2(0));
        double dy = fabs(x1(1) - x2(1));
        // double dz = fabs(x1(2) - x2(2));

        return tie_breaker_ * (dx + dy);
    }

    double KinodynamicAstar::getEuclHeu(Eigen::Vector3d x1, Eigen::Vector3d x2)
    {
        auto pos1 = stateToPos(x1);
        auto pos2 = stateToPos(x2);
        return tie_breaker_ * (pos2 - pos1).norm();
    }

    double KinodynamicAstar::estimateHeuristic(Eigen::Vector3d input)
    {
        Eigen::Vector2d acc_x_y;
        acc_x_y << input(0), input(1);
        // double heu = acc_x_y.norm() + input(2);
        double heu = 0.1 * abs(input(2));
        // std::cout << "this heu is " << heu << std::endl;
        return heu;
    }

    double KinodynamicAstar::estimateHeuristic(Eigen::Vector3d input, Eigen::Vector3d state1, Eigen::Vector3d state2)
    {
        // weight_steering_ 建议初始值 0.3 ~ 0.8 (弧度单位下)
        return (state1.head(2) - state2.head(2)).norm() + weight_steering_ * std::abs(input(2));
    }

    /* ==================== Dynamic Obstacle Cost Function for Front-End ====================
     * 这是从后端优化（B样条）移植到前端规划的动态障碍物代价函数
     * 用于在A*搜索中评估节点与动态障碍物的冲突风险
     * 
     * 输入参数：
     *   pos: 当前节点位置 (3D)
     *   dynObsPos: 所有动态障碍物的当前位置
     *   dynObsVel: 所有动态障碍物的速度
     *   dynObsSize: 所有动态障碍物的大小 (宽, 高, 深)
     *   predHorizon: 预测地平线（秒）
     *   ts: 时间采样间隔（秒）
     *   distThresh: 距离阈值（米），用于定义"危险区域"
     * 
     * 返回值：
     *   cost: 标量代价值（越小越安全）
     * ================================================================================== */
    double KinodynamicAstar::getDynamicObstacleCost(
        const Eigen::Vector3d& pos,
        const std::vector<Eigen::Vector3d>& dynObsPos,
        const std::vector<Eigen::Vector3d>& dynObsVel,
        const std::vector<Eigen::Vector3d>& dynObsSize,
        double predHorizon,
        double ts,
        double distThreshDynamic)
    {
        double cost = 0.0;
        
        // 如果没有动态障碍物，直接返回零代价
        if (dynObsPos.size() == 0) return cost;
        
        // 确保输入数据大小一致
        if (dynObsPos.size() != dynObsVel.size() || dynObsPos.size() != dynObsSize.size()) {
            ROS_WARN("[KinodynamicAstar] Dynamic obstacle data size mismatch!");
            return cost;
        }
        
        int predictionNum = static_cast<int>(predHorizon / ts);
        const int skipFactor = 2;  // 可调整：采样密度（1=每个时间步，2=每两个时间步...）
        
        // 遍历所有动态障碍物
        for (size_t j = 0; j < dynObsPos.size(); ++j) {
            // 计算障碍物的有效半径（投影到XY平面）
            double obsRadius = std::sqrt(
                std::pow(dynObsSize[j](0) / 2.0, 2) + 
                std::pow(dynObsSize[j](1) / 2.0, 2)
            );
            
            Eigen::Vector3d obstacleVel = dynObsVel[j];
            
            // 在预测地平线内，按时间间隔采样，评估节点与障碍物的接近程度
            for (int n = 0; n <= predictionNum; n += skipFactor) {
                // 预测障碍物在时刻 t = n*ts 的位置
                Eigen::Vector3d predictedObsPos = dynObsPos[j] + static_cast<double>(n * ts) * obstacleVel;
                // linearly decrease to half
                double distThresh = (1 - double(n/predictionNum) * 0.2) * distThreshDynamic; 
                // 计算节点与预测障碍物位置的差异（忽略Z轴）
                Eigen::Vector3d diff = pos - predictedObsPos;
                diff(2) = 0.0;  // 忽略Z轴差异
                
                // 计算实际距离（减去障碍物本身大小）
                double dist = diff.norm() - obsRadius;
                
                // 距离偏差：如果dist < distThresh，说明危险
                double distErr = distThresh - dist;
                
                // 根据接近程度分段计算代价
                // 这个设计来自于B样条的后端优化，用三次多项式进行平滑过度
                if (distErr <= 0) {
                    // 距离足够远，无惩罚
                    // cost += 0;
                } 
                else if (distErr > 0 && distErr <= distThresh) {
                    // 在危险区域内，使用三次惩罚
                    // 这样距离越近，惩罚越大（三次增长）
                    cost += std::pow(distErr, 3);
                } 
                else if (distErr >= distThresh) {
                    // 非常接近，使用更强的二次惩罚
                    // a, b, c 是为了保证平滑过渡的系数
                    double a = 3.0 * distThreshDynamic;
                    double b = -3.0 * std::pow(distThreshDynamic, 2);
                    double c = std::pow(distThreshDynamic, 3);
                    cost += (a * std::pow(distErr, 2) + b * distErr + c);
                }
            }
        }
        
        return cost;
    }

    void KinodynamicAstar::publishKinodynamicAstarPath(const vector<Eigen::Vector3d>& path)
    {
        vector<Eigen::Vector3d> list;
        list = path;
        nav_msgs::Path path_msg;
        path_msg.header.frame_id = "world";
        path_msg.header.stamp = ros::Time::now();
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
            path_msg.poses.push_back(this_pose_stamped);
        }
        kin_SamplePath_pub_.publish(path_msg);
    }

} // namespace cane_planner
