#pragma once
#include <plan_manage/MppiReplayInput.h>
#include <path_searching/mpc_controller.h>
#include <sstream>

namespace cane_planner {
// The recorder copies the sampler only when a replay subscriber is connected.
class MppiReplayAccess {
public:
    static void captureSampler(const MpcController& controller, plan_manage::MppiReplayInput& msg) {
        msg.proposal = controller.warm_start_;
        std::ostringstream state;
        state << controller.rng_ << ' ' << controller.normal_dist_;
        msg.sampling_state = state.str();
    }
    static int baselineNonzero(MpcController controller, const LFPC::Ptr& base, const Eigen::Vector3d& goal,
                               const Eigen::Vector2d& final_goal, double radius, double expected_ess);
    static void restore(MpcController& controller, const plan_manage::MppiReplayInput& msg,
                        int seed, bool margin, bool passing, bool first_only);
};

inline geometry_msgs::Point replayPoint(double x, double y, double z = 0.) {
    geometry_msgs::Point point;
    point.x = x; point.y = y; point.z = z;
    return point;
}

inline void publishReplayInput(ros::Publisher& publisher, plan_manage::MppiReplayInput& msg,
    LFPC& base, const MpcController& controller, const ros::Time& epoch,
    const Eigen::Vector3d& goal, const Eigen::Vector2d& final_goal, double radius,
    const std::vector<Eigen::Vector2d>& reference, const std::vector<ConvexCorridor::Segment>& regions) {
    const auto& evidence = controller.optimizationEvidence();
    if (base.getPhaseTime() != 0. || evidence.passing_iterations.empty()) return;
    const auto& first = evidence.passing_iterations.front();
    if (std::min(first.positive, first.negative) == 0) return;
    msg.header.frame_id = "world";
    msg.header.stamp = epoch;
    msg.observation_age = controller.timedObservationAge();
    const auto com = base.getCOMPos();
    const auto state = base.getState();
    msg.com = replayPoint(com.x(), com.y(), com.z());
    msg.velocity_yaw.x = state[0]; msg.velocity_yaw.y = state[1]; msg.velocity_yaw.z = state[4];
    msg.support_leg = base.getSupportFeet(); msg.step = base.getStepNum();
    msg.goal = replayPoint(goal.x(), goal.y(), goal.z());
    msg.final_goal = replayPoint(final_goal.x(), final_goal.y());
    msg.final_radius = radius;
    for (const auto& p : reference) msg.reference.push_back(replayPoint(p.x(), p.y()));
    for (const auto& region : regions) {
        plan_manage::MppiReplayRegion out;
        out.center = replayPoint(region.center.x(), region.center.y());
        for (const auto& plane : region.halfspaces) {
            geometry_msgs::Vector3 h;
            h.x = plane.normal.x(); h.y = plane.normal.y(); h.z = plane.offset;
            out.halfspaces.push_back(h);
        }
        msg.regions.push_back(out);
    }
    for (const auto& obstacle : controller.timedCollision().obstacles()) {
        plan_manage::MppiReplayPedestrian out;
        out.center = replayPoint(obstacle.center.x(), obstacle.center.y());
        out.velocity.x = obstacle.velocity.x(); out.velocity.y = obstacle.velocity.y();
        for (const auto& p : obstacle.hull) out.hull.push_back(replayPoint(p.x(), p.y()));
        msg.pedestrians.push_back(out);
    }
    msg.positive = first.positive; msg.negative = first.negative;
    msg.weighted_cost = evidence.weighted_costs.front();
    publisher.publish(msg);
}
} // namespace cane_planner
