// Replay one serialized support-boundary input under the parameters saved by the recorder.
#include <mppi_replay_capture.h>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <ros/serialization.h>

using namespace cane_planner;

// The normal controller only reports a nonzero-weight count when grouping is enabled.
// Recompute baseline weights offline and cross-check their ESS against plan().
int MppiReplayAccess::baselineNonzero(MpcController controller, const LFPC::Ptr& base,
    const Eigen::Vector3d& goal, const Eigen::Vector2d& final_goal, double radius, double expected_ess) {
    controller.timed_root_ = base->getCOMPos().head<2>();
    controller.timed_root_yaw_ = base->getNextIterState().z();
    controller.footprint_local_ = HumanCaneFootprint::relative(controller.cfg_.footprint, 0.);
    controller.prepareCorridorBoundary();
    auto mean = controller.warm_start_;
    if (mean.empty()) mean.assign(controller.cfg_.horizon_steps, 0.);
    std::vector<double> costs;
    for (const auto& sample : controller.sampleSequences(mean, {})) {
        const auto r = controller.rolloutSequence(*base, sample, goal, &final_goal, radius);
        costs.push_back(r.valid ? r.cost : std::numeric_limits<double>::infinity());
    }
    const auto weights = controller.computeWeights(costs);
    double squares = 0.;
    for (const double w : weights) squares += w*w;
    if (std::abs((squares > 0. ? 1./squares : 0.) - expected_ess) > 1e-10)
        throw std::runtime_error("Baseline weight audit failed");
    return std::count_if(weights.begin(), weights.end(), [](double w){ return w > 0.; });
}

void MppiReplayAccess::restore(MpcController& controller, const plan_manage::MppiReplayInput& msg,
                        int seed, bool margin, bool passing, bool first_only) {
    controller.warm_start_ = msg.proposal;
    if (seed < 0) {
        std::istringstream state(msg.sampling_state);
        if (!(state >> controller.rng_ >> controller.normal_dist_))
            throw std::runtime_error("Invalid captured sampler");
    } else {
        controller.rng_.seed(seed);
        controller.normal_dist_.reset();
    }
    controller.cfg_.margin_cost_enable = margin;
    controller.cfg_.passing_mode_enable = passing;
    if (first_only) controller.cfg_.mpc_iters = 1;
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "mppi_snapshot_replay");
    if (argc != 3) return 2;
    std::ifstream file(argv[1], std::ios::binary);
    std::vector<uint8_t> bytes{std::istreambuf_iterator<char>(file), {}};
    if (bytes.empty()) throw std::runtime_error("Missing replay input");
    ros::serialization::IStream stream(bytes.data(), bytes.size());
    plan_manage::MppiReplayInput input;
    ros::serialization::deserialize(stream, input);
    if (stream.getLength() || input.header.frame_id != "world" ||
        (input.support_leg != LEFT_LEG && input.support_leg != RIGHT_LEG))
        throw std::runtime_error("Invalid support-boundary input");

    ros::NodeHandle nh("~");
    if (!nh.hasParam("lfpc") || !nh.hasParam("mpc") || !nh.hasParam("human_cane"))
        throw std::runtime_error("Load the captured config before replay");
    auto base = std::make_shared<LFPC>();
    base->initializeModel(nh);
    // reset() flips the supplied support foot. Recreate the active support at the captured boundary.
    base->reset({input.velocity_yaw.x, input.velocity_yaw.y, input.velocity_yaw.z},
                {input.com.x, input.com.y, input.com.z}, input.support_leg == LEFT_LEG ? RIGHT_LEG : LEFT_LEG, input.step);
    MpcController original;
    original.setParam(nh);
    std::vector<ConvexCorridor::Segment> regions;
    for (const auto& source : input.regions) {
        ConvexCorridor::Segment region;
        region.center = {source.center.x, source.center.y};
        for (const auto& h : source.halfspaces)
            region.halfspaces.push_back({{h.x,h.y},h.z});
        regions.push_back(std::move(region));
    }
    original.setConvexCorridor(regions);
    std::vector<TimedPedestrianCollision::Obstacle> people;
    for (const auto& p : input.pedestrians) {
        TimedPedestrianCollision::Obstacle person;
        person.center = {p.center.x, p.center.y};
        person.velocity = {p.velocity.x, p.velocity.y};
        for (const auto& vertex : p.hull) person.hull.emplace_back(vertex.x,vertex.y);
        people.push_back(std::move(person));
    }
    if (!original.setTimedPedestrians(people, input.observation_age))
        throw std::runtime_error("Invalid captured pedestrian observation");
    if (regions.empty() || people.empty() || input.observation_age < 0.)
        throw std::runtime_error("Incomplete bilateral snapshot");
    const Eigen::Vector3d goal(input.goal.x,input.goal.y,input.goal.z);
    const Eigen::Vector2d final_goal(input.final_goal.x,input.final_goal.y);
    auto run = [&](int seed, bool margin, bool passing, bool first_only) {
        MpcController controller = original;
        MppiReplayAccess::restore(controller,input,seed,margin,passing,first_only);
        controller.plan(base,goal,&final_goal,input.final_radius);
        return controller.optimizationEvidence();
    };

    // Audit the original proposal AND the original RNG stream before trying new seeds.
    const auto live = run(-1, nh.param("mpc/margin_cost_enable",false), true, true);
    const auto& audit = live.passing_iterations.at(0);
    const auto cost = live.weighted_costs.at(0);
    if (audit.positive != input.positive || audit.negative != input.negative ||
        !(cost == input.weighted_cost || std::abs(cost-input.weighted_cost) < 1e-10))
        throw std::runtime_error("Replay disagrees with the live first iteration");

    std::ofstream out(argv[2]);
    if (!out) throw std::runtime_error("Cannot write replay results");
    out << "seed,margin,passing,positive,negative,neutral,selected,first_nonzero,first_ess,"
           "first_checks,first_rejects,all_checks,all_rejects,final_valid\n" << std::setprecision(17);
    for (int seed=0; seed<10; ++seed) {
        const auto labels = run(seed,false,true,true).passing_iterations.at(0);
        for (bool margin : {false,true}) for (bool passing : {false,true}) {
            const auto first = run(seed,margin,passing,true);
            const auto full = run(seed,margin,passing,false);
            const auto mode = passing ? first.passing_iterations.at(0).selected_mode : 0;
            int nonzero;
            if (passing) nonzero = first.passing_iterations.at(0).weighted_samples;
            else {
                MpcController baseline = original;
                MppiReplayAccess::restore(baseline,input,seed,margin,false,true);
                nonzero = MppiReplayAccess::baselineNonzero(baseline,base,goal,final_goal,input.final_radius,
                                                            first.effective_samples);
            }
            out << seed << ',' << margin << ',' << passing << ',' << labels.positive << ',' << labels.negative
                << ',' << first.valid-labels.positive-labels.negative << ',' << mode << ',' << nonzero
                << ',' << first.effective_samples << ',' << first.weighted_checks << ',' << first.weighted_rejects
                << ',' << full.weighted_checks << ',' << full.weighted_rejects << ',' << full.reroll_valid << '\n';
        }
    }
    return out.good() ? 0 : 1;
}
