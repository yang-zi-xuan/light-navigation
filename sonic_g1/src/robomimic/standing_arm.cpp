#include "robomimic/standing_arm.h"
#include "navigation_bridge/arm_kinematics.hpp"
#include <cmath>
#include <fstream>
#include <optional>

namespace rm {
namespace arm = navigation_bridge::arm;

StandingArmLimits loadStandingArmLimits(const std::string& path, const std::string& config,
                                        const std::string& geometry, const std::string& effector,
                                        const std::string& backend) {
    if (path.empty()) return {};
    require(std::ifstream(path).good(), "Specified SONIC standing arm record missing: " + path);
    const auto record = readJson(path);
    std::ifstream serialFile("/sys/firmware/devicetree/base/serial-number");
    std::string serial;
    std::getline(serialFile, serial, '\0');
    require(!serial.empty() && record.at("robot_serial") == serial &&
            record.at("scope") == "stationary_sonic_palm" && record.at("end_effector") == effector &&
            record.at("backend") == backend, "SONIC acceptance does not match this robot, hand or backend");
    const auto& hashes = record.at("sha256");
    require(hashes.at("executable") == sha256("/proc/self/exe") &&
            hashes.at("hand_geometry") == sha256(geometry), "SONIC build or hand geometry changed");
    for (const char* name : {"sonic.json","planner.json","fixedpose.json","passive.json"})
        require(hashes.at(name) == sha256(config + "/" + name), "SONIC configuration changed");
    const auto planner = readAssetConfig(config + "/planner.json", {"xml"});
    require(hashes.at("kinematics") == sha256(planner.at("xml").get<std::string>()),
            "SONIC robot kinematics changed");
    for (const char* check : {"exclusive_motor_owner","stationary_sweep","handheld_takeover","damping_stop"})
        require(record.at("verified").at(check) == true, std::string("SONIC field validation pending: ")+check);
    auto number = [&](const char* name, double maximum, bool zeroAllowed = false) {
        const auto& value = record.at(name);
        require(value.is_number(), std::string("Invalid SONIC acceptance field: ")+name);
        const double v = value.get<double>();
        require(std::isfinite(v) && (zeroAllowed ? v >= 0 : v > 0) && v <= maximum,
                std::string("Invalid SONIC acceptance field: ")+name);
        return v;
    };
    StandingArmLimits limits{number("palm_radius_m", .15), number("palm_speed_m_s", .10),
                             number("palm_rotation_rad", .5, true), number("position_tolerance_m", .02),
                             number("orientation_tolerance_rad", .15)};
    require(limits.positionTolerance < limits.radius, "SONIC acceptance tolerance exceeds reach");
    if (record.contains("simultaneous_hands"))
        limits.simultaneous = record.at("simultaneous_hands").get<bool>();
    number("control_cycle_p99_ms", 20.);
    limits.fromSiteRecord = true;
    return limits;
}

namespace {
using Gaps = std::vector<std::pair<std::string, double>>;

arm::Config armAngles(const Joints& q) {
    arm::Config angles;
    std::copy_n(q.begin() + 12, angles.size(), angles.begin());
    return angles;
}

// Each arm must clear each body volume independently. The shared inter-arm
// clearance is computed by the model for both sides.
Gaps startupGaps(const arm::Model& model, const arm::Config& q, bool initial = false) {
    Gaps result;
    for (int side = 0; side < 2; ++side) {
        for (auto gap : model.clearances(q, side)) {
            if (gap.first == "other_arm" && side == 1) continue;
            const bool canRetreat = gap.first == "lower_body" || gap.first == "torso";
            if (gap.first != "other_arm")
                gap.first.insert(0, side == 0 ? "left " : "right ");
            if (initial && gap.second < 0 && !canRetreat)
                throw std::runtime_error("SONIC startup clearance: " + gap.first);
            result.push_back(std::move(gap));
        }
    }
    return result;
}

// The caller has already checked the first point. Include the last point.
template<class Visit>
std::string sweep(const arm::Model& model, const arm::Config& from,
                  const arm::Config& to, Visit visit) {
    double delta = 0;
    for (size_t i = 0; i < from.size(); ++i)
        delta = std::max(delta, std::abs(to[i] - from[i]));
    const int count = static_cast<int>(std::ceil(delta / model.limits().max_check_step));
    for (int step = 1; step <= count; ++step) {
        arm::Config q;
        for (size_t i = 0; i < q.size(); ++i)
            q[i] = from[i] + (to[i] - from[i]) * step / count;
        auto blocked = visit(q);
        if (!blocked.empty()) return blocked;
    }
    return {};
}

std::string checkLeg(const arm::Model& model, arm::PathClearance& progress,
                     const arm::Config& from, const arm::Config& to) {
    return sweep(model, from, to, [&](const arm::Config& q) {
        return progress.step(startupGaps(model, q));
    });
}

struct StartupHistory {
    StartupHistory(const arm::Config& start, const Gaps& gaps)
        : lastMeasured(start), measured(gaps), command(gaps) {}
    arm::Config lastMeasured;
    arm::PathClearance measured, command;
};
}

struct StandingClearance::Impl {
    arm::Model model;
    std::optional<StartupHistory> startup;
};

StandingClearance::StandingClearance(const std::string& file, const std::string& effector, const Json& names)
    : impl_(std::make_unique<Impl>(Impl{arm::Model::load(file, effector), std::nullopt})) {
    require(impl_->model.firstMotor() == 12 && names.size() == 29, "Unexpected G1 arm motor layout");
    for (int j=0; j<arm::kJoints; ++j)
        require(names.at(12+j) == impl_->model.jointName(j)+"_joint", "SONIC arm motor order mismatch");
}
StandingClearance::~StandingClearance() = default;

std::vector<Joints> StandingClearance::planStartup(const Joints& measured, const Joints& fixed) {
    const auto& model = impl_->model;
    impl_->startup.reset();
    const auto start = armAngles(measured);
    const auto finish = armAngles(fixed);
    require(model.withinLimits(start), "SONIC startup measured arm or waist limit");
    check(fixed, fixed);
    const auto initial = startupGaps(model, start, true);
    auto progress = arm::PathClearance(initial);
    const auto blocked = checkLeg(model, progress, start, finish);
    std::vector<Joints> route;
    if (!blocked.empty()) {
        // First move just the shoulder rolls outward. The pelvis, legs and
        // remaining arm joints hold their measured angles at this waypoint.
        for (float spread : {0.18f, 0.35f, 0.55f}) {
            Joints waypoint = measured;
            waypoint[16] = std::max(measured[16], fixed[16] + spread);
            waypoint[23] = std::min(measured[23], fixed[23] - spread);
            const auto midway = armAngles(waypoint);
            if (!model.withinLimits(midway) || midway == start) continue;
            arm::PathClearance via(initial);
            if (checkLeg(model, via, start, midway).empty() &&
                checkLeg(model, via, midway, finish).empty()) {
                route.push_back(waypoint);
                break;
            }
        }
        require(!route.empty(), "SONIC startup has no clear route: " + blocked);
    }
    impl_->startup.emplace(start, initial);
    route.push_back(fixed);
    return route;
}

void StandingClearance::checkStartup(const Joints& measured, const Joints& commanded) {
    require(impl_->startup.has_value(), "SONIC startup route missing");
    const auto& model = impl_->model;
    const auto feedback = armAngles(measured);
    const auto command = armAngles(commanded);
    require(model.withinLimits(feedback) && model.withinLimits(command), "SONIC arm or waist limit");
    auto& history = *impl_->startup;
    auto blocked = checkLeg(model, history.measured, history.lastMeasured, feedback);
    if (blocked.empty()) {
        auto preview = history.measured;
        blocked = checkLeg(model, preview, feedback, command);
    }
    if (blocked.empty()) blocked = history.command.step(startupGaps(model, command));
    require(blocked.empty(), "SONIC startup clearance: " + blocked);
    history.lastMeasured = feedback;
}

void StandingClearance::check(const Joints& measured, const Joints& command) const {
    const auto& model = impl_->model;
    const auto start = armAngles(measured);
    const auto finish = armAngles(command);
    require(model.withinLimits(start) && model.withinLimits(finish), "SONIC arm or waist limit");
    const auto strict = [&](const arm::Config& q) {
        for (const auto& gap : model.clearances(q))
            if (!(gap.second >= 0)) return gap.first;
        return std::string{};
    };
    auto blocked = strict(start);
    if (blocked.empty()) blocked = sweep(model, start, finish, strict);
    require(blocked.empty(), "SONIC swept arm clearance: " + blocked);
}
}
