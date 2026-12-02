#include "robomimic/standing_arm.h"
#include "navigation_bridge/arm_kinematics.hpp"
#include <cmath>
#include <fstream>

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

struct StandingClearance::Impl { arm::Model model; };

StandingClearance::StandingClearance(const std::string& file, const std::string& effector, const Json& names)
    : impl_(std::make_unique<Impl>(Impl{arm::Model::load(file, effector)})) {
    require(impl_->model.firstMotor() == 12 && names.size() == 29, "Unexpected G1 arm motor layout");
    for (int j=0; j<arm::kJoints; ++j)
        require(names.at(12+j) == impl_->model.jointName(j)+"_joint", "SONIC arm motor order mismatch");
}
StandingClearance::~StandingClearance() = default;

void StandingClearance::check(const Joints& measured, const Joints& command) const {
    const auto& model = impl_->model;
    arm::Config start{}, finish{};
    double delta = 0;
    for (int i=0; i<arm::kJoints; ++i) {
        start[i] = measured[12+i]; finish[i] = command[12+i];
        delta = std::max(delta, std::abs(finish[i]-start[i]));
    }
    require(model.withinLimits(start) && model.withinLimits(finish), "SONIC arm or waist limit");
    const int steps = std::max(1, static_cast<int>(std::ceil(delta/model.limits().max_check_step)));
    for (int s=0; s<=steps; ++s) {
        arm::Config sample;
        for (int i=0; i<arm::kJoints; ++i) sample[i] = start[i]+(finish[i]-start[i])*s/steps;
        for (const auto& gap : model.clearances(sample))
            if (!(gap.second >= 0)) throw std::runtime_error("SONIC swept arm clearance: "+gap.first);
    }
}
}
