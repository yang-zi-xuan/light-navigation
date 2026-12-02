#include "common/robomimic_buttons.h"
#include "robomimic/standing_arm.h"
#include "robomimic/startup_pose.h"
#include <iostream>

namespace {
using namespace rm;

// A passive G1 #15 feedback snapshot, in SDK motor order. Both hand envelopes
// overlap lower_body. It is a test input and must never be used as a command.
constexpr Joints captured = {
    .06100982f, -.05465233f, .12023244f, .33732238f, -.34482810f, -.00142895f,
    .02408350f, -.01929407f, .16470693f, .52311301f, -.48732466f, -.01439781f,
    -.67184460f, -.02744470f, -.03435713f,
    .04180098f, -.00511726f, -.28076643f, 1.58423066f, -.74921781f, -.21589582f, -.19748805f,
    .13592508f, -.04956676f, .20781845f, 1.21363056f, -.02303368f, .23218238f, -.18455707f
};

template<class Operation>
void expectRefusal(Operation op, const std::string& text) {
    try { op(); }
    catch (const std::runtime_error& e) {
        require(std::string(e.what()).find(text) != std::string::npos, e.what());
        return;
    }
    throw std::runtime_error("Expected startup refusal containing " + text);
}

void settleFrom(const Joints& start, const Joints& fixed, const StandingClearance& guard) {
    State feedback;
    feedback.q = start;
    StartupPoseTransition transition;
    transition.begin(start, fixed, 0.);
    constexpr double dt = .02;
    for (int tick = 1; tick <= 1500 && !transition.settled(); ++tick) {
        const auto command = transition.advance(feedback, tick * dt);
        for (std::size_t j = 0; j < command.size(); ++j) {
            feedback.dq[j] = (command[j] - feedback.q[j]) / dt;
            require(std::abs(feedback.dq[j]) <= .401f, "Startup command speed exceeded");
        }
        feedback.q = command;
    }
    require(transition.settled() && feedback.q == fixed, "Failed to settle at fixed pose");
    guard.check(feedback.q, fixed);
}

void geometryAndFeedback(const std::string& config, const std::string& model) {
    const auto names = readJson(config + "/planner.json").at("motor_names");
    const auto fixed = readJson(config + "/fixedpose.json").at("default_angles").get<Joints>();
    StandingClearance guard(model, "inspire_dfq", names);
    expectRefusal([&] { guard.check(captured, captured); }, "lower_body");
    settleFrom(captured, fixed, guard);

    // Synthetic pose with 4.7 cm of hand-to-hand envelope overlap. Every
    // torso, pelvis or device volume is at least 4.4 cm clear.
    auto handsOverlap = fixed;
    handsOverlap[15] = handsOverlap[22] = -1.6f;
    handsOverlap[16] = .2f; handsOverlap[23] = -.2f;
    handsOverlap[17] = .3f; handsOverlap[24] = -.3f;
    handsOverlap[18] = handsOverlap[25] = .5f;
    settleFrom(handsOverlap, fixed, guard);
    expectRefusal([&] { guard.check(handsOverlap, handsOverlap); }, "other_arm");
    expectRefusal([&] { guard.check(fixed, captured); }, "clearance");
}

void requireMeasuredArrival() {
    State feedback;
    Joints target{};
    target[3] = .4f;
    StartupPoseTransition transition;
    transition.begin(feedback.q, target, 0.);
    expectRefusal([&] {
        for (int i = 1; i <= 200; ++i) {
            const auto command = transition.advance(feedback, i * .02);
            require(command[3] <= .081f, "Command ran ahead of stationary feedback");
            require(!transition.settled(), "Stationary leg accepted as settled");
        }
    }, "stalled");

    transition.begin(feedback.q, target, 0.);
    feedback.q[4] = -.25f;
    expectRefusal([&] { transition.advance(feedback, .02); }, "feedback");

    feedback.q = target;
    transition.begin(target, target, 0.);
    for (int i = 1; i <= 38; ++i) {
        // A moving ankle breaks the initial settling interval at tick 12.
        feedback.dq[4] = i == 12 ? .3f : 0.f;
        transition.advance(feedback, i * .02);
        if (i <= 26) require(!transition.settled(), "Settled before continuous dwell");
    }
    require(transition.settled(), "Settled feedback did not arm the startup");
    feedback.q[4] += .12f;
    require(!StartupPoseTransition::atRestAt(feedback, target), "Drifting leg still ready");

    // A previous command may lead feedback on re-entry from Planner. Returning
    // toward feedback must make progress even when that lead exceeds 0.08 rad.
    State measured;
    Joints previous{};
    previous[0] = .1f;
    transition.begin(previous, measured.q, 0.);
    const auto towardFeedback = transition.advance(measured, .02);
    require(towardFeedback[0] < previous[0] && towardFeedback[0] > .09f,
            "Re-entry reference stalled or jumped toward feedback");
}

void requireFreshPlannerChord() {
    constexpr std::uint16_t l1 = 1 << 1, f1 = 1 << 6, left = 1 << 15, right = 1 << 13;
    require(roboMimicButtons(l1 | left) == UserCommand::SONIC_PLANNER, "L1+Left mapping");
    require(roboMimicButtons(l1 | right) == UserCommand::SONIC_REARM, "L1+Right mapping");
    require(roboMimicButtons(l1 | left | f1) == UserCommand::PASSIVE, "F1 priority");
    ReadyPlannerButton button;
    require(!button.update(false, true), "Early chord entered planner");
    require(!button.update(true, true), "Held chord started planner on arrival");
    require(!button.update(true, false), "Releasing chord started planner");
    require(button.update(true, true), "Fresh chord after arrival was ignored");
    require(!button.update(true, true), "Held chord repeated");
}

void requireStallDiagnostics(const std::string& config) {
    const auto names = readJson(config + "/planner.json").at("motor_names");
    StartupPoseTransition transition(names);
    State feedback;
    Joints target{};
    target[12] = .6f;
    target[18] = 1.5f;
    transition.begin(feedback.q, target, 0.);
    bool sawStall = false;
    try {
        for (int i = 1; i <= 300; ++i) {
            const auto next = transition.advance(feedback, i * .02);
            feedback.q = next;
            feedback.q[12] = 0;  // The waist stays still while the elbow follows.
        }
    } catch (const std::runtime_error& e) {
        const std::string detail = e.what();
        for (const char* field : {"stalled before settling", "phase=lead_limited",
                                  "step_limiter=waist_yaw_joint(target_rad=0.6000 reference_rad=0.0800 measured_rad=0.0000",
                                  "max_target_error_joint=left_elbow_joint", "velocity_rad_s=",
                                  "elapsed_s=", "no_progress_s="})
            require(detail.find(field) != std::string::npos, detail);
        sawStall = true;
    }
    require(sawStall, "Expected the waist to limit the synchronized trajectory");

    // At the goal the trajectory has no lead limiter. A moving joint can
    // independently prevent settling, even with zero measured position error.
    feedback.q = target;
    feedback.dq[18] = .4f;
    transition.begin(feedback.q, target, 0.);
    transition.advance(feedback, .02);
    try {
        transition.advance(feedback, 3.1);
    } catch (const std::runtime_error& e) {
        const std::string detail = e.what();
        for (const char* field : {"timed out", "phase=settling", "step_limiter=none",
                                  "max_speed_joint=left_elbow_joint", "step_age_s=3.0800"})
            require(detail.find(field) != std::string::npos, detail);
        return;
    }
    throw std::runtime_error("Expected a settling timeout");
}
} // namespace

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    try {
        geometryAndFeedback(argv[1], argv[2]);
        requireMeasuredArrival();
        requireFreshPlannerChord();
        requireStallDiagnostics(argv[1]);
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
