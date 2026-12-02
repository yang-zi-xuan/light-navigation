#include "common/robomimic_buttons.h"
#include "default_pose_return.hpp"
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using Joints = std::array<float, 29>;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void checkPose(const Joints& reference, const Joints& start, const Joints& goal, float weight) {
    for (std::size_t j = 0; j < goal.size(); ++j) {
        const float expected = start[j] + weight * (goal[j] - start[j]);
        check(std::abs(reference[j] - expected) < 1e-6f, "Unexpected return reference");
    }
}

void shortReturn() {
    Joints measured{}, goal{}, reference{};
    measured[0] = .25f;
    goal[0] = -.125f;
    g1::DefaultPoseReturn motion;
    motion.begin(measured, goal, 10.);
    check(!motion.sample(10., reference), "Return completed on Start");
    checkPose(reference, measured, goal, 0.f);
    check(!motion.sample(10.75, reference), "Minimum three-second duration was shortened");
    checkPose(reference, measured, goal, .15625f);
    check(!motion.sample(12.25, reference), "Return completed before three seconds");
    checkPose(reference, measured, goal, .84375f);
    check(motion.sample(13., reference), "Return did not complete after three seconds");
    checkPose(reference, measured, goal, 1.f);

    motion.begin(goal, goal, 20.);
    check(!motion.sample(22.99, reference), "Identical endpoints lost minimum duration");
    check(motion.sample(23., reference), "Identical endpoints failed to enter hold");
    checkPose(reference, goal, goal, 1.f);
}

void longReturnWithStationaryFeedback() {
    Joints feedback{}, goal{}, reference{};
    feedback[0] = -.25f;
    goal[0] = .25f;
    feedback[28] = 1.f;
    goal[28] = -1.f;
    const Joints captured = feedback;

    g1::DefaultPoseReturn motion;
    motion.begin(feedback, goal, 30.);
    // The last axis travels two radians, giving the old controller's ten-second duration.
    check(!motion.sample(32.5, reference), "Long return completed early");
    checkPose(reference, captured, goal, .15625f);
    check(!motion.sample(35., reference), "Motion duration used the wrong joint");
    checkPose(reference, captured, goal, .5f);
    check(!motion.sample(39.99, reference), "Return completed before the last phase");
    check(motion.sample(40., reference), "Stationary feedback prevented hold");
    checkPose(reference, captured, goal, 1.f);
    check(motion.sample(80., reference), "Completed trajectory left hold");
    checkPose(reference, captured, goal, 1.f);
}

void plannerButtonAfterReturn() {
    constexpr std::uint16_t left = (1u << 1) | (1u << 15);
    constexpr std::uint16_t right = (1u << 1) | (1u << 13);
    check(roboMimicButtons(left) == UserCommand::SONIC_PLANNER, "L1+Left mapping");
    check(roboMimicButtons(right) == UserCommand::SONIC_REARM, "L1+Right mapping");
    check(roboMimicButtons(left | (1u << 6)) == UserCommand::PASSIVE, "F1 priority");

    rm::ReadyPlannerButton button;
    check(!button.update(false, true), "Early chord started Planner");
    check(!button.update(true, true), "Held chord started Planner on arrival");
    check(!button.update(true, false), "Released chord started Planner");
    check(button.update(true, true), "Fresh chord failed after hold");
    check(!button.update(true, true), "Held chord started Planner twice");
}

void legacyServoReference() {
    // With q=.25, dq=.5, Kp=10, Kd=2 and a 4 Nm limit the admissible
    // reference interval is [-.05, .75] radians.
    const auto servo = [](float reference) {
        return g1::servoPosition(.25f, .5f, reference, 10.f, 2.f, 4.f);
    };
    check(std::abs(servo(-1.f) + .05f) < 1e-6f, "Negative torque limit");
    check(std::abs(servo(1.f) - .75f) < 1e-6f, "Positive torque limit");
    check(servo(.5f) == .5f, "In-range reference changed");
    check(g1::servoPosition(.25f, .5f, 1.f, 0.f, 2.f, 4.f) == 1.f,
          "Zero stiffness must preserve the reference");
}
} // namespace

int main() {
    try {
        shortReturn();
        longReturnWithStationaryFeedback();
        plannerButtonAfterReturn();
        legacyServoReference();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
