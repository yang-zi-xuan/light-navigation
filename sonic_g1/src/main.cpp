#include "common/robomimic_buttons.h"
#include "interface/IOSDK.h"
#include "interface/motion_handoff.h"
#include "robomimic/planner.h"
#include "robomimic/control_socket.h"
#include "robomimic/standing_arm.h"
#include "robomimic/startup_pose.h"
#include "robomimic/shadow_physics.h"
#include <algorithm>
#include <csignal>
#include <future>
#include <iostream>
#include <thread>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

namespace {
using namespace rm;

volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }

struct Settings {
    bool run = false, shadow = false, graph = false, graphSet = false, release = false, udp = true;
    bool checkHardware = false, skipModelSelfCheck = false;
    int domain = 0, threads = 4;
    std::string interface, backend = "onnx", config = "config", controlSocket;
    std::string qualificationPath, armGeometry, endEffector;
};

Settings arguments(int argc, char** argv) {
    Settings settings;
    bool checkOnly = false;
    for (int i = 1; i < argc; ++i) {
        const std::string name = argv[i];
        auto value = [&] {
            require(i+1 < argc, "Missing value for " + name);
            return std::string(argv[++i]);
        };
        if (name == "--run") settings.run = true;
        else if (name == "--shadow") settings.shadow = true;
        else if (name == "--control-socket") settings.controlSocket = value();
        else if (name == "--check-hardware-gate") settings.checkHardware = true;
        else if (name == "--no-dry-run") settings.skipModelSelfCheck = true;
        else if (name == "--standing-qualification") {
            settings.qualificationPath = value();
            require(!settings.qualificationPath.empty(), "--standing-qualification requires a file path");
        }
        else if (name == "--arm-geometry") settings.armGeometry = value();
        else if (name == "--end-effector") settings.endEffector = value();
        else if (name == "--check-only") { settings.run = false; checkOnly = true; }
        else if (name == "--interface") settings.interface = value();
        else if (name == "--domain") settings.domain = std::stoi(value());
        else if (name == "--backend") settings.backend = value();
        else if (name == "--threads") settings.threads = std::stoi(value());
        else if (name == "--config-dir") settings.config = value();
        else if (name == "--release-motion") settings.release = true;
        else if (name == "--no-target-udp") settings.udp = false;
        else if (name == "--cuda-graph") { settings.graph = true; settings.graphSet = true; }
        else if (name == "--no-cuda-graph") { settings.graph = false; settings.graphSet = true; }
        else throw std::runtime_error("Unknown option: " + name);
    }
    require(settings.backend == "onnx" || settings.backend == "tensorrt", "Unknown backend");
    if (!settings.graphSet) settings.graph = settings.backend == "tensorrt";
    require(!settings.graph || settings.backend == "tensorrt", "CUDA Graph requires TensorRT");
    require(settings.threads >= 1 && settings.threads <= 32 && settings.domain >= 0, "Invalid domain or thread count");
    require(!settings.run || !settings.interface.empty(), "--run requires --interface");
    require(!settings.release ||
            (settings.run && settings.domain == 0 && !settings.shadow && !checkOnly && !settings.checkHardware),
            "--release-motion requires live --run on domain 0");
    require(!settings.run || !settings.shadow, "--run and --shadow are mutually exclusive");
    require(!settings.skipModelSelfCheck ||
            (settings.run && !checkOnly && !settings.checkHardware && !settings.controlSocket.empty()),
            "--no-dry-run requires integrated hardware mode (--run with --control-socket)");
    if (settings.shadow && settings.controlSocket.empty()) settings.controlSocket = "/tmp/g1_sonic_outlet.sock";
    require(settings.controlSocket.empty() || settings.run || settings.shadow,
            "--control-socket requires --shadow or --run");
    if (!settings.controlSocket.empty()) settings.udp = false;
    return settings;
}

class Controller {
    Policy sonic_;
    SonicPlanner planner_;
    PlannerDriver driver_;
    TargetPacket button_;
    std::unique_ptr<TargetServer> targets_;
    const bool enableUdp_;
    std::uint64_t targetSequence_ = 0;
    Output fixedPose_{}, preparationHold_{};
    Joints damping_{};
    bool buttonActive_ = false, buttonHeld_ = false, rearmHeld_ = false, manualLatched_ = false;
    ControlSocket* control_ = nullptr;
    std::unique_ptr<StandingClearance> clearance_;
    std::future<void> previousPlanner_;
    StartupPoseTransition startup_;
    ReadyPlannerButton plannerButton_;
    double motionStarted_ = 0;
    bool startReleased_ = false, plannerNeedsJoin_ = false;
    std::uint64_t outputEpoch_ = 0;
    double lastStickMotion_ = 0.;

    void tickPlanner(const State& state, bool pressed, double time) {
        Eigen::Vector3d stick(state.velocity[0], state.velocity[1], state.velocity[2]);
        TargetPacket packet;
        std::uint64_t sequence = 0;
        if (targets_) packet = targets_->latest(sequence);
        const bool fresh = sequence > targetSequence_;
        if (fresh && packet.hasMove && time - packet.moveStamp < .5) stick = packet.move;
        const double dead = planner_.config().value("dead_zone", .1);
        const bool moving = std::abs(stick.x()) >= dead || std::abs(stick.y()) >= dead || std::abs(stick.z()) > dead;
        if (moving) { lastStickMotion_ = time; buttonActive_ = false; }
        if (pressed) {
            if (buttonActive_) buttonActive_ = false;
            else if (!moving && time-lastStickMotion_ >= .5 && planner_.ready()) {
                buttonActive_ = true;
                fault.clear();
            } else fault = "Center the sticks for 0.5 s before extending";
        }
        if (buttonActive_) {
            if (!fresh) packet = {};
            packet.release = false;
            packet.has[0] = packet.hasRot[0] = true;
            packet.target.p[0] = button_.target.p[0];
            packet.target.q[0] = button_.target.q[0];
        }
        driver_.tick(state, stick, (fresh || buttonActive_) ? &packet : nullptr, output);
    }

    void tickIntegrated(const State& state, bool rearm, double time) {
        const Eigen::Vector3d stick(state.velocity[0], state.velocity[1], state.velocity[2]);
        const double dead = planner_.config().value("dead_zone", .1);
        const bool manual = stick.cwiseAbs().maxCoeff() >= dead;
        if (manual) {
            manualLatched_ = true;
            lastStickMotion_ = time;
        } else if (rearm && time-lastStickMotion_ >= .5) {
            manualLatched_ = false;
        }
        const bool planned = planner_.ready();
        const auto input = control_->sample(planned && !manualLatched_, stateName,
            manualLatched_ ? "manual_takeover" : planned ? "" : "first_plan_pending", time);
        outputEpoch_ = input.epoch;
        if (manualLatched_ && clearance_) driver_.tickVelocity(state, Eigen::Vector3d::Zero(), time, nullptr, output);
        else if (manualLatched_) driver_.tick(state, stick, nullptr, output);
        else driver_.tickVelocity(state, input.velocity, time, &input.targets, output);
        require(planner_.withinJointLimits(output.q), "SONIC predicted command exceeds G1 joint limits");

        Frame feedback;
        feedback.q = state.q;
        const auto measured = planner_.threePoint(feedback);
        if (clearance_) {
            checkClearance(state);
            Frame prediction;
            prediction.q = output.q;
            control_->checkStandingPalms(measured, planner_.threePoint(prediction));
        }
        control_->feedback(&measured, &state.q, &driver_.applied(), !driver_.teleop(), time);
    }

    void notifyUnready(const std::string& reason, double time) {
        outputEpoch_ = 0;
        if (!control_) return;
        control_->sample(false, stateName, reason, time);
        control_->feedback(nullptr, nullptr, nullptr, false, time);
    }

    void prepare(const State& state, double time) {
        require(planner_.withinJointLimits(state.q) && planner_.withinJointLimits(fixedPose_.q),
                "SONIC startup joint position outside G1 limits");
        if (stateName == "sonic_planner") {
            preparationHold_ = output;
            if (!outputIsCurrent()) preparationHold_.q = state.q;
            require(planner_.withinJointLimits(preparationHold_.q), "SONIC startup hold outside G1 limits");
        } else {
            preparationHold_ = {};
            preparationHold_.q = state.q;
            preparationHold_.kd = damping_;
        }
        if (plannerNeedsJoin_) {
            planner_.halt();
            // A previous inference can outlive halt(), including after an F1 stop.
            previousPlanner_ = std::async(std::launch::async, [planner = &planner_] { planner->stop(); });
            plannerNeedsJoin_ = false;
        }
        fault.clear();
        buttonActive_ = false;
        output = preparationHold_;
        startup_.begin(preparationHold_.q, fixedPose_.q, time);
        motionStarted_ = time;
        stateName = "preparing";
    }

    void tickPreparation(const State& state, double time) {
        const auto next = startup_.advance(state, time);
        require(planner_.withinJointLimits(state.q) && planner_.withinJointLimits(next),
                "SONIC startup joint position outside G1 limits");
        output.q = next;
        const float gain = static_cast<float>(std::clamp((time - motionStarted_) / .5, 0., 1.));
        for (std::size_t j = 0; j < next.size(); ++j) {
            output.kp[j] = (1 - gain) * preparationHold_.kp[j] + gain * fixedPose_.kp[j];
            output.kd[j] = (1 - gain) * preparationHold_.kd[j] + gain * fixedPose_.kd[j];
        }
        if (gain == 1.f && startup_.settled()) {
            if (clearance_) clearance_->check(state.q, fixedPose_.q);
            if (previousPlanner_.valid()) {
                if (previousPlanner_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
                previousPlanner_.get();
            }
            stateName = "ready";
        }
    }

public:
    Output output;
    std::string stateName = "passive";
    std::string fault;

    explicit Controller(const Settings& settings)
        : sonic_(settings.config+"/sonic.json", settings.backend, settings.threads, settings.graph),
          planner_(settings.config+"/planner.json", settings.threads, settings.backend),
          driver_(planner_, sonic_),
          button_(TargetServer::parse(Json{{"left", planner_.config().at("button_target")}}.dump(), {})),
          enableUdp_(settings.udp), startup_(planner_.config().at("motor_names")) {
        const Json fixed = readJson(settings.config+"/fixedpose.json");
        damping_ = readJson(settings.config+"/passive.json").at("kds").get<Joints>();
        for (float value : damping_) require(std::isfinite(value) && value >= 0, "Invalid passive gain");
        const auto order = fixed.at("joint2motor_idx").get<std::array<int,29>>();
        for (int i = 0; i < 29; ++i) require(order[i] == i, "Fixed pose must use motor order");
        for (const char* field : {"default_angles", "kps", "kds"})
            for (float value : fixed.at(field).get<Joints>()) require(std::isfinite(value), "Invalid fixed pose");
        for (const char* field : {"kps", "kds"})
            for (float value : fixed.at(field).get<Joints>()) require(value >= 0, "Invalid fixed gains");
        fixedPose_.q = fixed.at("default_angles").get<Joints>();
        fixedPose_.kp = fixed.at("kps").get<Joints>();
        fixedPose_.kd = fixed.at("kds").get<Joints>();
        require(button_.has[0] && button_.hasRot[0], "Button preset requires position and orientation");
        passive();
    }

    void attach(ControlSocket& control, std::unique_ptr<StandingClearance> clearance) {
        control_ = &control;
        clearance_ = std::move(clearance);
    }
    void checkClearance(const State& state) const {
        if (!clearance_ || stateName == "passive") return;
        require(planner_.withinJointLimits(output.q), "SONIC command exceeds G1 joint limits");
        clearance_->check(state.q, output.q);
    }
    bool outputIsCurrent() const { return !control_ || control_->allowsOutput(outputEpoch_); }

    ShadowPhysics startShadow() {
        require(control_, "Missing shadow control socket");
        output = sonic_.defaultOutput();
        ShadowPhysics plant(planner_.config(), output.q);
        plannerNeedsJoin_ = true;
        driver_.start(plant.state(), output);
        stateName = "sonic_planner";
        return plant;
    }

    void check() {
        auto reference = sonic_.defaultOutput();
        State state;
        state.q = reference.q;
        driver_.start(state, reference);
        const auto deadline = now() + 10;
        while (!planner_.ready() && now() < deadline) {
            const auto error = planner_.error();
            require(error.empty(), error);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require(planner_.ready(), "First planner inference timed out");
        driver_.tick(state, Eigen::Vector3d::Zero(), nullptr, reference);
        for (int i = 0; i < 3; ++i) driver_.tick(state, Eigen::Vector3d::Zero(), &button_, reference);
        require(driver_.teleop(), "Three-point mode failed");
        TargetPacket release;
        release.release = true;
        for (int i = 0; i < 100 && driver_.teleop(); ++i)
            driver_.tick(state, Eigen::Vector3d::Zero(), &release, reference);
        require(!driver_.teleop(), "Three-point release failed");
        planner_.stop();
        sonic_.reset(sonic_.defaultOutput());
        std::cout << "SONIC, first planner inference, three-point target and release passed." << std::endl;
    }

    void passive() {
        planner_.halt();
        buttonActive_ = false;
        stateName = "passive";
        output = {};
        output.kd = damping_;
    }

    void tick(const State& state, UserCommand command, std::uint16_t keys, double time) {
        const bool held = (keys & kSonicButtonChord) == kSonicButtonChord;
        const bool pressed = held && !buttonHeld_ && command == UserCommand::SONIC_BUTTON;
        buttonHeld_ = held;
        const bool startPlanner = plannerButton_.update(stateName == "ready",
            (keys & kSonicPlannerChord) == kSonicPlannerChord) && command == UserCommand::SONIC_PLANNER;
        const bool rearmHeld = (keys & kSonicRearmChord) == kSonicRearmChord;
        const bool rearm = rearmHeld && !rearmHeld_ && command == UserCommand::SONIC_REARM;
        rearmHeld_ = rearmHeld;
        if (command == UserCommand::PASSIVE) {
            startReleased_ = false;
            passive();
            notifyUnready("passive_or_low_state_fault", time);
            return;
        }
        try {
            validate(state);
            if (keys == 0) startReleased_ = true;
            if (command == UserCommand::START && startReleased_ &&
                (stateName == "passive" || stateName == "sonic_planner")) {
                startReleased_ = false;
                prepare(state, time);
            }
            if (stateName == "preparing") {
                tickPreparation(state, time);
            } else if (stateName == "ready") {
                require(planner_.withinJointLimits(state.q), "SONIC ready feedback outside G1 limits");
                require(StartupPoseTransition::atRestAt(state, fixedPose_.q),
                        "SONIC startup pose is no longer settled; release and press Start again");
                checkClearance(state);
                if (startPlanner) {
                    if (enableUdp_ && !targets_)
                        targets_ = std::make_unique<TargetServer>(planner_.config().at("target_port").get<int>());
                    if (targets_) targets_->latest(targetSequence_);
                    plannerNeedsJoin_ = true;
                    driver_.start(state, output);
                    lastStickMotion_ = time;
                    manualLatched_ = false;
                    stateName = "sonic_planner";
                }
            }
            if (stateName == "sonic_planner") {
                if (control_) tickIntegrated(state, rearm, time);
                else tickPlanner(state, pressed, time);
                return;
            }
            notifyUnready(fault.empty() ? "operator_not_in_planner" : fault, time);
        } catch (const std::exception& error) {
            fault = error.what();
            startReleased_ = false;
            passive();
            notifyUnready(fault, time);
        }
    }

    void reportStartupHardware(std::ostream& out, const LowlevelState& low, const State& state,
                               const LowlevelCmd& submitted, std::optional<double> submittedAt,
                               double time) const {
        const auto limiter = startup_.stepLimiter();
        const auto farthest = startup_.farthestJoint(state.q);
        if (low.receivedTime > 0) out << " lowstate_age_s=" << time - low.receivedTime;
        else out << " lowstate=unavailable";
        if (submittedAt) out << " local_prepare_submit_age_s=" << time - *submittedAt;
        else out << " local_prepare_submit=unavailable";
        const auto append = [&](const char* label, std::size_t j) {
            const auto& measured = low.motorState[j];
            out << ' ' << label << "(motor_id=" << j;
            if (low.receivedTime > 0)
                out << " tau_est_Nm=" << measured.tauEst << " voltage_V=" << measured.voltage;
            if (submittedAt) {
                const auto& m = submitted.motorCmd[j];
                out << " local_submit_q_rad=" << m.q << " kp=" << m.Kp << " kd=" << m.Kd;
            }
            out << ')';
        };
        if (limiter) append("limiter_sample", *limiter);
        if (limiter && *limiter == farthest) out << " max_error_sample=same_as_limiter";
        else append("max_error_sample", farthest);
    }

    void report() const {
        if (stateName == "sonic_planner") {
            std::cout << "[sonic_planner] observation_ms=" << sonic_.observationMs
                      << " inference_ms=" << sonic_.inferenceMs << " planner_ms=" << planner_.lastInferenceMs.load()
                      << " upper=" << (driver_.teleop() ? "targets" : "planner")
                      << " left_button=" << (buttonActive_ ? "active" : "idle") << std::endl;
        }
    }
};

void runOnRobot(Controller& controller, const Settings& settings) {
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    // Release the shared factory after IOSDK and the RPC client are destroyed.
    auto* channels = unitree::robot::ChannelFactory::Instance();
    channels->Init(settings.domain, settings.interface);
    struct ChannelCleanup {
        unitree::robot::ChannelFactory* channels;
        ~ChannelCleanup() { channels->Release(); }
    } cleanup{channels};
    if (settings.release || !settings.controlSocket.empty()) {
        unitree::robot::b2::MotionSwitcherClient client;
        client.SetTimeout(5.0f);
        client.Init();
        handoffMotionService(client, settings.release, running);
    }
    if (!running) return;
    IOSDK io;
    LowlevelState low;
    LowlevelCmd command;
    LowlevelCmd lastPreparationCommand;
    std::optional<double> preparationSubmittedAt;
    std::string stateName, fault;
    auto next = std::chrono::steady_clock::now();
    unsigned ticks = 0;
    while (running) {
        const double time = now();
        io.recvState(&low);
        State state;
        for (int i = 0; i < 29; ++i) {
            state.q[i] = low.motorState[i].q;
            state.dq[i] = low.motorState[i].dq;
        }
        std::copy_n(low.imu.quaternion, 4, state.quat.begin());
        std::copy_n(low.imu.gyroscope, 3, state.omega.begin());
        state.velocity = {low.userValue.ly, low.userValue.lx, low.userValue.rx};
        const bool stale = low.receivedTime <= 0 || time - low.receivedTime > .1;
        controller.tick(state, stale ? UserCommand::PASSIVE : low.userCmd, low.remoteKeys, time);
        for (int i = 0; i < 29; ++i) {
            auto& motor = command.motorCmd[i];
            motor.mode = 1;
            motor.q = controller.output.q[i];
            motor.dq = motor.tau = 0;
            motor.Kp = controller.output.kp[i];
            motor.Kd = controller.output.kd[i];
        }
        if (controller.outputIsCurrent()) {
            io.sendCmd(&command);
            if (controller.stateName == "preparing") {
                lastPreparationCommand = command;
                preparationSubmittedAt = now();
            }
        }
        const bool preparationFailed = stateName == "preparing" && controller.stateName == "passive";
        if (stateName != controller.stateName) {
            stateName = controller.stateName;
            std::cout << "State: " << stateName << std::endl;
        }
        if (fault != controller.fault) {
            fault = controller.fault;
            if (!fault.empty()) {
                std::ostringstream line;
                line << fault;
                if (preparationFailed)
                    controller.reportStartupHardware(line, low, state, lastPreparationCommand,
                                                     preparationSubmittedAt, now());
                std::cerr << line.str() << std::endl;
            }
        }
        if (controller.stateName != "preparing") preparationSubmittedAt.reset();
        if (++ticks % 50 == 0) controller.report();
        next = std::max(next + std::chrono::milliseconds(20), std::chrono::steady_clock::now());
        std::this_thread::sleep_until(next);
    }
}

void runShadow(Controller& controller) {
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    auto plant = controller.startShadow();
    Output applied = controller.output;
    auto next = std::chrono::steady_clock::now();
    unsigned ticks = 0;
    std::cout << "SONIC shadow mode: MuJoCo flat-floor feedback, DDS closed." << std::endl;
    while (running) {
        controller.tick(plant.state(), UserCommand::NONE, 0, now());
        if (controller.outputIsCurrent()) applied = controller.output;
        plant.advance(applied);
        if (++ticks % 50 == 0) controller.report();
        next = std::max(next + std::chrono::milliseconds(20), std::chrono::steady_clock::now());
        std::this_thread::sleep_until(next);
    }
}
}

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--help") {
            std::cout << "sonic_planner [--check-only | --run --interface NAME]\n"
                         "  --backend onnx|tensorrt --config-dir PATH --threads N --domain N\n"
                         "  --release-motion --no-target-udp --no-cuda-graph\n"
                         "  --shadow [--control-socket PATH] | --check-hardware-gate\n"
                         "  Integrated motors: --arm-geometry FILE --end-effector NAME [--standing-qualification FILE]\n"
                         "  --no-dry-run skips the startup model self-check for integrated hardware\n"
                         "Controls: Start=prepare startup pose, wait for ready, L1+Left=start planner, "
                         "L1+Right=resume arm control, L1+Y=left palm, F1=damping\n";
            return 0;
        }
        const auto settings = arguments(argc, argv);
        std::optional<StandingArmLimits> standing;
        std::unique_ptr<StandingClearance> clearance;
        if (settings.checkHardware || (settings.run && !settings.controlSocket.empty())) {
            require(!settings.armGeometry.empty() && !settings.endEffector.empty(),
                    "Integrated SONIC requires --arm-geometry and --end-effector");
            standing = loadStandingArmLimits(settings.qualificationPath, settings.config, settings.armGeometry,
                                             settings.endEffector, settings.backend);
            const auto planner = readJson(settings.config + "/planner.json");
            clearance = std::make_unique<StandingClearance>(settings.armGeometry, settings.endEffector,
                                                            planner.at("motor_names"));
            if (settings.checkHardware) {
                std::cout << "Stationary SONIC limits: "
                          << (standing->fromSiteRecord ? "site record" : "built-in defaults")
                          << ", hand: " << settings.endEffector << ". DDS closed." << std::endl;
                return 0;
            }
        }
        if (settings.run) std::cout << "正在加载 SONIC 模型。" << std::endl;
        Controller controller(settings);
        if (settings.skipModelSelfCheck)
            std::cout << "Skipping startup model self-check (--no-dry-run)." << std::endl;
        else
            controller.check();
        std::unique_ptr<ControlSocket> control;
        if (!settings.controlSocket.empty()) {
            control = std::make_unique<ControlSocket>(settings.controlSocket, settings.shadow, standing);
            controller.attach(*control, std::move(clearance));
        }
        if (settings.shadow) runShadow(controller);
        else if (settings.run) runOnRobot(controller, settings);
        else std::cout << "Offline only. DDS and command sockets stayed closed." << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << std::endl;
        return 1;
    }
}
