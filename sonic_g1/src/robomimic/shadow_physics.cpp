#include "robomimic/shadow_physics.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace rm {
ShadowPhysics::ShadowPhysics(const Json& config, const Joints& initial) {
    char error[1024]{};
    const auto file = config.at("xml").get<std::string>();
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parseXML(file.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
    require(bool(spec), std::string("Shadow G1 scene: ") + error);
    auto* world = mjs_findBody(spec.get(), "world");
    require(world, "Missing MuJoCo world");
    auto* floor = mjs_addGeom(world, nullptr);
    floor->type = mjGEOM_PLANE;
    floor->size[2] = .1;
    floor->conaffinity = 2;
    // Four sole contacts per foot. The FK model supplies the body inertias,
    // joint ranges and actuator force limits.
    for (const char* name : {"left_ankle_roll_link", "right_ankle_roll_link"}) {
        auto* foot = mjs_findBody(spec.get(), name);
        require(foot, std::string("Missing shadow foot: ") + name);
        for (double x : {-.05, .13}) for (double y : {-.025, .025}) {
            auto* sole = mjs_addGeom(foot, nullptr);
            sole->type = mjGEOM_SPHERE;
            sole->pos[0] = x;
            sole->pos[1] = y;
            sole->pos[2] = -.025;
            sole->size[0] = .01;
            sole->contype = 2;
            sole->conaffinity = 1;
        }
    }
    model_.reset(mj_compile(spec.get(), nullptr));
    if (!model_) throw std::runtime_error(std::string("Compile shadow G1: ") + mjs_getError(spec.get()));
    data_.reset(mj_makeData(model_.get()));
    require(bool(data_), "Allocate shadow G1 simulation");
    require(model_->nq == 36 && model_->nv == 35 && model_->jnt_type[0] == mjJNT_FREE,
            "Unexpected G1 floating-base layout");
    substeps_ = static_cast<int>(std::lround(.02/model_->opt.timestep));
    require(substeps_ > 0 && std::abs(substeps_*model_->opt.timestep-.02) < 1e-8,
            "Shadow timestep must divide the 20 ms controller period");
    const auto& names = config.at("motor_names");
    require(names.size() == joints_.size(), "Expected 29 shadow joint names");
    for (size_t i = 0; i < joints_.size(); ++i) {
        int id = mj_name2id(model_.get(), mjOBJ_JOINT, names[i].get<std::string>().c_str());
        require(id > 0 && model_->jnt_type[id] == mjJNT_HINGE &&
                model_->jnt_actfrcrange[2*id] < 0 && model_->jnt_actfrcrange[2*id+1] > 0,
                "Missing G1 shadow hinge or actuator force range");
        joints_[i] = id;
        data_->qpos[model_->jnt_qposadr[id]] = initial[i];
    }
    mj_forward(model_.get(), data_.get());
    double minimum = std::numeric_limits<double>::infinity();
    for (int i = 0; i < model_->ngeom; ++i)
        if (model_->geom_contype[i] == 2 && model_->geom_type[i] == mjGEOM_SPHERE)
            minimum = std::min(minimum, data_->geom_xpos[3*i+2]-model_->geom_size[3*i]);
    require(std::isfinite(minimum), "Missing shadow sole contacts");
    data_->qpos[2] -= minimum;
    mj_forward(model_.get(), data_.get());
}

State ShadowPhysics::state() const {
    State s;
    s.previousCommand = previousCommand_;
    s.feedbackTime = data_->time;
    s.feedbackTick = static_cast<std::uint32_t>(std::llround(data_->time/.02));
    for (size_t i = 0; i < joints_.size(); ++i) {
        const int id = joints_[i];
        s.q[i] = data_->qpos[model_->jnt_qposadr[id]];
        s.dq[i] = data_->qvel[model_->jnt_dofadr[id]];
    }
    // A free joint's angular velocity is in the local body frame.
    std::copy_n(data_->qpos+3, 4, s.quat.begin());
    std::copy_n(data_->qvel+3, 3, s.omega.begin());
    return s;
}

void ShadowPhysics::advance(const Output& command) {
    previousCommand_.q=command.q;
    ++previousCommand_.sequence;
    previousCommand_.time=data_->time;
    previousCommand_.positionMode=std::all_of(command.kp.begin(),command.kp.end(),[](float kp){return kp>0;});
    for (int step = 0; step < substeps_; ++step) {
        for (size_t i = 0; i < joints_.size(); ++i) {
            const int id = joints_[i], dof = model_->jnt_dofadr[id];
            const double torque = command.kp[i]*(command.q[i]-data_->qpos[model_->jnt_qposadr[id]])
                                - command.kd[i]*data_->qvel[dof];
            data_->qfrc_applied[dof] = std::clamp(torque, model_->jnt_actfrcrange[2*id],
                                                  model_->jnt_actfrcrange[2*id+1]);
        }
        mj_step(model_.get(), data_.get());
    }
}
}
