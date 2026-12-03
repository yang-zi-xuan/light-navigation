#include "g1_spatial_memory/memory.hpp"
#include "g1_spatial_memory/spin_readonly.hpp"
#include "rcl/error_handling.h"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
using namespace g1_spatial_memory;
using namespace std::chrono_literals;

void require(bool condition, const char* detail) {
    if (!condition) throw std::logic_error(detail);
}

void recover_then_propagate() {
    Config cfg;
    cfg.capacity=8;
    Memory memory(cfg);
    PointId saved;
    std::uint64_t revision=0;
    unsigned calls=0, dropped=0;
    auto node=std::make_shared<rclcpp::Node>("test_readonly_reply_loss");
    rclcpp::executors::SingleThreadedExecutor executor;
    auto timer=node->create_wall_timer(1ms,[&]{
        ++calls;
        if (calls==1) {
            require(memory.begin_frame(1,{}),"initial frame missing");
            saved=memory.insert({1,2,1}).value();
            revision=memory.stats().revision;
            // Foxy builds RCLError from the calling thread's rcl error state.
            RCL_SET_ERROR_MSG("injected reply delivery failure");
            rclcpp::exceptions::throw_from_rcl_error(RCL_RET_ERROR,"failed to send response");
        }
        require(calls==2 && dropped==1,"wrong number of recovered callbacks");
        const auto point=memory.locate(saved);
        require(point && point->position.x==1 && point->position.y==2 && point->position.z==1 &&
                memory.stats().revision==revision && memory.stats().session==saved.session,
                "reply loss reset prior memory or changed point identity");
        RCL_SET_ERROR_MSG("injected take failure");
        rclcpp::exceptions::throw_from_rcl_error(RCL_RET_ERROR,"failed to take request");
    });
    executor.add_node(node);
    try {
        spin_readonly(executor,[&](const rclcpp::exceptions::RCLError& error){
            require(error.ret==RCL_RET_ERROR,"unexpected error code in recovery");
            ++dropped;
        });
    } catch (const rclcpp::exceptions::RCLError& e) {
        require(std::string(e.what()).find("failed to take request: ")==0 &&
                calls==2 && dropped==1,"unexpected rcl exception");
        return;
    }
    throw std::logic_error("unrelated rcl exception swallowed");
}

void propagate_untyped_lookalike() {
    auto node=std::make_shared<rclcpp::Node>("test_readonly_untyped_error");
    rclcpp::executors::SingleThreadedExecutor executor;
    const std::string message="failed to send response: application error";
    auto timer=node->create_wall_timer(1ms,[&]{throw std::runtime_error(message);});
    executor.add_node(node);
    try {
        spin_readonly(executor,[](const rclcpp::exceptions::RCLError&){
            throw std::logic_error("untyped exception swallowed");
        });
    } catch (const std::runtime_error& e) {
        require(e.what()==message,"unexpected application exception");
        return;
    }
    throw std::logic_error("untyped exception disappeared");
}
}

int main(int argc, char** argv) {
    rclcpp::init(argc,argv);
    try {
        recover_then_propagate();
        propagate_untyped_lookalike();
        rclcpp::shutdown();
        std::cout << "Reply loss recovered; same memory point survived; both unrelated errors propagated.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        rclcpp::shutdown();
        return 1;
    }
    return 0;
}
