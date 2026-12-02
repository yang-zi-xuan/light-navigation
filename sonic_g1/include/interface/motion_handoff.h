#pragma once

#include <algorithm>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace rm {
// MotionSwitcher controls the official service only. IOSDK checks the DDS
// motor writers independently after the service reports that it is idle.
template<class Client>
void handoffMotionService(Client& client, bool release, const volatile std::sig_atomic_t& running) {
    const auto checkMode = [&] {
        std::string form, mode;
        const auto code = client.CheckMode(form, mode);
        if (code != 0)
            throw std::runtime_error("查询宇树运动服务失败，CheckMode code=" + std::to_string(code));
        return mode;
    };
    auto mode = checkMode();
    if (mode.empty() || !running) return;
    if (!release)
        throw std::runtime_error("宇树运动服务仍占用控制权，mode=" + mode +
                                 "。请先在现场交出控制权，再重新启动 SONIC。");
    std::cout << "正在请求宇树运动服务交出控制权，mode=" << mode << std::endl;
    const auto code = client.ReleaseMode();
    if (code != 0)
        throw std::runtime_error("宇树运动服务交权失败，mode=" + mode +
                                 "，ReleaseMode code=" + std::to_string(code));
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::seconds(5);
    while (running) {
        const float remaining = std::chrono::duration<float>(deadline - Clock::now()).count();
        if (remaining <= 0) break;
        client.SetTimeout(std::min(1.f, remaining));
        mode = checkMode();
        if (mode.empty()) {
            std::cout << "宇树运动服务已交出控制权。" << std::endl;
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (running)
        throw std::runtime_error("等待宇树运动服务交权超时，当前 mode=" + mode);
}
}
