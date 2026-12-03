#pragma once

#include "rclcpp/rclcpp.hpp"
#include <string_view>

namespace g1_spatial_memory {

// Foxy sends service responses after the read-only application callback has returned.
// A failed DDS reply belongs to that request. Retain the node and its in-memory map.
template<class Executor, class OnDropped>
void spin_readonly(Executor& executor, OnDropped on_dropped) {
    while (rclcpp::ok()) {
        try {
            executor.spin();
            return;
        } catch (const rclcpp::exceptions::RCLError& error) {
            constexpr std::string_view prefix{"failed to send response:"};
            if (std::string_view(error.what()).substr(0, prefix.size()) != prefix)
                throw;
            on_dropped(error);
        }
    }
}

}  // namespace g1_spatial_memory
