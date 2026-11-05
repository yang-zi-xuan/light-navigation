#pragma once

#include <cstdint>
#include <string>

namespace g1_navigation {
struct NavigationIdentity {
  std::string session, goal;
  std::uint64_t generation{0}, epoch{0};
  bool operator==(const NavigationIdentity &other) const {
    return session == other.session && goal == other.goal &&
      generation == other.generation && epoch == other.epoch;
  }
  bool operator!=(const NavigationIdentity &other) const { return !(*this == other); }
};

// These fields route receipts and deduplicate explicit route-edit commands.
// They do not grant motion permission or reject targets/trajectories.
}  // namespace g1_navigation
