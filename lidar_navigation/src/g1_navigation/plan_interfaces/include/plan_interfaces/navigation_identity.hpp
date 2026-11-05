#pragma once
#include <cstdint>
#include <string>

namespace plan_interfaces {
// Queue commands are latched states: source age is unlimited for late joins.
// Global stamp order additionally fences delayed packets from an older session.
// Clock reversal does not lower this fence: new commands fail closed until the
// clock catches up or the whole navigation session is explicitly restarted.
class NavigationIdentityGate {
public:
  bool accept(const std::string &session,std::uint64_t generation,
              std::int64_t seconds,std::uint32_t nanos,std::int64_t now) {
    if(session.empty()||session.size()>128||generation==0||seconds<0||seconds>2147483647LL||nanos>=1000000000U)return false;
    const auto stamp=seconds*1000000000LL+nanos;
    if(stamp<=0||now<=0||(stamp>now&&stamp-now>50000000LL))return false;
    if(session==session_) {
      if(generation<=generation_||stamp<stamp_)return false;
    } else if(stamp<=stamp_) return false;
    session_=session;generation_=generation;stamp_=stamp;return true;
  }
private:
  std::string session_;
  std::uint64_t generation_{};
  std::int64_t stamp_{};
};
} // namespace plan_interfaces
