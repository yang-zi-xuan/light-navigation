#include "interface/motion_handoff.h"
#include <deque>
#include <utility>

namespace {
using Reply = std::pair<int, std::string>;
struct MotionClient {
    std::deque<Reply> replies;
    int releaseCode = 0;
    int releases = 0;
    void SetTimeout(float) {}
    int CheckMode(std::string&, std::string& mode) {
        if (replies.empty()) throw std::logic_error("unexpected CheckMode");
        const auto reply = replies.front();
        replies.pop_front();
        mode = reply.second;
        return reply.first;
    }
    int ReleaseMode() { ++releases; return releaseCode; }
};

void check(MotionClient client, bool release, int expectedReleases,
           const std::string& expectedError = {}, std::sig_atomic_t running = 1) {
    std::string error;
    try { rm::handoffMotionService(client, release, running); }
    catch (const std::runtime_error& failure) { error = failure.what(); }
    if (!client.replies.empty() || client.releases != expectedReleases ||
        (expectedError.empty() ? !error.empty() : error.find(expectedError) == std::string::npos))
        throw std::logic_error("unexpected handoff result: " + error);
}
}

int main() {
    check({{{0, ""}}}, true, 0);
    check({{{0, "ai"}}}, false, 0, "mode=ai");
    check({{{0, "ai"}}}, true, 0, {}, 0);
    check({{{7, ""}}}, true, 0, "CheckMode code=7");
    check({{{0, "ai"}}, 8}, true, 1, "ReleaseMode code=8");
    check({{{0, "ai"}, {9, ""}}}, true, 1, "CheckMode code=9");
    check({{{0, "ai"}, {0, "ai"}, {0, ""}}}, true, 1);
}
