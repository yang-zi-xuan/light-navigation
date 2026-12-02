#pragma once
#include <dds/dds.h>
#include <atomic>
#include <chrono>
#include <string>

// Watches endpoint discovery, including writers that never transmit a sample.
// This is detection, not a distributed lock. A network partition or a newly
// created writer can remain invisible until discovery reaches this participant.
class PublicationGuard {
public:
    PublicationGuard(dds_entity_t writer, const std::string& topic);
    ~PublicationGuard();
    PublicationGuard(const PublicationGuard&) = delete;
    PublicationGuard& operator=(const PublicationGuard&) = delete;

    void waitForDiscovery();
    // One consumer: call directly before EVERY motor write, including damping.
    bool allowWrite();
    bool lost() const { return lost_.load(); }

private:
    using Clock = std::chrono::steady_clock;
    dds_entity_t reader_;
    dds_guid_t ownGuid_{};
    dds_instance_handle_t ownHandle_{};
    std::string topic_;
    bool sawSelf_ = false;
    std::chrono::steady_clock::time_point firstSelf_{};
    std::atomic<bool> lost_{false};
};
