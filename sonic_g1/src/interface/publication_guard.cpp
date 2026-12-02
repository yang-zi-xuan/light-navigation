#include "interface/publication_guard.h"
#include <cstring>
#include <stdexcept>
#include <thread>

PublicationGuard::PublicationGuard(dds_entity_t writer, const std::string& topic)
    : reader_(0), topic_(topic) {
    if (dds_get_guid(writer, &ownGuid_) != DDS_RETCODE_OK ||
        dds_get_instance_handle(writer, &ownHandle_) != DDS_RETCODE_OK)
        throw std::runtime_error("Cannot identify DDS motor writer");
    auto participant = dds_get_participant(writer);
    if (participant <= 0) throw std::runtime_error("Cannot identify DDS writer participant");
    reader_ = dds_create_reader(participant, DDS_BUILTIN_TOPIC_DCPSPUBLICATION, nullptr, nullptr);
    if (reader_ <= 0) throw std::runtime_error("Cannot monitor DDS publication discovery");
}

PublicationGuard::~PublicationGuard() { dds_delete(reader_); }

void PublicationGuard::waitForDiscovery() {
    const auto deadline = Clock::now() + std::chrono::seconds(8);
    do {
        if (allowWrite()) return;
        if (lost()) throw std::runtime_error("DDS motor writer conflict or discovery failure");
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } while (Clock::now() < deadline);
    throw std::runtime_error("DDS did not discover our motor writer");
}

bool PublicationGuard::allowWrite() {
    if (lost()) return false;
    // Missing discovery samples make this observation unsuitable for admission.
    dds_sample_lost_status_t missing{};
    dds_sample_rejected_status_t rejected{};
    if (dds_get_sample_lost_status(reader_, &missing) != DDS_RETCODE_OK ||
        dds_get_sample_rejected_status(reader_, &rejected) != DDS_RETCODE_OK ||
        missing.total_count || rejected.total_count) {
        lost_ = true;
        return false;
    }
    constexpr size_t batch = 32;
    for (size_t round = 0; round < 8; ++round) {
        void* samples[batch]{};
        dds_sample_info_t info[batch]{};
        auto count = dds_take(reader_, samples, info, batch, batch);
        if (count < 0) {
            lost_ = true;
            return false;
        }
        if (count == 0) {
            return sawSelf_ && Clock::now() - firstSelf_ >= std::chrono::seconds(3);
        }
        for (int i = 0; i < count; ++i) {
            if (info[i].instance_state != DDS_ALIVE_INSTANCE_STATE) {
                if (info[i].instance_handle == ownHandle_) lost_ = true;
                continue;
            }
            auto* ep = static_cast<dds_builtintopic_endpoint_t*>(samples[i]);
            if (!info[i].valid_data || !ep || !ep->topic_name) {
                lost_ = true;
            } else if (topic_ == ep->topic_name) {
                if (std::memcmp(&ep->key, &ownGuid_, sizeof(ownGuid_)) != 0) {
                    lost_ = true;
                } else if (!sawSelf_) {
                    sawSelf_ = true;
                    ownHandle_ = info[i].instance_handle;
                    firstSelf_ = Clock::now();
                }
            }
        }
        if (dds_return_loan(reader_, samples, count) != DDS_RETCODE_OK) lost_ = true;
        if (lost()) return false;
    }
    // Queue saturation before the next command must not hide a competing writer.
    lost_ = true;
    return false;
}
