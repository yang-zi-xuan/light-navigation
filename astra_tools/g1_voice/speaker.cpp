#include <charconv>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <unistd.h>

#include <unitree/common/json/json.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>

namespace sdk = unitree::common;

bool reply(std::FILE* output, int code, std::optional<unsigned int> volume = std::nullopt) {
    const int written = volume ? std::fprintf(output, "{\"code\":%d,\"volume\":%u}\n", code, *volume)
                               : std::fprintf(output, "{\"code\":%d}\n", code);
    return written >= 0 && std::fflush(output) == 0;
}

std::string_view field(const sdk::JsonMap& request, const char* name) {
    const auto item = request.find(name);
    if (item == request.end() || !sdk::IsString(item->second)) return {};
    return sdk::AnyCast<std::string>(item->second);
}

bool decodePcm(std::string_view hex, std::vector<uint8_t>& bytes) {
    if (hex.empty() || hex.size() > 5120 || hex.size() % 4 != 0) return false;
    bytes.reserve(hex.size() / 2);
    for (std::size_t offset = 0; offset < hex.size(); offset += 2) {
        const char* end = hex.data() + offset + 2;
        unsigned int byte = 0;
        const auto result = std::from_chars(end - 2, end, byte, 16);
        if (result.ec != std::errc{} || result.ptr != end) return false;
        bytes.push_back(static_cast<uint8_t>(byte));
    }
    return true;
}

int main(int argc, char** argv) {
    const bool check = argc == 3 && std::string_view(argv[2]) == "--check";
    if ((argc != 2 && !check) || argv[1][0] == '\0') {
        std::cerr << "Usage: g1_voice_speaker INTERFACE [--check]\n";
        return 2;
    }

    // Keep Unitree and DDS diagnostics out of the machine-readable response stream.
    const int resultFd = ::dup(STDOUT_FILENO);
    if (resultFd < 0) return 1;
    if (::dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
        ::close(resultFd);
        return 1;
    }
    std::unique_ptr<std::FILE, decltype(&std::fclose)> output(::fdopen(resultFd, "w"), std::fclose);
    if (!output) {
        ::close(resultFd);
        return 1;
    }

    try {
        unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
        unitree::robot::g1::AudioClient client;
        client.Init();
        client.SetTimeout(3.0f);
        if (check) {
            uint8_t volume = 0;
            const auto code = client.GetVolume(volume);
            const bool acknowledged = code == 0 ? reply(output.get(), code, volume) : reply(output.get(), code);
            return acknowledged && code == 0 ? 0 : 1;
        }

        constexpr auto appName = "astra-realtime";
        bool playbackStarted = false;
        std::string line;
        while (std::getline(std::cin, line)) {
            if (line.size() > 8192) return 2;
            const auto value = sdk::FromJsonString(line);
            if (!sdk::IsJsonMap(value)) return 2;
            const auto& request = sdk::AnyCast<sdk::JsonMap>(value);
            const auto text = field(request, "text");
            const auto op = field(request, "op");
            if (!text.empty()) {
                if (text.size() > 800 || text.find('\0') != std::string::npos) return 2;
                client.SetTimeout(3.0f);
                if (!reply(output.get(), client.TtsMaker(std::string(text), 0))) return 1;
            } else if (op == "play") {
                const auto streamId = field(request, "stream_id");
                std::vector<uint8_t> pcm;
                if (streamId.size() != 32 || streamId.find_first_not_of("0123456789abcdef") != std::string::npos ||
                    !decodePcm(field(request, "pcm"), pcm)) return 2;
                client.SetTimeout(.5f);
                playbackStarted = true;
                if (!reply(output.get(), client.PlayStream(appName, std::string(streamId), std::move(pcm)))) return 1;
            } else if (op == "stop") {
                client.SetTimeout(.5f);
                const auto code = client.PlayStop(appName);
                playbackStarted = false;
                if (!reply(output.get(), code)) return 1;
            } else {
                return 2;
            }
        }
        if (playbackStarted) client.PlayStop(appName);
    } catch (const std::exception&) {
        std::cerr << "Unitree audio client failed\n";
        return 1;
    }
    return 0;
}
