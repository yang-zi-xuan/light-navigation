#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <unistd.h>

#include <nlohmann/json.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/g1/audio/g1_audio_client.hpp>

using Json = nlohmann::json;

bool reply(std::FILE* output, const Json& result) {
    const auto line = result.dump();
    return std::fprintf(output, "%s\n", line.c_str()) >= 0 && std::fflush(output) == 0;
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
            Json result{{"code", code}};
            if (code == 0) result["volume"] = volume;
            return reply(output.get(), result) && code == 0 ? 0 : 1;
        }

        std::string line;
        while (std::getline(std::cin, line)) {
            const auto request = line.size() <= 8192 ? Json::parse(line, nullptr, false) : Json();
            if (!request.is_object() || !request.contains("text") || !request["text"].is_string()) return 2;
            const auto& text = request["text"].get_ref<const std::string&>();
            if (text.empty() || text.size() > 800 || text.find('\0') != std::string::npos) return 2;
            if (!reply(output.get(), {{"code", client.TtsMaker(text, 0)}})) return 1;
        }
    } catch (const std::exception&) {
        std::cerr << "Unitree audio client failed\n";
        return 1;
    }
    return 0;
}
