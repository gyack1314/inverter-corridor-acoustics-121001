#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

namespace {
struct Applied {
    int revision;
    std::string command;
};
struct Selector {
    int revision = 71;
    std::string active_command = "original-active-pair";
    std::map<std::string, Applied> history;
};

Selector read_selector(const std::filesystem::path& path) {
    Selector selector;
    if (!std::filesystem::exists(path))
        return selector;
    std::ifstream state(path);
    if (!(state >> selector.revision >> selector.active_command))
        throw std::runtime_error("设备回读不完整");
    std::string token, command;
    int revision;
    while (state >> token) {
        if (!(state >> revision >> command))
            throw std::runtime_error("设备操作凭据不完整");
        selector.history.emplace(token, Applied{revision, command});
    }
    return selector;
}

void save(const std::filesystem::path& path, const Selector& selector) {
    auto temporary = path;
    temporary += ".next";
    std::ofstream state(temporary, std::ios::trunc);
    if (!state)
        throw std::runtime_error("设备暂存失败");
    state << selector.revision << ' ' << selector.active_command << '\n';
    for (const auto& [token, applied] : selector.history)
        state << token << ' ' << applied.revision << ' ' << applied.command << '\n';
    state.close();
    if (!state)
        throw std::runtime_error("设备凭据保存失败");
    std::filesystem::rename(temporary, path);
}

void inspect(const Selector& selector) {
    std::cout << "current_revision=" << selector.revision
              << " active_command=" << selector.active_command
              << " applied_count=" << selector.history.size() << '\n';
}
}

int main(int argc, char** argv) {
    if (argc < 3)
        return 2;
    try {
        const std::filesystem::path path = argv[1];
        const std::string verb = argv[2];
        auto selector = read_selector(path);
        if (verb == "read" && argc == 3) {
            inspect(selector);
            return 0;
        }
        if (verb != "apply" || argc != 7)
            return 2;
        const std::string token = argv[3];
        const int expected = std::stoi(argv[4]);
        const std::string command = argv[5];
        const std::string delivery = argv[6];
        if (const auto applied = selector.history.find(token); applied != selector.history.end()) {
            if (applied->second.command != command || applied->second.revision != expected + 1)
                return 9;
            std::cout << "original_revision=" << applied->second.revision << " original_token=" << token << '\n';
            inspect(selector);
            return 0;
        }
        if (expected != selector.revision)
            return 8;
        if (delivery == "lost-before")
            return 75;
        if (delivery != "ack" && delivery != "lost-after")
            return 2;
        ++selector.revision;
        selector.active_command = command;
        selector.history.emplace(token, Applied{selector.revision, command});
        save(path, selector);
        if (delivery == "lost-after")
            return 75;
        inspect(selector);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
