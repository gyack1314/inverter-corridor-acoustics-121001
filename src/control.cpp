#include "control.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace control {

SelectorState read_state(const std::string& path) {
    SelectorState state;
    if (!std::filesystem::exists(path)) return state;
    std::ifstream in(path);
    if (!(in >> state.revision >> state.active_command)) {
        throw std::runtime_error("设备回读不完整");
    }
    std::string token;
    int revision;
    std::string command;
    while (in >> token) {
        if (!(in >> revision >> command)) throw std::runtime_error("设备操作凭据不完整");
        state.history.emplace(token, Applied{revision, command});
    }
    state.loaded = true;
    return state;
}

bool write_state(const std::string& path, const SelectorState& state, std::string& error) {
    try {
        std::filesystem::path target(path);
        if (target.has_parent_path()) std::filesystem::create_directories(target.parent_path());
        auto temporary = target;
        temporary += ".next";
        std::ofstream out(temporary, std::ios::trunc);
        if (!out) {
            error = "设备暂存失败";
            return false;
        }
        out << state.revision << ' ' << state.active_command << '\n';
        for (const auto& [token, applied] : state.history)
            out << token << ' ' << applied.revision << ' ' << applied.command << '\n';
        out.close();
        if (!out) {
            error = "设备凭据保存失败";
            return false;
        }
        std::filesystem::rename(temporary, target);
        return true;
    } catch (const std::exception& ex) {
        error = ex.what();
        return false;
    }
}

ApplyOutcome apply_command(const std::string& path, const std::string& token,
                           int expected_revision, const std::string& command,
                           Delivery delivery) {
    ApplyOutcome outcome;
    SelectorState state;
    try {
        state = read_state(path);
    } catch (const std::exception& ex) {
        outcome.exit_code = 1;
        outcome.message = ex.what();
        return outcome;
    }
    outcome.revision_after = state.revision;
    outcome.active_command = state.active_command;

    if (const auto it = state.history.find(token); it != state.history.end()) {
        // 令牌参数不同（或代次与锁存的 +1 不一致）视为冲突。
        if (it->second.command != command || it->second.revision != expected_revision + 1) {
            outcome.exit_code = 9;
            outcome.message = "令牌参数与历史应用不一致";
            return outcome;
        }
        outcome.exit_code = 0;
        outcome.duplicate = true;
        outcome.committed = true;
        outcome.revision_after = it->second.revision;
        outcome.message = "同一令牌重试：返回首次应用号，不叠加切档";
        return outcome;
    }
    if (expected_revision != state.revision) {
        outcome.exit_code = 8;
        outcome.message = "设备版次不一致";
        return outcome;
    }
    if (delivery == Delivery::LostBefore) {
        outcome.exit_code = 75;
        outcome.committed = false;
        outcome.message = "传输中断：柜端未提交";
        return outcome;
    }
    if (delivery == Delivery::Refuse) {
        outcome.exit_code = 2;
        outcome.message = "参数错误";
        return outcome;
    }
    // ack 与 lost-after 都实际落盘。
    ++state.revision;
    state.active_command = command;
    state.history.emplace(token, Applied{state.revision, command});
    std::string error;
    if (!write_state(path, state, error)) {
        outcome.exit_code = 1;
        outcome.message = error;
        return outcome;
    }
    outcome.revision_after = state.revision;
    outcome.active_command = state.active_command;
    outcome.committed = true;
    if (delivery == Delivery::LostAfter) {
        outcome.exit_code = 75;
        outcome.message = "传输中断：柜端已提交，重连须回读";
    } else {
        outcome.exit_code = 0;
        outcome.message = "设备已确认";
    }
    return outcome;
}

std::string make_token(const std::string& plan_id, int revision, double start_s) {
    std::ostringstream out;
    out << plan_id << '-' << revision << '-';
    const long long ms = static_cast<long long>(std::llround(start_s * 1000.0));
    out << ms << "ms";
    std::string token = out.str();
    for (char& c : token)
        if (c == ' ') c = '_';
    return token;
}

} // namespace control
