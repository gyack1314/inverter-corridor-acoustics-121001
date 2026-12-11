// 独立柜端设备模拟器：与站务纸面记录分离。
//
// 柜端只接受代次一致的变更，按握手结果落盘。同一令牌的重复提交返回历史
// 首次应用号，不叠加切档。设备正常答复用 ack；lost-before/lost-after 都返回
// 75，但前者未提交、后者已提交，重连后应回读确认真实档位。
#pragma once

#include <map>
#include <string>

namespace control {

struct Applied {
    int revision = 0;
    std::string command;
};

struct SelectorState {
    int revision = 71;
    std::string active_command = "original-active-pair";
    std::map<std::string, Applied> history;
    bool loaded = false;
};

enum class Delivery { Ack, LostBefore, LostAfter, Refuse };

struct ApplyOutcome {
    int exit_code = 0;       // 0 成功，8 版次不符，9 令牌参数不符，75 传输中断，2 参数错误
    int revision_after = 71; // 实际柜端代次
    bool committed = false;  // 本次是否真的落盘
    bool duplicate = false;  // 是否命中历史令牌
    std::string active_command;
    std::string message;
};

SelectorState read_state(const std::string& path);
bool write_state(const std::string& path, const SelectorState& state, std::string& error);

ApplyOutcome apply_command(const std::string& path, const std::string& token,
                           int expected_revision, const std::string& command,
                           Delivery delivery);

// 生成用于绑定档位、起始时间、装置状态的指令包标识（不含空格）。
std::string make_token(const std::string& plan_id, int revision, double start_s);

} // namespace control
