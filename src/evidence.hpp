// 证据接续与准入：检查接收件、隔板核验、相位确证是否可用于当前现场。
//
// 原则：
//   · 已签许可与硬件回执不能替代现场声场；
//   · 只有同安装版、同物理时钟、到达时刻适用的附件才能共同使用；
//   · 近侧读数可能同时符合封严与漏风，另一侧回执来晚或版次不符时，
//     只能按仍可能的安装与声源组合限定可办范围，不能拼成一套；
//   · 后来的补测只改变后续决定，不回填已发生的暴露或已发凭证。
#pragma once

#include "station_model.hpp"

#include <string>
#include <vector>

namespace evidence {

enum class TransferClock { Accepted, TooLate, ForeignEpoch, VersionMismatch };

struct Attachment {
    std::string state_id;
    std::string epoch;
    double physical_s = -1;
    double arrival_s = -1;
    double required_by_s = -1;
    bool same_receiver_version = true;
    bool admissible = true;
};

struct TransferCheck {
    bool usable = false;
    bool may_prove_old_receipt = false;
    bool phase_history_known = false;
    std::string note;
    std::vector<std::string> rejected;
};

TransferCheck check_transfer(const Attachment& attachment, const std::string& current_epoch,
                             double decision_time_s, const std::string& receiver_version,
                             const std::string& required_version);

// 隔板换装核验：近侧比例与另一侧回执。
struct SealEvidence {
    bool near_present = false;
    double near_ratio = 0;
    bool near_arrived_before_deadline = false;
    bool opposite_present = false;
    double opposite_ratio = 0;
    bool opposite_same_epoch = false;
    bool opposite_arrived_before_deadline = false;
    std::string opposite_epoch;
};

struct SealVerdict {
    bool seal_possible = true;
    bool bypass_possible = true;
    bool seal_confirmed = false;
    bool bypass_confirmed = false;
    bool ambiguous = true;
    bool can_issue_new_permit = false;
    std::string permitted_scope;
    std::string pending_measurement;
};

SealVerdict assess_seal(const SealEvidence& evidence,
                        const std::vector<std::pair<double, double>>& seal_bounds,
                        const std::vector<std::pair<double, double>>& bypass_bounds,
                        const station::Scenario& scenario);

// 相位缺口：给定缺口区间与是否已确证，返回仍可能的相位范围（弧度）。
struct PhaseRange {
    double low = 0;
    double high = 6.283185307179586;
    bool confirmed = false;
    std::string note;
};
PhaseRange phase_range(const station::Scenario& scenario, bool confirmed, double confirmed_phase);

// 诊断/后备负荷在同一确认点的调度可行性。
struct DiagnosticWindow {
    bool window_met = false;
    bool backup_usable = false;
    bool exit_preserved = false;
    std::string note;
};
DiagnosticWindow assess_diagnostic(double ack_time_s, double fixed_start_s,
                                   double optional_deadline_s, bool exit_ok);

} // namespace evidence
