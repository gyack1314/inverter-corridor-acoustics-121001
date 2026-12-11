#include "evidence.hpp"

#include <algorithm>
#include <cmath>

namespace evidence {

TransferCheck check_transfer(const Attachment& attachment, const std::string& current_epoch,
                             double decision_time_s, const std::string& receiver_version,
                             const std::string& required_version) {
    TransferCheck check;
    if (attachment.epoch != current_epoch) {
        check.rejected.push_back("安装版次不符");
    }
    if (!attachment.same_receiver_version || receiver_version != required_version) {
        check.rejected.push_back("接收器版次不符");
    }
    if (attachment.required_by_s >= 0 && attachment.arrival_s > attachment.required_by_s + 1e-9) {
        check.rejected.push_back("来件晚于该决定的有效边界");
    }
    if (attachment.physical_s >= 0 && attachment.physical_s > decision_time_s + 1e-9) {
        check.rejected.push_back("物理时点晚于决定时刻");
    }
    if (attachment.required_by_s >= 0 && attachment.physical_s >= 0 &&
        attachment.physical_s > attachment.required_by_s + 1e-9) {
        check.rejected.push_back("现场时点落在该笔已过的声场窗口之后");
    }
    check.usable = check.rejected.empty() && attachment.admissible;
    check.phase_history_known = check.usable && attachment.same_receiver_version;
    check.may_prove_old_receipt = check.usable;
    if (check.usable) {
        check.note = "附件可用于当前现场；相位缺口内仍需按保证范围处理";
    } else {
        check.note = "附件不能共同使用：";
        for (std::size_t k = 0; k < check.rejected.size(); ++k) {
            if (k) check.note += "；";
            check.note += check.rejected[k];
        }
    }
    return check;
}

SealVerdict assess_seal(const SealEvidence& evidence,
                        const std::vector<std::pair<double, double>>& seal_bounds,
                        const std::vector<std::pair<double, double>>& bypass_bounds,
                        const station::Scenario& scenario) {
    SealVerdict verdict;
    // 近侧单独读数：落在某一组合的区间内即可能。
    if (evidence.near_present) {
        auto fits = [&](const std::vector<std::pair<double, double>>& bounds) {
            for (const auto& [lo, hi] : bounds)
                if (evidence.near_ratio >= lo - 1e-12 && evidence.near_ratio <= hi + 1e-12) return true;
            return false;
        };
        verdict.seal_possible = fits(seal_bounds);
        verdict.bypass_possible = fits(bypass_bounds);
    }
    // 另一侧回执：必须同物理期、同声源试档、在截止前到达，才能排除候选。
    const bool opposite_usable = evidence.opposite_present && evidence.opposite_same_epoch &&
                                 evidence.opposite_arrived_before_deadline;
    if (opposite_usable) {
        auto fits = [&](const std::vector<std::pair<double, double>>& bounds) {
            for (const auto& [lo, hi] : bounds)
                if (evidence.opposite_ratio >= lo - 1e-12 && evidence.opposite_ratio <= hi + 1e-12) return true;
            return false;
        };
        if (!fits(seal_bounds)) verdict.seal_possible = false;
        if (!fits(bypass_bounds)) verdict.bypass_possible = false;
    }
    verdict.seal_confirmed = verdict.seal_possible && !verdict.bypass_possible;
    verdict.bypass_confirmed = verdict.bypass_possible && !verdict.seal_possible;
    verdict.ambiguous = verdict.seal_possible && verdict.bypass_possible;
    // 待补测路段不能发新凭证；歧义时只能按仍可能的最不利组合限定范围。
    verdict.can_issue_new_permit = !verdict.ambiguous && opposite_usable;
    if (verdict.seal_confirmed) {
        verdict.permitted_scope = "封严组合；按该阻抗继续";
    } else if (verdict.bypass_confirmed) {
        verdict.permitted_scope = "漏风组合；按该阻抗继续";
    } else if (verdict.ambiguous) {
        verdict.permitted_scope = "仍可能：封严与漏风两者；取不利者约束";
        verdict.pending_measurement = "另一侧回检（同物理期、同声源、截止前）";
    } else {
        verdict.permitted_scope = "两种安装均不符合现有回执：暂停新凭证";
        verdict.pending_measurement = "重做近侧与另一侧同窗核验";
    }
    (void)scenario;
    return verdict;
}

PhaseRange phase_range(const station::Scenario& scenario, bool confirmed, double confirmed_phase) {
    PhaseRange range;
    if (!scenario.has_phase_gap) {
        range.low = range.high = scenario.east_phase;
        range.confirmed = true;
        range.note = "无相位缺口";
        return range;
    }
    if (confirmed) {
        range.low = range.high = confirmed_phase;
        range.confirmed = true;
        range.note = "缺口内相位已由同接收器确证";
        return range;
    }
    // 未确证：完整圆周。缺口时长不改变可能性，只改变影响量。
    range.low = 0;
    range.high = 6.283185307179586;
    range.confirmed = false;
    range.note = "缺口内为未知常量偏移：完整圆周，撤离资格按仍可能发生的声场承担";
    return range;
}

DiagnosticWindow assess_diagnostic(double ack_time_s, double fixed_start_s,
                                   double optional_deadline_s, bool exit_ok) {
    DiagnosticWindow window;
    window.window_met = std::fabs(ack_time_s - fixed_start_s) <= 1e-6 || ack_time_s <= fixed_start_s + 1e-9;
    window.backup_usable = ack_time_s <= optional_deadline_s + 1e-9;
    window.exit_preserved = exit_ok;
    if (!window.window_met)
        window.note = "错过同步起点：可回查，但不补发本次许可";
    else if (!window.backup_usable)
        window.note = "晚于该笔确认边界：后备电量不预记本次班次";
    else if (!exit_ok)
        window.note = "既有离场不能兑现：本次确认不得接入额外负荷";
    else
        window.note = "同一确认点：诊断可兑现，后备负荷仅在本次有效";
    return window;
}

} // namespace evidence
