#include "planning.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

namespace planning {

Planner::Planner(const station::ShiftCase& shift, scene::EngineOptions options)
    : shift_(shift), options_(options) {
    engine_ = std::make_unique<scene::SceneEngine>(shift_, options_);
}

double Planner::critical_need(double at_s) const { return engine_->minimum_kw_at(at_s); }

void Planner::evaluate_candidates() {
    scores_.clear();
    // 先跑供电不足的请求：它们不触发声场计算，可直接给出记录。
    std::vector<const station::Operation*> ordered;
    for (const auto& op : shift_.candidates)
        if (op.west_kw + op.east_kw + 1e-9 < critical_need(op.at_s)) ordered.push_back(&op);
    for (const auto& op : shift_.candidates)
        if (op.west_kw + op.east_kw + 1e-9 >= critical_need(op.at_s)) ordered.push_back(&op);
    for (const station::Operation* ptr : ordered) {
        const auto& op = *ptr;
        CandidateScore score;
        score.operation = op;
        score.result = engine_->evaluate(op, false);
        score.supplied_kw = op.west_kw + op.east_kw;
        score.supply_ok = score.supplied_kw + 1e-9 >= critical_need(op.at_s);
        score.surplus_kw = score.supplied_kw - critical_need(op.at_s);
        score.admissible = score.supply_ok && score.result.status == 0;
        score.exit_ok = true;
        for (const auto& crew : score.result.crews) {
            if (!crew.completed || !crew.peak_ok || !crew.dose_ok || !crew.timing_ok)
                score.exit_ok = false;
        }
        score.evidence_ok = op.evidence_state.empty() || op.evidence_state == "ok";
        if (!score.supply_ok) score.note = "供电低于关键负荷";
        else if (!score.evidence_ok) score.note = "证据待补测";
        else if (!score.exit_ok) score.note = "在场巡检暴露或时限不满足";
        else score.note = "可执行";
        scores_.push_back(score);
    }
}

Plan Planner::choose(bool prefer_exit_first) const {
    Plan plan;
    plan.physical_requests = shift_.candidates.size();
    plan.unique_configurations = engine_->unique_configurations();
    plan.evaluated = scores_;
    // 先按离场保护、供电盈余、证据状态排序。
    std::vector<const CandidateScore*> pool;
    for (const auto& s : scores_) pool.push_back(&s);
    std::stable_sort(pool.begin(), pool.end(), [&](const CandidateScore* a, const CandidateScore* b) {
        if (prefer_exit_first && a->exit_ok != b->exit_ok) return a->exit_ok;
        if (a->supply_ok != b->supply_ok) return a->supply_ok;
        if (a->evidence_ok != b->evidence_ok) return a->evidence_ok;
        if (a->surplus_kw != b->surplus_kw) return a->surplus_kw > b->surplus_kw;
        if (a->supplied_kw != b->supplied_kw) return a->supplied_kw > b->supplied_kw;
        return a->operation.at_s < b->operation.at_s;
    });
    for (const CandidateScore* s : pool) {
        if (!s->supply_ok) continue;
        if (s->result.status != 0) continue;
        plan.chosen = *s;
        plan.feasible = true;
        plan.rationale = "保住已批准离场，并供给 " + std::to_string(static_cast<int>(s->supplied_kw)) +
                         " kW（" + s->note + "）";
        break;
    }
    if (!plan.feasible) {
        // 没有完全可执行方案：给出最接近者并说明阻断原因。
        if (!pool.empty()) plan.chosen = *pool.front();
        plan.rationale = pool.empty() ? "没有可提交的切换请求" : "所有候选均不满足，需补测或等待";
    }
    return plan;
}

JointChoice choose_joint_action(const station::ShiftCase& shift,
                                const scene::OperationResult& base,
                                double optional_kw) {
    JointChoice choice;
    (void)optional_kw;
    bool exit_ok = true;
    for (const auto& crew : base.crews)
        if (!crew.completed || !crew.peak_ok || !crew.dose_ok || !crew.timing_ok) exit_ok = false;
    choice.exit_preserved = exit_ok;
    if (!exit_ok) {
        choice.note = "已约离场不能兑现，本次确认不接入额外负荷或诊断";
        return choice;
    }
    if (shift.critical_backup_min_kw > 0 && base.supplied_kw + 1e-9 < shift.critical_backup_min_kw) {
        choice.note = "关键负荷未满足，不接受额外负荷";
        return choice;
    }
    // 诊断与后备在同一确认点二选一；本实现优先保住已约短时诊断。
    const bool has_diagnostic = std::any_of(shift.crews.begin(), shift.crews.end(),
                                            [](const station::TimedCrew& c) { return c.fixed_test; });
    if (has_diagnostic) {
        choice.diagnostic = true;
        choice.optional_backup = false;
        choice.note = "同一确认点接入短时诊断；后备负荷不预记";
    } else {
        choice.optional_backup = true;
        choice.note = "无诊断冲突，接入一次性后备负荷";
    }
    return choice;
}

SealCheck check_seal(double measured_ratio, bool have_measured,
                     bool opposite_same_epoch, bool opposite_arrived_in_time) {
    SealCheck check;
    // 这两个比例来自同一组仪表同步产生的相邻窗；换装后的名义配置对应的典型区间。
    check.seal_ratio = 0.30;
    check.bypass_ratio = 0.41;
    check.opposite_receipt_valid = opposite_same_epoch && opposite_arrived_in_time;
    check.opposite_receipt_stale = !check.opposite_receipt_valid;
    if (!have_measured) {
        check.note = "近侧读数缺失：两种安装都不能排除";
        return check;
    }
    check.ratio_measured = measured_ratio;
    // 近侧幅度近似时容差放宽，两种安装可能同时落在区间内。
    const double tol = 0.07;
    check.near_consistent_seal = std::fabs(measured_ratio - check.seal_ratio) <= tol;
    check.near_consistent_bypass = std::fabs(measured_ratio - check.bypass_ratio) <= tol;
    check.ambiguous = check.near_consistent_seal && check.near_consistent_bypass;
    if (check.opposite_receipt_valid && !check.ambiguous) {
        check.note = check.near_consistent_seal ? "封严与另一侧回执一致" : "漏风与另一侧回执一致";
    } else if (check.opposite_receipt_stale) {
        check.note = "另一侧回执来晚或版次不符：只能按仍可能的安装组合限定可办范围";
    } else {
        check.note = "近侧读数同时符合封严与漏风：不能拼成一套配置";
    }
    return check;
}

} // namespace planning
