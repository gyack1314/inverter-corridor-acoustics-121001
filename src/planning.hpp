// 调度规划：在给定声场与在场人员约束下挑选可执行的切换。
//
// 优先次序（与值班交班要求一致）：
//   1. 保证已有巡检按批准时间离开（峰值、剂量、时限、许可窗口）；
//   2. 在剩余候选里尽量供给获准负荷（先满足关键负荷最小曲线）；
//   3. 同等供电时优先相位已确证、证据齐全的配置。
#pragma once

#include "scene.hpp"
#include "station_model.hpp"

#include <memory>
#include <string>
#include <vector>

namespace planning {

struct CandidateScore {
    station::Operation operation;
    scene::OperationResult result;
    double supplied_kw = 0;
    double surplus_kw = 0;
    bool exit_ok = true;
    bool admissible = false;
    bool supply_ok = true;
    bool evidence_ok = true;
    int rank = 0;
    std::string note;
};

struct Plan {
    bool feasible = false;
    CandidateScore chosen;
    std::vector<CandidateScore> evaluated;
    std::string rationale;
    std::vector<std::string> pending_measurements;
    std::size_t physical_requests = 0;
    std::size_t unique_configurations = 0;
};

class Planner {
public:
    Planner(const station::ShiftCase& shift, scene::EngineOptions options);

    // 评估全部候选（已去重名义配置）。同一配置只算一次声场，每条请求仍保留结果。
    void evaluate_candidates();

    // 选择最佳可执行切换：先保离场，再保关键负荷，最后最大化供电。
    Plan choose(bool prefer_exit_first = true) const;

    // 至少需要的供电（关键负荷曲线）。
    double critical_need(double at_s) const;

    // 许可离场的检查结果（给定当前最佳配置）。
    scene::CrewResult licensed_exit(const CandidateScore& candidate) const;

    const std::vector<CandidateScore>& scores() const { return scores_; }
    std::size_t cache_size() const { return engine_->unique_configurations(); }
    const scene::SceneEngine& engine() const { return *engine_; }

private:
    station::ShiftCase shift_;
    scene::EngineOptions options_;
    std::unique_ptr<scene::SceneEngine> engine_;
    std::vector<CandidateScore> scores_;
};

// 诊断/后备负荷在同一个确认点接入的选择。
struct JointChoice {
    bool diagnostic = false;
    bool optional_backup = false;
    bool exit_preserved = false;
    std::string note;
};

JointChoice choose_joint_action(const station::ShiftCase& shift,
                                const scene::OperationResult& base,
                                double optional_kw);

// 隔板换装后的核验：近侧读数是否同时支持封严与漏风，以及另一侧回执是否到位。
struct SealCheck {
    bool near_consistent_seal = false;
    bool near_consistent_bypass = false;
    bool opposite_receipt_valid = false;
    bool opposite_receipt_stale = false;
    bool ambiguous = true;
    double ratio_measured = 0;
    double seal_ratio = 0;
    double bypass_ratio = 0;
    std::string note;
};

SealCheck check_seal(double measured_ratio, bool have_measured,
                     bool opposite_same_epoch, bool opposite_arrived_in_time);

} // namespace planning
