// 场景推进：利用声场对源驱动的线性，先算单位驱动基态，再线性组合任意配置。
//
// 对固定的屏障状态与切换时刻，切换后的压力场可写成
//     p = H + w·W + e·(cosφ·Es + sinφ·Ec)
// 其中 H 是切换时刻历史场的自由衰减（无源），W/Es/Ec 是 1 kW 单位驱动的
// 零状态响应。相位缺口内相位未知时，切换时刻的历史场有三个相位分支，
// 组合后得到 p(δ)=B+C·cosδ+E·sinδ，完整圆周的保证界为 |B|+sqrt(C²+E²)。
#pragma once

#include "acoustics.hpp"
#include "station_model.hpp"

#include <map>
#include <memory>
#include <string>
#include <vector>

namespace scene {

struct AcousticOptions {
    double cfl = 0.88;
    int cells_x = 96;
    int cells_y = 64;
    double sample_stride_s = 0.00025;
    // 按同一屏障与切换时刻缓存的基态数量上限（内存约 2 MiB/基态）。
    std::size_t basis_cache_limit = 4;
};

struct CrewResult {
    std::string crew;
    bool completed = false;
    bool peak_ok = true;
    bool dose_ok = true;
    bool timing_ok = true;
    bool evidence_ok = true;
    double peak = 0;
    double peak_time = 0;
    double dose = 0;
    double start_s = 0;
    double finish_s = 0;
    double deadline_s = -1;
    std::string reason;
    double limit_peak_pa = 1e9;
    double limit_dose_pa2_s = 1e9;
};

struct OperationResult {
    std::string operation_id;
    int status = 0; // 0 允许，1 拒绝，2 待办
    std::string status_text;
    std::vector<CrewResult> crews;
    double required_kw = 0;
    double supplied_kw = 0;
    double critical_margin_kw = 0;
    double west_kw = 0;
    double east_kw = 0;
    double east_phase = 0;
    bool phase_uncertain = false;
    bool reused_configuration = false;
    std::vector<int> risky_probes;
};

struct EngineOptions {
    AcousticOptions acoustic;
    bool worst_phase = true;
    double walk_speed_m_s = 1.35;
    bool licensed_exit_over_window = true;
};

struct ConfigKey {
    double at_s = 0;
    double west_kw = 0;
    double east_kw = 0;
    double east_phase = 0;
    double screen_z = 0;
    bool change_screen = false;
    bool phase_confirmed = false;
    bool operator<(const ConfigKey& o) const {
        if (at_s != o.at_s) return at_s < o.at_s;
        if (west_kw != o.west_kw) return west_kw < o.west_kw;
        if (east_kw != o.east_kw) return east_kw < o.east_kw;
        if (east_phase != o.east_phase) return east_phase < o.east_phase;
        if (screen_z != o.screen_z) return screen_z < o.screen_z;
        if (change_screen != o.change_screen) return change_screen < o.change_screen;
        return phase_confirmed < o.phase_confirmed;
    }
};

class SceneEngine {
public:
    explicit SceneEngine(const station::ShiftCase& shift, const EngineOptions& options);

    OperationResult evaluate(const station::Operation& operation, bool already_committed) const;

    double minimum_kw_at(double at_s) const;

    // 接替快照：同一压力但不同质点运动给出不同的后续场。
    // 从给定压力/速度/变化率继续推进，返回测点时程。
    struct SnapshotRequest {
        std::vector<double> pressure;       // nx*ny
        std::vector<double> velocity_x;     // (nx+1)*ny
        std::vector<double> velocity_y;     // nx*(ny+1)
        double time_s = 0;
        double west_kw = 0;
        double east_kw = 0;
        double east_phase = 0;
        double end_s = 0;
        bool phase_uncertain = false;
    };
    std::vector<std::vector<double>> continue_snapshot(const SnapshotRequest& request) const;
    double time_step() const { return step_; }
    std::size_t unique_configurations() const { return result_cache_.size(); }
    std::size_t reused_configurations() const { return reuse_count_; }
    std::size_t basis_runs() const { return basis_runs_; }
    std::size_t basis_cached() const { return basis_cache_.size(); }
    std::size_t basis_bytes() const;
    void clear_cache();
    void warm_basis();

private:
    struct Basis {
        std::vector<double> times;
        // 分量 0=H（历史场自由衰减，逐分支），1=W，2=Es，3=Ec（单位驱动，各分支共享）。
        // history[branch][probe][sample]
        std::vector<std::vector<std::vector<double>>> history;
        // unit[component][probe][sample]，component 0..2 对应 W/Es/Ec
        std::vector<std::vector<std::vector<double>>> unit;
        bool gap_uncertain = false;
        double at_s = 0;
        double end_s = 0;
    };
    struct BasisKey {
        double at_s = 0;
        double screen_z = 0;
        bool change_screen = false;
        bool gap_uncertain = false;
        bool operator<(const BasisKey& o) const {
            if (at_s != o.at_s) return at_s < o.at_s;
            if (screen_z != o.screen_z) return screen_z < o.screen_z;
            if (change_screen != o.change_screen) return change_screen < o.change_screen;
            return gap_uncertain < o.gap_uncertain;
        }
    };

    const Basis& basis_for(const BasisKey& key) const;
    double evaluation_end(double at_s) const;
    OperationResult assess(const station::Operation& op) const;

    station::ShiftCase shift_;
    EngineOptions options_;
    double step_ = 0;
    mutable std::map<BasisKey, Basis> basis_cache_;
    mutable std::map<ConfigKey, OperationResult> result_cache_;
    mutable std::size_t reuse_count_ = 0;
    mutable std::size_t basis_runs_ = 0;
};

} // namespace scene
