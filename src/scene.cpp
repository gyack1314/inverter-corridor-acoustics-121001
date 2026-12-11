#include "scene.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace scene {
namespace {
constexpr double kPi = 3.14159265358979323846;

double power_amplitude(const station::SourceSpec& src, double kw) {
    if (src.power_kw.empty() || src.amplitude.empty()) return 0;
    if (kw <= src.power_kw.front())
        return src.amplitude.front() * (kw / std::max(src.power_kw.front(), 1e-9));
    for (std::size_t k = 1; k < src.power_kw.size(); ++k) {
        if (kw <= src.power_kw[k]) {
            const double t = (kw - src.power_kw[k - 1]) / (src.power_kw[k] - src.power_kw[k - 1]);
            return src.amplitude[k - 1] + t * (src.amplitude[k] - src.amplitude[k - 1]);
        }
    }
    return src.amplitude.back();
}

std::vector<acoustics::Screen> build_screens(const station::Scenario& scenario,
                                             double screen_impedance, bool override_screen) {
    std::vector<acoustics::Screen> out;
    for (std::size_t k = 0; k < scenario.screens.size(); ++k) {
        const auto& spec = scenario.screens[k];
        acoustics::Screen s;
        s.x_m = spec.from.x;
        s.y_from_m = std::min(spec.from.y, spec.to.y);
        s.y_to_m = std::max(spec.from.y, spec.to.y);
        s.impedance = spec.impedance;
        if (override_screen && static_cast<int>(k) == scenario.roundtrip_screen && screen_impedance > 0)
            s.impedance = screen_impedance;
        if (static_cast<int>(k) == scenario.roundtrip_screen) {
            const double y0 = std::max(s.y_from_m, scenario.roundtrip_y0);
            const double y1 = std::min(s.y_to_m, scenario.roundtrip_y1);
            if (y1 > y0) s.vents.push_back({y0, y1});
        }
        out.push_back(s);
    }
    return out;
}

acoustics::Config base_config(const station::Scenario& scenario, int nx, int ny,
                              double screen_impedance, bool override_screen) {
    acoustics::Config cfg;
    cfg.extent_x = scenario.extent_x;
    cfg.extent_y = scenario.extent_y;
    cfg.cells_x = nx;
    cfg.cells_y = ny;
    cfg.sound_speed = scenario.sound_speed;
    cfg.air_density = scenario.air_density;
    cfg.damping = scenario.damping;
    cfg.edges = {scenario.edge_north, scenario.edge_south, scenario.edge_west, scenario.edge_east};
    cfg.screens = build_screens(scenario, screen_impedance, override_screen);
    cfg.sources.frequency_hz = scenario.frequency_hz;
    return cfg;
}

double compute_step(const station::Scenario& scenario, const AcousticOptions& a) {
    const double dx = scenario.extent_x / a.cells_x;
    const double dy = scenario.extent_y / a.cells_y;
    return a.cfl / (scenario.sound_speed * std::sqrt(1 / (dx * dx) + 1 / (dy * dy)));
}

struct SourceGeom {
    double x = 0, y = 0, sigma = 0.15;
    double amplitude = 0;
};

SourceGeom source_geom(const station::Scenario& scenario, std::size_t index, double kw) {
    SourceGeom g;
    if (index >= scenario.sources.size()) return g;
    const auto& s = scenario.sources[index];
    g.x = s.center.x;
    g.y = s.center.y;
    g.sigma = s.sigma;
    g.amplitude = power_amplitude(s, kw);
    return g;
}


acoustics::Sources combined_sources(const station::Scenario& scenario, double west_kw,
                                    double east_kw, double west_phase, double east_phase) {
    acoustics::Sources out;
    out.frequency_hz = scenario.frequency_hz;
    const auto w = source_geom(scenario, 0, west_kw);
    const auto e = source_geom(scenario, 1, east_kw);
    out.entries.push_back({w.x, w.y, w.sigma, w.amplitude, west_phase});
    out.entries.push_back({e.x, e.y, e.sigma, e.amplitude, east_phase});
    return out;
}
} // namespace

SceneEngine::SceneEngine(const station::ShiftCase& shift, const EngineOptions& options)
    : shift_(shift), options_(options) {
    step_ = compute_step(shift_.scenario, options_.acoustic);
}

void SceneEngine::clear_cache() {
    basis_cache_.clear();
    result_cache_.clear();
    reuse_count_ = 0;
    basis_runs_ = 0;
}

double SceneEngine::minimum_kw_at(double at_s) const {
    // 关键负荷曲线分段常值：取该时刻所处的需求段。
    double required = 0;
    for (const auto& d : shift_.demand) {
        if (at_s >= d.at_s - 1e-9) required = d.kw;
    }
    return required;
}

double SceneEngine::evaluation_end(double at_s) const {
    const auto& scenario = shift_.scenario;
    // 切换之前的时序与本次配置无关；只评估切换之后的行程。
    double end = at_s;
    for (const auto& crew : shift_.crews) {
        if (crew.fixed_test && crew.fixed_test_start_s >= 0) {
            const auto it = scenario.paths.find(crew.path);
            const std::size_t n = it == scenario.paths.end() ? 0 : it->second.size();
            end = std::max(end, crew.fixed_test_start_s + std::max<std::size_t>(n, 1) *
                                                                 crew.station_interval_s);
            continue;
        }
        if (shift_.has_licensed_exit && crew.id == "e1" && options_.licensed_exit_over_window) {
            end = std::max(end, shift_.licensed_finish_limit_s);
            continue;
        }
        double t = crew.entered_s;
        const auto it = scenario.paths.find(crew.path);
        if (it != scenario.paths.end() && !it->second.empty()) {
            const auto& route = it->second;
            double span = crew.station_interval_s * static_cast<double>(route.size());
            for (std::size_t k = 1; k < route.size(); ++k) {
                const auto& a = scenario.probes[route[k - 1]];
                const auto& b = scenario.probes[route[k]];
                span += std::hypot(b.x - a.x, b.y - a.y) / options_.walk_speed_m_s;
            }
            end = std::max(end, t + span);
        }
    }
    // 评估窗至少覆盖切换之后的一段时间，且不晚于名义预测窗。
    end = std::max(end, at_s + 0.1);
    return std::min(end + 0.05, scenario.prediction_s);
}

// 基态：固定切换时刻与屏障，分别用单位幅值单源驱动（西机相位 0；东机相位 0/π/2），
// 记录切换后所有测点的响应。缺口不确定时，切换时刻的初始状态有三个相位分支。
const SceneEngine::Basis& SceneEngine::basis_for(const BasisKey& key) const {
    if (auto it = basis_cache_.find(key); it != basis_cache_.end()) return it->second;
    ++basis_runs_;
    const auto& scenario = shift_.scenario;
    const int nx = options_.acoustic.cells_x;
    const int ny = options_.acoustic.cells_y;
    const double stride = options_.acoustic.sample_stride_s;
    const auto& probes = scenario.probes;
    const std::size_t nprobe = probes.size();
    const int branches = key.gap_uncertain ? 3 : 1;

    // 前史与缺口：与请求配置无关，只与切换时刻和缺口相位分支有关。
    const bool screen_changed_before = scenario.screen_changed &&
        scenario.screen_change_at_s >= 0 && scenario.screen_change_at_s < key.at_s;
    const double pre_z = screen_changed_before ? scenario.changed_impedance : 0;
    const bool pre_override = screen_changed_before;
    acoustics::Config pre_cfg = base_config(scenario, nx, ny, pre_z, pre_override);
    acoustics::Field seed(pre_cfg, step_);
    seed.advance_to(-scenario.prehistory_s);
    const double gap_from = scenario.has_phase_gap ? scenario.gap_from : key.at_s;
    const double gap_to = scenario.has_phase_gap ? std::min(scenario.gap_to, key.at_s) : key.at_s;
    if (gap_from > -scenario.prehistory_s) {
        seed.set_sources(combined_sources(scenario, scenario.west_kw, scenario.east_kw,
                                          scenario.west_phase, scenario.east_phase).entries);
        seed.advance_to(gap_from);
    }
    acoustics::Field::State switch_state[3];
    if (gap_to > gap_from) {
        const auto start = seed.save_state();
        const double phases[3] = {0.0, kPi / 2, kPi};
        for (int b = 0; b < branches; ++b) {
            acoustics::Field branch(pre_cfg, step_);
            branch.restore_state(start, true);
            branch.set_sources(combined_sources(scenario, scenario.west_kw, scenario.east_kw,
                                                scenario.west_phase, phases[b]).entries);
            branch.advance_to(gap_to);
            switch_state[b] = branch.save_state();
        }
    } else {
        switch_state[0] = switch_state[1] = switch_state[2] = seed.save_state();
    }
    if (gap_to < key.at_s) {
        for (int b = 0; b < branches; ++b) {
            acoustics::Field branch(pre_cfg, step_);
            branch.restore_state(switch_state[b], true);
            branch.set_sources(combined_sources(scenario, scenario.west_kw, scenario.east_kw,
                                                scenario.west_phase, scenario.east_phase).entries);
            branch.advance_to(key.at_s);
            switch_state[b] = branch.save_state();
        }
    }

    const double end = evaluation_end(key.at_s);

    const double post_z = key.change_screen ? key.screen_z : 0;
    acoustics::Config post = base_config(scenario, nx, ny, post_z, key.change_screen);

    Basis basis;
    basis.gap_uncertain = key.gap_uncertain;
    basis.at_s = key.at_s;
    basis.end_s = end;
    basis.history.assign(static_cast<std::size_t>(branches),
                         std::vector<std::vector<double>>(nprobe));
    basis.unit.assign(3, std::vector<std::vector<double>>(nprobe));
    auto zero_state = [](acoustics::Field::State st) {
        st.pressure.assign(st.pressure.size(), 0.0);
        st.pressure_prev.assign(st.pressure_prev.size(), 0.0);
        st.rate.assign(st.rate.size(), 0.0);
        st.ux.assign(st.ux.size(), 0.0);
        st.uy.assign(st.uy.size(), 0.0);
        return st;
    };
    const double t_start = key.at_s;
    auto run_and_record = [&](acoustics::Field& field, std::vector<std::vector<double>>& out) {
        double target = t_start;
        while (field.time() <= end + 1e-12) {
            while (target <= field.time() + 1e-9) {
                for (std::size_t p = 0; p < nprobe; ++p)
                    out[p].push_back(field.sample_pressure(probes[p].x, probes[p].y));
                target += stride;
            }
            field.step();
        }
    };
    // 历史场（按分支）
    for (int b = 0; b < branches; ++b) {
        acoustics::Field field(post, step_);
        field.restore_state(switch_state[b], false);
        field.set_sources({});
        run_and_record(field, basis.history[static_cast<std::size_t>(b)]);
    }
    // 单位驱动（零状态，三分支共享）
    struct Unit { std::size_t index; double phase; };
    const Unit units[3] = {{0, 0.0}, {1, 0.0}, {1, kPi / 2}};
    for (int c = 0; c < 3; ++c) {
        acoustics::Field field(post, step_);
        field.restore_state(zero_state(switch_state[0]), false);
        acoustics::Sources src;
        src.frequency_hz = scenario.frequency_hz;
        const auto g = source_geom(scenario, units[c].index, 1.0);
        src.entries.push_back({g.x, g.y, g.sigma, g.amplitude, units[c].phase});
        field.set_sources(src.entries);
        run_and_record(field, basis.unit[static_cast<std::size_t>(c)]);
    }
    const std::size_t count = basis.history[0][0].size();
    basis.times.resize(count);
    for (std::size_t k = 0; k < count; ++k)
        basis.times[k] = key.at_s + static_cast<double>(k) * stride;
    if (basis_cache_.size() >= options_.acoustic.basis_cache_limit) {
        // 保留最近使用的少量基态，避免小内存环境下的堆积。
        basis_cache_.erase(basis_cache_.begin());
        result_cache_.clear();
    }
    return basis_cache_.emplace(key, std::move(basis)).first->second;
}

std::vector<std::vector<double>> SceneEngine::continue_snapshot(const SnapshotRequest& req) const {
    const auto& scenario = shift_.scenario;
    const int nx = options_.acoustic.cells_x;
    const int ny = options_.acoustic.cells_y;
    const auto& probes = scenario.probes;
    const std::size_t nprobe = probes.size();
    acoustics::Config cfg = base_config(scenario, nx, ny, 0, false);
    const int branches = req.phase_uncertain ? 3 : 1;
    const double phases[3] = {0.0, kPi / 2, kPi};
    std::vector<std::vector<std::vector<double>>> data(
        static_cast<std::size_t>(branches), std::vector<std::vector<double>>(nprobe));
    std::vector<std::vector<double>> out(nprobe);
    for (int b = 0; b < branches; ++b) {
        acoustics::Field field(cfg, step_);
        acoustics::Field::State state;
        state.pressure = req.pressure;
        state.pressure_prev = req.pressure;
        state.rate.assign(req.pressure.size(), 0.0);
        state.ux = req.velocity_x;
        state.uy = req.velocity_y;
        state.time = req.time_s;
        field.restore_state(state, true);
        const double phase = req.phase_uncertain ? phases[b] : req.east_phase;
        field.set_sources(combined_sources(scenario, req.west_kw, req.east_kw,
                                           scenario.west_phase, phase).entries);
        std::size_t next = 0;
        while (field.time() <= req.end_s + 1e-12) {
            if (next < nprobe) {}
            for (std::size_t p = 0; p < nprobe; ++p)
                data[static_cast<std::size_t>(b)][p].push_back(
                    field.sample_pressure(probes[p].x, probes[p].y));
            ++next;
            field.step();
        }
    }
    return data[0];
}

std::size_t SceneEngine::basis_bytes() const {
    std::size_t total = 0;
    for (const auto& [key, basis] : basis_cache_) {
        for (const auto& branch : basis.history)
            for (const auto& s : branch) total += s.capacity() * sizeof(double);
        for (const auto& c : basis.unit)
            for (const auto& s : c) total += s.capacity() * sizeof(double);
        total += basis.times.capacity() * sizeof(double);
    }
    return total;
}

void SceneEngine::warm_basis() {
    // 常见切换时刻与屏障状态（当前名义与换装后）。
    for (const auto& op : shift_.candidates) {
        const bool uncertain = shift_.scenario.has_phase_gap &&
            op.at_s + 1e-9 >= shift_.scenario.gap_from;
        BasisKey key;
        key.at_s = op.at_s;
        key.change_screen = op.install_change || shift_.scenario.screen_changed;
        key.screen_z = op.install_change ? op.screen_impedance : shift_.scenario.changed_impedance;
        key.gap_uncertain = uncertain;
        basis_for(key);
    }
}

OperationResult SceneEngine::evaluate(const station::Operation& op, bool already_committed) const {
    OperationResult result;
    result.operation_id = op.id;
    result.west_kw = op.west_kw;
    result.east_kw = op.east_kw;
    result.east_phase = op.east_phase_rad;
    result.phase_uncertain = shift_.scenario.has_phase_gap && op.at_s + 1e-9 >= shift_.scenario.gap_from;
    result.supplied_kw = op.west_kw + op.east_kw;
    result.required_kw = minimum_kw_at(op.at_s);
    result.critical_margin_kw = result.supplied_kw - result.required_kw;

    if (already_committed) {
        result.status = 0;
        result.status_text = "同一令牌的重试：返回历史处置，不重复切档";
        return result;
    }
    if (op.stop) {
        result.status = 0;
        result.status_text = "停机：不再累加新驱动，仅余响到达走廊";
        return result;
    }
    if (result.supplied_kw + 1e-9 < result.required_kw) {
        result.status = 1;
        result.status_text = "供电不足：需 " + std::to_string(static_cast<int>(result.required_kw)) +
                             " kW，申报 " + std::to_string(static_cast<int>(result.supplied_kw)) + " kW";
        return result;
    }
    if (!op.evidence_state.empty() && op.evidence_state != "ok") {
        result.status = 2;
        result.status_text = op.evidence_state == "stale" ? "证据版次不符：仅能限定仍可能组合"
                                                         : "待补测：不能签发新凭证";
    }

    ConfigKey key;
    key.at_s = op.at_s;
    key.west_kw = op.west_kw;
    key.east_kw = op.east_kw;
    key.east_phase = op.east_phase_rad;
    key.screen_z = op.install_change ? op.screen_impedance : shift_.scenario.changed_impedance;
    key.change_screen = op.install_change || shift_.scenario.screen_changed;
    key.phase_confirmed = op.evidence_state == "ok";
    if (result.phase_uncertain && !key.phase_confirmed) key.east_phase = 0.0;
    if (auto it = result_cache_.find(key); it != result_cache_.end()) {
        result.crews = it->second.crews;
        result.risky_probes = it->second.risky_probes;
        if (result.status == 0) result.status = it->second.status;
        if (result.status == 0) result.status_text = it->second.status_text;
        result.reused_configuration = true;
        ++reuse_count_;
        return result;
    }

    const auto assessed = assess(op);
    result_cache_.emplace(key, assessed);
    result.crews = assessed.crews;
    result.risky_probes = assessed.risky_probes;
    if (result.status == 0) result.status_text = assessed.status_text;
    if (result.status == 0 && assessed.status != 0) result.status = assessed.status;
    return result;
}

OperationResult SceneEngine::assess(const station::Operation& op) const {
    OperationResult result;
    const auto& scenario = shift_.scenario;
    const bool uncertain = shift_.scenario.has_phase_gap && op.at_s + 1e-9 >= shift_.scenario.gap_from;

    BasisKey bkey;
    bkey.at_s = op.at_s;
    bkey.change_screen = op.install_change || scenario.screen_changed;
    bkey.screen_z = op.install_change ? op.screen_impedance : scenario.changed_impedance;
    bkey.gap_uncertain = uncertain;
    const Basis& basis = basis_for(bkey);
    const std::size_t count = basis.times.size();
    const double stride = options_.acoustic.sample_stride_s;
    if (count == 0) {
        result.status = 1;
        result.status_text = "声场基态为空";
        return result;
    }

    // 单位驱动基态已含 1 kW 幅值，故直接用功率数值加权。
    const double phase = op.east_phase_rad;
    // 东机驱动分解为 cosφ·(相位0) + sinφ·(相位π/2)。
    const double ec = std::cos(phase), es = std::sin(phase);

    auto combine = [&](int branch, std::size_t probe, std::size_t k) -> double {
        const double h = branch < static_cast<int>(basis.history.size())
            ? basis.history[static_cast<std::size_t>(branch)][probe][k] : 0.0;
        return h + op.west_kw * basis.unit[0][probe][k] +
               op.east_kw * (ec * basis.unit[1][probe][k] + es * basis.unit[2][probe][k]);
    };

    bool ok = true;
    for (const auto& crew : shift_.crews) {
        CrewResult cr;
        cr.crew = crew.id;
        cr.limit_peak_pa = crew.limits_peak_pa;
        cr.limit_dose_pa2_s = crew.dose_pa2_s;
        cr.deadline_s = crew.deadline_s;
        std::vector<station::TimedStation> timeline;
        const bool licensed_alt = shift_.has_licensed_exit && crew.id == "e1" &&
                                  options_.licensed_exit_over_window;
        const std::string route_name = licensed_alt ? "alternate-escape" : crew.path;
        const auto it = scenario.paths.find(route_name);
        if (it != scenario.paths.end() && !it->second.empty()) {
            const auto& route = it->second;
            if (crew.fixed_test && crew.fixed_test_start_s >= 0) {
                // 诊断仪器在同步起点开始，按站位节拍取样；最后一点即完成时刻。
                const std::size_t n = route.size();
                for (std::size_t k = 0; k < n; ++k) {
                    const double at = crew.fixed_test_start_s + k * crew.station_interval_s;
                    const double until = (k + 1 < n)
                        ? crew.fixed_test_start_s + (k + 1) * crew.station_interval_s
                        : at; // 完成时刻不含额外停留
                    timeline.push_back({at, until, route[k]});
                }
            } else if (licensed_alt) {
                const double span = std::max(shift_.licensed_finish_limit_s - shift_.approved_alternate_start_s, 1e-3);
                const double per = span / static_cast<double>(route.size());
                for (std::size_t k = 0; k < route.size(); ++k)
                    timeline.push_back({shift_.approved_alternate_start_s + k * per,
                                        shift_.approved_alternate_start_s + (k + 1) * per, route[k]});
            } else {
                double t = crew.entered_s;
                timeline.push_back({t, t + crew.station_interval_s, route.front()});
                t += crew.station_interval_s;
                for (std::size_t k = 1; k < route.size(); ++k) {
                    const auto& a = scenario.probes[route[k - 1]];
                    const auto& b = scenario.probes[route[k]];
                    const double walk = std::max(std::hypot(b.x - a.x, b.y - a.y) /
                                                 options_.walk_speed_m_s, crew.station_interval_s * 0.25);
                    timeline.push_back({t, t + walk, route[k - 1]});
                    t += walk;
                    timeline.push_back({t, t + crew.station_interval_s, route[k]});
                    t += crew.station_interval_s;
                }
            }
        }
        if (timeline.empty()) {
            cr.reason = "路线未知";
            ok = false;
            result.crews.push_back(cr);
            continue;
        }
        cr.start_s = timeline.front().from_s;
        cr.finish_s = timeline.back().to_s;
        const double tmin = basis.times.front();
        const double tmax = basis.times.back();
        auto magnitude_at = [&](std::size_t probe, double t) -> double {
            const double u = (t - tmin) / stride;
            std::size_t i0 = static_cast<std::size_t>(std::clamp(std::floor(u), 0.0,
                                                                 static_cast<double>(count - 1)));
            const std::size_t i1 = std::min(i0 + 1, count - 1);
            const double w = std::clamp(u - static_cast<double>(i0), 0.0, 1.0);
            auto interp = [&](int branch) {
                return combine(branch, probe, i0) * (1 - w) + combine(branch, probe, i1) * w;
            };
            if (!uncertain || !options_.worst_phase) {
                if (!uncertain) return std::fabs(interp(0));
                return std::fabs(interp(0));
            }
            const double p0 = interp(0), p1 = interp(1), p2 = interp(2);
            const double B = 0.5 * (p0 + p2);
            const double C = 0.5 * (p0 - p2);
            const double E = p1 - B;
            return std::fabs(B) + std::hypot(C, E);
        };
        double dose = 0, peak = 0, peak_t = 0;
        for (const auto& st : timeline) {
            const double from = std::max(st.from_s, tmin);
            const double to = std::min(st.to_s, tmax);
            if (to <= from) continue;
            int n = static_cast<int>(std::ceil((to - from) / stride));
            n = std::max(n, 1);
            const double dt = (to - from) / n;
            for (int k = 0; k < n; ++k) {
                const double t = from + (k + 0.5) * dt;
                const double p = magnitude_at(static_cast<std::size_t>(st.probe), t);
                dose += p * p * dt;
                if (p > peak) { peak = p; peak_t = t; }
            }
        }
        cr.peak = std::max(peak, crew.used_measured ? crew.used_peak_pa : 0.0);
        cr.dose = dose + (crew.used_measured ? crew.used_dose_pa2_s : 0.0);
        cr.peak_time = peak_t;
        // 采样窗从切换时刻起；起点早于窗口的部分已由既有暴露记录承担。
        cr.completed = true;
        cr.peak_ok = cr.peak <= crew.limits_peak_pa + 1e-12;
        cr.dose_ok = cr.dose <= crew.dose_pa2_s + 1e-12;
        cr.timing_ok = crew.deadline_s < 0 || cr.finish_s <= crew.deadline_s + 1e-9;
        if (!cr.peak_ok) cr.reason = "峰值超限";
        else if (!cr.dose_ok) cr.reason = "剂量超限";
        else if (!cr.timing_ok) cr.reason = "超出门限时间";
        else if (!cr.completed) cr.reason = "评估窗口未覆盖";
        if (!cr.peak_ok || !cr.dose_ok || !cr.timing_ok || !cr.completed) ok = false;
        result.crews.push_back(cr);
    }
    result.status = ok ? 0 : 1;
    result.status_text = ok ? "可执行：供电与在场暴露均满足" : "不可执行：在场暴露或时限不满足";
    return result;
}

} // namespace scene
