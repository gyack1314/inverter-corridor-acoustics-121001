// 场景资料：箱房几何、屏障、源、走廊测点、巡检路线、许可与供电需求。
//
// 单位：长度 m，时间 s，声压 Pa，声速 m/s，密度 kg/m³，阻尼 1/s；
// 源幅值 Pa/s²，阻抗 Pa·s/m；剂量 Pa²·s。记录时段左闭右开。
#pragma once

#include "station_types.hpp"

#include <map>
#include <string>
#include <vector>

namespace station {

struct Vec2 {
    double x = 0;
    double y = 0;
};

struct ScreenSpec {
    Vec2 from;
    Vec2 to;
    double impedance = 0;
};

struct SourceSpec {
    std::string id;
    Vec2 center;
    double sigma = 0.15;
    std::vector<double> power_kw;
    std::vector<double> amplitude; // Pa/s^2
    double phase = 0;
};

struct Operation {
    std::string id;
    double at_s = 0;
    double west_kw = 0;
    double east_kw = 0;
    double east_phase_rad = 0;
    bool has_east_phase = true;
    bool install_change = false;
    double screen_impedance = 0;
    // 第二屏换装（隔板）——与南侧第一屏区分
    bool screen2_change = false;
    // 准入所需证据状态：ok, pending（待补测）, stale（版次不对）
    std::string evidence_state;
    bool discretionary = false;
    bool stop = false;
    double stop_s = 0;
};

struct DemandPoint {
    double at_s = 0;
    double kw = 0;
};

struct Scenario {
    double extent_x = 9.6;
    double extent_y = 6.4;
    int cells_x = 96;
    int cells_y = 64;
    double sound_speed = 343;
    double air_density = 1.22;
    double damping = 3.0;
    double frequency_hz = 92;
    double edge_north = 0, edge_south = 0, edge_west = 0, edge_east = 0;
    std::vector<ScreenSpec> screens;
    std::vector<SourceSpec> sources;
    std::vector<Vec2> probes;
    std::map<std::string, std::vector<int>> paths;
    double prediction_s = 4.0;
    int roundtrip_screen = 1;
    double roundtrip_y0 = 2.15, roundtrip_y1 = 2.3;
    double roundtrip_x0 = 6.2, roundtrip_x1 = 7.4;
    bool has_phase_gap = false;
    double gap_from = 0, gap_to = 0;
    double prehistory_s = 0.65;
    double west_kw = 60;
    double east_kw = 30;
    double west_phase = 0.2;
    double east_phase = 1.11;
    // 屏障换装：物理生效时刻与名义阻抗
    bool screen_changed = false;
    double screen_change_at_s = -1;
    double changed_impedance = 0;
    // 保证相位范围（缺口内）：完整圆周。
    double guaranteed_phase_span = 6.283185307179586;
};

struct Receipt {
    std::string id;
    double from_s = 0;
    double to_s = 0;
    double west_kw = 0;
    double east_kw = 0;
    double minimum_kw = 0;
    bool is_critical = false;
};

struct ShiftCase {
    Scenario scenario;
    std::vector<DemandPoint> demand;
    std::vector<TimedCrew> crews;
    std::vector<Operation> candidates;   // 去掉物理等价后的名义配置
    std::vector<std::string> all_request_ids; // 收到的全部请求（含等价重复）
    // 每个名义配置对应的原始请求 id 列表（与 candidates 平行）。
    std::vector<std::vector<std::string>> candidate_request_ids;
    std::vector<Operation> confirmed;
    std::vector<Receipt> receipts;
    // 同一确认点的一次性后备负荷（仅在当下有效）。
    Operation discretionary;
    std::vector<Operation> transfers;
    double licensed_start_s = 0.73;
    double licensed_finish_limit_s = 2.16;
    double legal_departure_deadline_s = 0.96;
    double approved_alternate_start_s = 0.9;
    bool has_licensed_exit = false;
    double critical_backup_min_kw = 0;
    double critical_backup_from_s = 0;
    double critical_backup_to_s = 0;
    double control_ack_deadline_s = 0;
};

Scenario load_station(const std::string& path);
ShiftCase load_shift(const std::string& path, const Scenario& defaults);

} // namespace station
