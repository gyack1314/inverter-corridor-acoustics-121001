#include "station_model.hpp"
#include "json.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

namespace station {
namespace {

Vec2 read_vec2(const json::Value& v) {
    if (!v.is_array() || v.size() < 2) throw std::runtime_error("坐标必须是二元数组");
    return Vec2{v.at(0).as_number(), v.at(1).as_number()};
}

std::vector<double> read_doubles(const json::Value& v) {
    std::vector<double> out;
    for (const auto& item : v.as_array()) out.push_back(item.as_number());
    return out;
}

std::string read_string(const json::Value& v) {
    return v.is_string() ? v.as_string() : std::string();
}

} // namespace

Scenario load_station(const std::string& path) {
    const json::Value doc = json::load_file(path);
    Scenario s;
    if (auto e = doc.find("extent_m")) {
        s.extent_x = e->at(0).as_number();
        s.extent_y = e->at(1).as_number();
    }
    if (auto g = doc.find("grid")) {
        s.cells_x = g->at(0).as_int();
        s.cells_y = g->at(1).as_int();
    }
    s.sound_speed = doc.number_or("c_m_s", s.sound_speed);
    s.air_density = doc.number_or("air_density_kg_m3", s.air_density);
    s.damping = doc.number_or("volume_damping_s_inv", s.damping);
    s.frequency_hz = doc.number_or("source_frequency_hz", s.frequency_hz);
    s.prediction_s = doc.number_or("prediction_s", s.prediction_s);
    if (auto edges = doc.find("edge_impedances_pa_s_m")) {
        s.edge_north = edges->number_or("north", 0);
        s.edge_south = edges->number_or("south", 0);
        s.edge_west = edges->number_or("west", 0);
        s.edge_east = edges->number_or("east", 0);
    }
    if (auto screens = doc.find("screens")) {
        for (const auto& item : screens->as_array()) {
            ScreenSpec sc;
            sc.from = read_vec2(item.at("from_m"));
            sc.to = read_vec2(item.at("to_m"));
            sc.impedance = item.at("impedance_pa_s_m").as_number();
            s.screens.push_back(sc);
        }
    }
    if (auto sources = doc.find("sources")) {
        for (const auto& item : sources->as_array()) {
            SourceSpec src;
            src.id = read_string(item.at("id"));
            src.center = read_vec2(item.at("xy_m"));
            src.sigma = item.number_or("stddev_m", 0.15);
            src.power_kw = read_doubles(item.at("power_kw"));
            if (auto a = item.find("source_amplitude_pa_s2")) src.amplitude = read_doubles(*a);
            s.sources.push_back(src);
        }
    }
    if (auto probes = doc.find("probes_m")) {
        for (const auto& item : probes->as_array()) s.probes.push_back(read_vec2(item));
    }
    if (auto paths = doc.find("paths")) {
        for (const auto& [name, value] : paths->as_object()) {
            std::vector<int> idx;
            for (const auto& p : value.as_array()) idx.push_back(p.as_int());
            s.paths[name] = idx;
        }
    }
    if (auto r = doc.find("roundtrip_opening")) {
        if (auto x = r->find("x_range_m")) {
            s.roundtrip_x0 = x->at(0).as_number();
            s.roundtrip_x1 = x->at(1).as_number();
        }
        if (auto y = r->find("y_range_m")) {
            s.roundtrip_y0 = y->at(0).as_number();
            s.roundtrip_y1 = y->at(1).as_number();
        }
        s.roundtrip_screen = static_cast<int>(r->number_or("screen_index", 1));
    }
    return s;
}

ShiftCase load_shift(const std::string& path, const Scenario& defaults) {
    const json::Value doc = json::load_file(path);
    ShiftCase shift;
    shift.scenario = defaults;

    if (auto d = doc.find("demand_kw")) {
        for (const auto& item : d->as_array())
            shift.demand.push_back(DemandPoint{item.at(0).as_number(), item.at(1).as_number()});
    }
    if (auto current = doc.find("current")) {
        shift.scenario.west_kw = current->number_or("west_kw", shift.scenario.west_kw);
        shift.scenario.east_kw = current->number_or("east_kw", shift.scenario.east_kw);
        shift.scenario.west_phase = current->number_or("west_phase_rad", shift.scenario.west_phase);
        shift.scenario.east_phase = current->number_or("east_phase_rad", shift.scenario.east_phase);
        shift.scenario.prehistory_s = current->number_or("prehistory_s", shift.scenario.prehistory_s);
    }
    if (auto g = doc.find("licence_gaps")) {
        if (auto t = g->find("at_s")) {
            const auto& a = t->as_array();
            if (a.size() >= 2) {
                shift.scenario.has_phase_gap = true;
                shift.scenario.gap_from = a.at(0).as_number();
                shift.scenario.gap_to = a.at(1).as_number();
            }
        }
    }
    if (auto su = doc.find("screen_update")) {
        if (auto pg = su->find("phase_gap_s")) {
            const auto& a = pg->as_array();
            if (a.size() >= 2) {
                shift.scenario.gap_from = a.at(0).as_number();
                shift.scenario.gap_to = a.at(1).as_number();
                shift.scenario.has_phase_gap = true;
            }
        }
        if (su->contains("at_s")) {
            shift.scenario.screen_changed = true;
            shift.scenario.screen_change_at_s = su->number_or("at_s", 0);
            shift.scenario.changed_impedance = su->number_or("changed_impedance", 0);
        }
    }
    if (auto traj = doc.find("trajectory")) {
        for (const auto& item : traj->as_array()) {
            TimedCrew crew;
            crew.id = read_string(item.at("crew"));
            if (item.contains("path")) crew.path = item.at("path").as_string();
            crew.entered_s = item.number_or("entered_s", 0);
            crew.station_interval_s = item.number_or("station_interval_s", 0.16);
            crew.limits_peak_pa = item.number_or("limits_peak_pa", 1e9);
            crew.dose_pa2_s = item.number_or("dose_pa2_s", 1e9);
            if (item.contains("exit")) crew.exit_path = item.at("exit").as_string();
            crew.deadline_s = item.number_or("deadline_s", -1);
            if (item.contains("fixed_test_start_s")) {
                crew.fixed_test = true;
                crew.fixed_test_start_s = item.at("fixed_test_start_s").as_number();
            }
            // 场提供已记录的巡检暴露；未记录则为 0。
            if (item.contains("completed_dose_pa2_s")) {
                crew.used_measured = true;
                crew.used_dose_pa2_s = item.at("completed_dose_pa2_s").as_number();
            }
            if (item.contains("completed_peak_pa")) {
                crew.used_measured = true;
                crew.used_peak_pa = item.at("completed_peak_pa").as_number();
            }
            shift.crews.push_back(crew);
        }
    }
    if (auto review = doc.find("venue_sound_review_profile")) {
        for (auto& crew : shift.crews) {
            if (crew.id == "e1") {
                crew.used_measured = true;
                crew.used_dose_pa2_s = review->number_or("completed_e1_dose_by_checkpoint_pa2_s", 0) +
                    (review->contains("completed_exposure_uncertainty")
                         ? review->at("completed_exposure_uncertainty").number_or("dose_abs_pa2_s", 0) : 0);
                crew.used_peak_pa = review->number_or("completed_e1_peak_by_checkpoint_pa", 0) +
                    (review->contains("completed_exposure_uncertainty")
                         ? review->at("completed_exposure_uncertainty").number_or("peak_abs_pa", 0) : 0);
            }
        }
    }
    if (auto lic = doc.find("licensed_exit")) {
        shift.has_licensed_exit = true;
        shift.licensed_start_s = lic->number_or("start_s", shift.licensed_start_s);
        shift.licensed_finish_limit_s = lic->number_or("finish_limit_s", shift.licensed_finish_limit_s);
        shift.legal_departure_deadline_s = lic->number_or("legal_departure_deadline_s", shift.legal_departure_deadline_s);
        shift.approved_alternate_start_s = lic->number_or("approved_alternate_start_s", shift.approved_alternate_start_s);
    }
    if (auto receipts = doc.find("power_receipts")) {
        for (const auto& item : receipts->as_array()) {
            Receipt receipt;
            receipt.id = item.string_or("id", "");
            receipt.from_s = item.number_or("from_s", 0);
            receipt.to_s = item.number_or("to_s", 0);
            receipt.minimum_kw = item.number_or("minimum_kw", item.number_or("min_kw", 0));
            receipt.is_critical = receipt.id == "critical-backup";
            shift.receipts.push_back(receipt);
            if (item.string_or("id", "") == "critical-backup") {
                shift.critical_backup_min_kw = item.number_or("minimum_kw", 0);
                shift.critical_backup_from_s = item.number_or("from_s", 0);
                shift.critical_backup_to_s = item.number_or("to_s", 0);
                shift.control_ack_deadline_s = item.number_or("can_move_only_after_controller_ack_s", 0);
            }
        }
    }
    if (auto conditional = doc.find("conditional_visitor_supply")) {
        Operation op;
        op.id = conditional->string_or("id", "one-time-discretionary-backup");
        op.at_s = conditional->number_or("start_s", 0);
        op.west_kw = shift.scenario.west_kw;
        op.east_kw = shift.scenario.east_kw + conditional->number_or("additional_kw", 0);
        op.east_phase_rad = shift.scenario.east_phase;
        op.evidence_state = "candidate";
        op.discretionary = true;
        shift.discretionary = op;
    }
    if (auto ct = doc.find("control_transfer_requests")) {
        for (std::size_t k = 0; k < ct->size(); ++k) {
            const auto& item = ct->at(k);
            Operation op;
            op.id = "transfer-" + std::to_string(k);
            op.at_s = item.number_or("need_physical_switch_at_s", 0);
            if (auto we = item.find("west_east_kw")) {
                op.west_kw = we->at(0).as_number();
                op.east_kw = we->at(1).as_number();
            }
            shift.transfers.push_back(op);
        }
    }
    if (auto ops = doc.find("change_requests")) {
        // 只保留唯一供电组合与相位的名义配置；不同 original_choice_time_s 属重复提交。
        std::map<std::string, std::size_t> seen;
        for (const auto& item : ops->as_array()) {
            Operation op;
            op.id = "case-" + std::to_string(item.at("case").as_int());
            op.at_s = item.number_or("switch_s", 0);
            op.west_kw = item.number_or("west_kw", 0);
            op.east_kw = item.number_or("east_kw", 0);
            op.east_phase_rad = item.number_or("east_phase_rad", 0);
            const std::string key = std::to_string(op.at_s) + "/" + std::to_string(op.west_kw) + "/" +
                                    std::to_string(op.east_kw) + "/" + std::to_string(op.east_phase_rad);
            shift.all_request_ids.push_back(op.id);
            if (const auto found = seen.find(key); found != seen.end()) {
                shift.candidate_request_ids[found->second].push_back(op.id);
                continue;
            }
            shift.candidate_request_ids.emplace_back();
            shift.candidate_request_ids.back().push_back(op.id);
            seen[key] = shift.candidates.size();
            shift.candidates.push_back(op);
        }
    }
    return shift;
}

} // namespace station
