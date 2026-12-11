// 用于本工程精简模型的类型别名，避免循环依赖。
#pragma once

#include <string>
#include <vector>

namespace station {
struct Vec2;

// 已排定时间的巡检站：在 [from,to) 期间位于测点 probe。
struct TimedStation {
    double from_s = 0;
    double to_s = 0;
    int probe = 0;
};

struct TimedCrew {
    std::string id;
    std::string path;
    double entered_s = 0;
    double station_interval_s = 0.16;
    double limits_peak_pa = 1e9;
    double dose_pa2_s = 1e9;
    double deadline_s = -1;
    double used_dose_pa2_s = 0;
    double used_peak_pa = 0;
    bool used_measured = false;
    double used_uncertainty_dose = 0;
    double used_uncertainty_peak = 0;
    bool fixed_test = false;
    double fixed_test_start_s = -1;
    int fixed_test_probe = -1;
    std::string exit_path;
};
} // namespace station
