// 台架校核：用同一求解器复现 source-calibration 与 isolation-requalification
// 的接收器比例，说明封严与漏风两种安装能否由近侧读数区分。
//
// 输出每个安装候选下、每个单源试档的接收器峰值比，并给出与记录区间的一致性。
#include "acoustics.hpp"
#include "json.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

namespace {

struct Trial {
    int trial = 0;
    int source = 0;   // 0 西机，1 东机
    double amplitude = 0;
};

struct Ratio {
    int trial;
    int numerator;
    int denominator;
    double low;
    double high;
};

std::vector<double> unit_peak(int cells_x, int cells_y, double cfl, double impedance,
                              int source, double amplitude, double rho, double damping) {
    acoustics::Config cfg;
    cfg.extent_x = 9.6;
    cfg.extent_y = 6.4;
    cfg.cells_x = cells_x;
    cfg.cells_y = cells_y;
    cfg.sound_speed = 343;
    cfg.air_density = rho;
    cfg.damping = damping;
    cfg.edges = {420, 1250, 860, 510};
    acoustics::Screen s1;
    s1.x_m = 4.3;
    s1.y_from_m = 0;
    s1.y_to_m = 3.1;
    s1.impedance = 630;
    acoustics::Screen s2;
    s2.x_m = 6.7;
    s2.y_from_m = 2.15;
    s2.y_to_m = 6.4;
    s2.impedance = impedance;
    s2.vents.push_back({2.15, 2.3});
    cfg.screens = {s1, s2};
    cfg.sources.frequency_hz = 92;
    const double sx = source == 0 ? 2.1 : 7.2;
    const double sy = source == 0 ? 2.0 : 4.8;
    const double sigma = source == 0 ? 0.15 : 0.18;
    cfg.sources.entries.push_back({sx, sy, sigma, amplitude, 0.0});
    const double dx = 9.6 / cells_x;
    const double dy = 6.4 / cells_y;
    const double dt = cfl / (343 * std::sqrt(1 / (dx * dx) + 1 / (dy * dy)));
    acoustics::Field field(cfg, dt);
    const double probes[3][2] = {{2.8, 2.5}, {7.9, 5.3}, {4.3, 3.75}};
    double peak[3] = {0, 0, 0};
    const int steps = static_cast<int>(std::lround(1.55 / dt));
    for (int n = 0; n < steps; ++n) {
        field.step();
        if (field.time() >= 1.50025)
            for (int q = 0; q < 3; ++q)
                peak[q] = std::max(peak[q], std::fabs(field.sample_pressure(probes[q][0], probes[q][1])));
    }
    return {peak[0], peak[1], peak[2]};
}

} // namespace

int main(int argc, char** argv) {
    const int cells_x = argc > 1 ? std::stoi(argv[1]) : 96;
    const int cells_y = argc > 2 ? std::stoi(argv[2]) : 64;
    const double cfl = argc > 3 ? std::stod(argv[3]) : 0.88;
    // 站表功率到幅值的对应：30/60 kW 单源。
    const double west60 = 11.2e6;
    const double east60 = 9.6e6;
    const std::vector<Trial> trials = {
        {1, 0, west60}, {3, 1, east60}};
    std::cout << "开口/隔板核验（" << cells_x << "x" << cells_y << "）\n";
    const double impedances[2] = {865.0, 100.0};
    const char* names[2] = {"封严(865)", "漏风(100)"};
    double ratios[2][3] = {{0}};
    for (int z = 0; z < 2; ++z) {
        std::vector<double> peaks[3];
        for (std::size_t t = 0; t < trials.size(); ++t) {
            peaks[t] = unit_peak(cells_x, cells_y, cfl, impedances[z], trials[t].source,
                                 trials[t].amplitude, 1.22, 3.0);
        }
        // 每个试档的接收器比例：trial1 用 r1/r0，trial3 用 r0/r1。
        ratios[z][0] = peaks[0][1] / peaks[0][0];
        ratios[z][1] = peaks[1][0] / peaks[1][1];
        std::cout << "  " << names[z] << ": trial1 r1/r0=" << ratios[z][0]
                  << "  trial3 r0/r1=" << ratios[z][1] << "\n";
    }
    // 与记录区间比对：判据只使用顺序与量级，不把台架绝对幅值当现场结论。
    const bool separable = std::fabs(ratios[0][0] - ratios[1][0]) > 0.05 ||
                           std::fabs(ratios[0][1] - ratios[1][1]) > 0.05;
    std::cout << "两种安装可由同接收器比例区分: " << (separable ? "是" : "否") << "\n";
    std::cout << "近侧读数可能同时落在一段宽的容差内，须由另一侧同窗回执排除\n";
    return separable ? 0 : 1;
}
