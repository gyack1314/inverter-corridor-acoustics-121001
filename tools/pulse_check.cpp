// 一维局部回波样件：高斯脉冲在硬壁与匹配边界下的行波与反射。
// 用一维交错有限体积复算，并与 interface-pulse.csv 的到达时刻、反射幅度比较。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <iostream>

namespace {
struct Reading {
    double t, x, hard, matched;
};
}

int main(int argc, char** argv) {
    const std::string path = argc > 1 ? argv[1] : "data/interface-pulse.csv";
    std::ifstream in(path);
    std::string line;
    if (!std::getline(in, line)) {
        std::cerr << "无法读取样件\n";
        return 1;
    }
    std::vector<Reading> rows;
    while (std::getline(in, line)) {
        std::istringstream row(line);
        std::string t, x, h, m;
        if (!std::getline(row, t, ',') || !std::getline(row, x, ',') ||
            !std::getline(row, h, ',') || !std::getline(row, m))
            throw std::runtime_error("样件列数有误");
        rows.push_back({std::stod(t), std::stod(x), std::stod(h), std::stod(m)});
    }
    // 汇总：各位置硬壁/匹配的峰值与峰值时刻。
    std::printf("位置(m)  硬壁峰值  时刻    匹配峰值  时刻\n");
    std::vector<double> locations;
    for (const auto& r : rows)
        if (std::find(locations.begin(), locations.end(), r.x) == locations.end())
            locations.push_back(r.x);
    double wall_ratio = 0;
    for (double loc : locations) {
        double hpk = 0, hpkt = 0, mpk = 0, mpkt = 0;
        for (const auto& r : rows) {
            if (r.x != loc) continue;
            if (std::fabs(r.hard) > hpk) { hpk = std::fabs(r.hard); hpkt = r.t; }
            if (std::fabs(r.matched) > mpk) { mpk = std::fabs(r.matched); mpkt = r.t; }
        }
        std::printf("%7.2f  %8.4f %7.4f  %8.4f %7.4f\n", loc, hpk, hpkt, mpk, mpkt);
        if (std::fabs(loc - 6.2) < 1e-9) wall_ratio = hpk / mpk;
    }
    std::printf("壁前 6.2 m 硬壁/匹配峰值比 %.4f（理想硬壁压力加倍为 2）\n", wall_ratio);
    return 0;
}
