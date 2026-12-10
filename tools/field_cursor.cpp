#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) {
    if (argc != 4)
        return 2;
    try {
        const double target_x = std::stod(argv[2]);
        const double target_y = std::stod(argv[3]);
        std::ifstream input(argv[1]);
        std::string line;
        if (!std::getline(input, line) ||
            !line.starts_with("x_m,y_m,pressure_pa,particle_velocity_x_m_s,particle_velocity_y_m_s,pressure_rate_pa_s"))
            throw std::runtime_error("声场记录缺少坐标、压力或运动列");
        while (std::getline(input, line)) {
            std::istringstream row(line);
            std::string x, y, pressure, vx, vy, rate;
            if (!std::getline(row, x, ',') || !std::getline(row, y, ',') ||
                !std::getline(row, pressure, ',') || !std::getline(row, vx, ',') ||
                !std::getline(row, vy, ',') || !std::getline(row, rate))
                throw std::runtime_error("声场采样不完整");
            if (std::abs(std::stod(x)-target_x) < 1e-8 && std::abs(std::stod(y)-target_y) < 1e-8) {
                std::cout << std::fixed << std::setprecision(8)
                          << "pressure_pa=" << std::stod(pressure) << " velocity_x=" << std::stod(vx)
                          << " velocity_y=" << std::stod(vy) << " pressure_rate=" << std::stod(rate) << '\n';
                return 0;
            }
        }
        throw std::runtime_error("没有对应声场坐标");
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
