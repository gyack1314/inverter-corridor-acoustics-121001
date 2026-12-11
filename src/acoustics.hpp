// 箱房声学：交错网格有限体积 + 二阶时间推进。
//
// 连续方程（线性声学，压力演化含速度比例阻尼 b）：
//     p_t = -rho c^2 div(u) - b p
//     u_t = -(1/rho) grad(p)
// 硬壁为法向速度为零；阻抗壁为 p = Z (u.n) 的局部反应边界；屏障为薄界面，
// 以局部反应界面标定：跨界面用法向声压与速度连续（阻性界面）近似，
// 即界面法向速度 u_s = (p_L - p_R + rho c (u_L + u_R)) / (Z_s + 2 rho c)。
//
// 空间用顶点交错网格：压力在单元中心，x/y 速度在单元面。时间用显式二阶
// 中点法。该格式在均匀硬壁矩形内与可分离模态的解析解二阶收敛。
#pragma once

#include <cstddef>
#include <functional>
#include <string>
#include <vector>

namespace acoustics {

struct EdgeImpedance {
    double north = 0; // pa*s/m，<0 视为硬壁
    double south = 0;
    double west = 0;
    double east = 0;
};

struct Screen {
    double x_m = 0;         // 分隔面 x 坐标
    double y_from_m = 0;
    double y_to_m = 0;
    double impedance = 0;   // pa*s/m
    // 开口区间（法向通气），按 y 区间给定，与屏障重叠时扣除
    std::vector<std::pair<double, double>> vents;
};

struct Sources {
    // 每个源的驱动为高斯面源 amp * exp(-((x-x0)^2+(y-y0)^2)/(2 sigma^2)) * sin(omega t + phase)
    double frequency_hz = 92;
    struct Entry {
        double x = 0, y = 0, sigma = 0.15;
        double amplitude = 0; // Pa/s^2
        double phase = 0;     // rad
    };
    std::vector<Entry> entries;
};

struct Config {
    double extent_x = 9.6;
    double extent_y = 6.4;
    int cells_x = 96;
    int cells_y = 64;
    double sound_speed = 343;
    double air_density = 1.22;
    double damping = 3.0;
    EdgeImpedance edges;
    std::vector<Screen> screens;
    Sources sources;
    double volume_source = 0; // 可选的内域源（用于校准）
};

class Field {
public:
    Field(const Config& config, double time_step);
    Field(int nx, int ny, double dx, double dy, double c, double rho, double b, double dt);

    void set_initial(const std::vector<double>& pressure,
                     const std::vector<double>& rate);
    // 设定初始法向速度（按解析行波），缺省为零。
    void set_initial_velocity(const std::vector<double>& ux,
                              const std::vector<double>& uy);

    // 推进到目标时刻（累积推进，不重置）。
    void advance_to(double time);
    // 以给定站位速度前进一个时间步（step(n) 为 n 步）。
    void step();
    void step(int n);

    double time() const { return time_; }
    double dt() const { return dt_; }
    int nx() const { return nx_; }
    int ny() const { return ny_; }
    double dx() const { return dx_; }
    double dy() const { return dy_; }

    const std::vector<double>& pressure() const { return p_; }
    std::vector<double>& pressure() { return p_; }
    const std::vector<double>& velocity_x() const { return ux_; }
    const std::vector<double>& velocity_y() const { return uy_; }
    const std::vector<double>& pressure_rate() const { return rate_; }

    // 双线性采样，越界夹取到边界。
    double sample_pressure(double x, double y) const;
    double sample_rate(double x, double y) const;
    double sample_velocity_x(double x, double y) const;
    double sample_velocity_y(double x, double y) const;

    void add_screen(const Screen& screen, int edge_id);
    void clear_screens();

    // 完整状态（用于场拼接与证据接续）。
    struct State {
        std::vector<double> pressure;
        std::vector<double> pressure_prev;
        std::vector<double> rate;
        std::vector<double> ux;
        std::vector<double> uy;
        double time = 0;
    };
    bool has_state() const { return !p_.empty(); }
    std::size_t pressure_size() const { return p_.size(); }
    std::size_t ux_size() const { return ux_.size(); }
    std::size_t uy_size() const { return uy_.size(); }
    State save_state() const;
    void restore_state(const State& state, bool as_initial);
    // 以给定压力/速度覆盖当前物理场（用于接收件接替）。
    void override_field(const std::vector<double>& pressure,
                        const std::vector<double>& ux,
                        const std::vector<double>& uy, double time);

    // 源控制：多源压力驱动；可随时启停或改幅值/相位。
    void set_sources(const std::vector<Sources::Entry>& entries);
    void set_source_enabled(bool enabled);

private:
    void step_once();
    void build_masks();
    void apply_sources(double t_mid, double dt);
    void update_rate();

    int nx_ = 0, ny_ = 0;
    double dx_ = 0, dy_ = 0;
    double c_ = 343, rho_ = 1.22, b_ = 3.0, dt_ = 0;
    std::vector<double> p_, p_prev_;
    std::vector<double> ux_, uy_;
    std::vector<double> rate_;
    std::vector<unsigned char> screen_face_;  // 面是否被屏障占据
    std::vector<double> screen_z_;
    struct SourcePatch {
        std::vector<double> amplitude;
        std::vector<double> phase;
        std::vector<double> accumulator; // 速度型中间量
        double frequency = 92;
    };
    std::vector<SourcePatch> source_patches_;
    bool source_enabled_ = true;
    double source_frequency_hz_ = 92;
    double time_ = 0;
    double applied_time_ = 0;
    EdgeImpedance edges_;
    std::vector<double> sample_buf_;
    int pending_initial_ = 0;
};

// 便捷函数：解析余弦模态（用于校准件），返回给定网格上的压力分布。
std::vector<double> cosine_mode(int nx, int ny, double lx, double ly,
                                double amplitude, int m, int n);

// 解析行波高斯包（field-rise/fall 样式）的初始速度。
std::vector<double> gaussian_travelling_velocity(int nx, int ny, double lx, double ly,
                                                 double amplitude, double sigma,
                                                 double cx, double cy, double rho,
                                                 double sign);

} // namespace acoustics
