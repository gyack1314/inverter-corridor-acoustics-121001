#include "acoustics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace acoustics {
namespace {
constexpr double kPi = 3.141592653589793238462643383279502884;

inline std::size_t cell_index(int nx, int i, int j) {
    return static_cast<std::size_t>(j) * nx + i;
}
inline std::size_t face_x_index(int nx, int i, int j) {
    return static_cast<std::size_t>(j) * (nx + 1) + i;
}
inline std::size_t face_y_index(int nx, int j, int i) {
    return static_cast<std::size_t>(j) * nx + i;
}
}

Field::Field(const Config& config, double time_step) {
    nx_ = config.cells_x;
    ny_ = config.cells_y;
    dx_ = config.extent_x / nx_;
    dy_ = config.extent_y / ny_;
    c_ = config.sound_speed;
    rho_ = config.air_density;
    b_ = config.damping;
    dt_ = time_step;
    if (nx_ <= 1 || ny_ <= 1 || !(dx_ > 0) || !(dy_ > 0) || !(dt_ > 0))
        throw std::runtime_error("声场网格或时间步无效");
    p_.assign(static_cast<std::size_t>(nx_) * ny_, 0.0);
    p_prev_ = p_;
    rate_.assign(p_.size(), 0.0);
    ux_.assign(static_cast<std::size_t>(nx_ + 1) * ny_, 0.0);
    uy_.assign(static_cast<std::size_t>(nx_) * (ny_ + 1), 0.0);
    screen_face_.assign(static_cast<std::size_t>(nx_ + 1) * ny_, 0);
    screen_z_.assign(screen_face_.size(), 0.0);
    source_frequency_hz_ = config.sources.frequency_hz;
    edges_ = config.edges;
    set_sources(config.sources.entries);
    for (const auto& screen : config.screens) add_screen(screen, -1);
}

Field::Field(int nx, int ny, double dx, double dy, double c, double rho, double b, double dt) {
    nx_ = nx;
    ny_ = ny;
    dx_ = dx;
    dy_ = dy;
    c_ = c;
    rho_ = rho;
    b_ = b;
    dt_ = dt;
    p_.assign(static_cast<std::size_t>(nx_) * ny_, 0.0);
    p_prev_ = p_;
    rate_.assign(p_.size(), 0.0);
    ux_.assign(static_cast<std::size_t>(nx_ + 1) * ny_, 0.0);
    uy_.assign(static_cast<std::size_t>(nx_) * (ny_ + 1), 0.0);
    screen_face_.assign(static_cast<std::size_t>(nx_ + 1) * ny_, 0);
    screen_z_.assign(screen_face_.size(), 0.0);
    source_frequency_hz_ = 92;
}

void Field::set_initial(const std::vector<double>& pressure,
                        const std::vector<double>& rate) {
    if (pressure.size() != p_.size() || rate.size() != p_.size())
        throw std::runtime_error("初始压力与变化率尺寸不符");
    p_ = pressure;
    rate_ = rate;
    p_prev_ = p_;
    time_ = 0;
    pending_initial_ = 1;
}

void Field::set_initial_velocity(const std::vector<double>& ux,
                                 const std::vector<double>& uy) {
    if (ux.size() != ux_.size() || uy.size() != uy_.size())
        throw std::runtime_error("初始速度尺寸不符");
    ux_ = ux;
    uy_ = uy;
}

void Field::add_screen(const Screen& screen, int) {
    if (screen.x_m < 0 || screen.x_m > nx_ * dx_ + 1e-12) return;
    int face = static_cast<int>(std::lround(screen.x_m / dx_));
    face = std::clamp(face, 0, nx_);
    const int j0 = std::clamp(static_cast<int>(std::ceil(screen.y_from_m / dy_ - 0.5)), 0, ny_ - 1);
    const int j1 = std::clamp(static_cast<int>(std::floor(screen.y_to_m / dy_ - 0.5)), 0, ny_ - 1);
    for (int j = j0; j <= j1; ++j) {
        const double y = (j + 0.5) * dy_;
        bool open = false;
        for (const auto& vent : screen.vents) {
            if (y > vent.first - 1e-12 && y < vent.second + 1e-12) {
                open = true;
                break;
            }
        }
        if (open) continue;
        const std::size_t index = face_x_index(nx_, face, j) - static_cast<std::size_t>(j) * 0;
        const std::size_t idx = static_cast<std::size_t>(j) * (nx_ + 1) + face;
        (void)index;
        screen_face_[idx] = 1;
        screen_z_[idx] = screen.impedance;
    }
}

void Field::clear_screens() {
    std::fill(screen_face_.begin(), screen_face_.end(), 0);
    std::fill(screen_z_.begin(), screen_z_.end(), 0.0);
}

void Field::apply_sources(double t_mid, double dt) {
    // 源为压力驱动（Pa/s^2），即 p_tt 方程的强迫项；以速度型中间量积分保持二阶精度。
    if (!source_enabled_) return;
    for (auto& patch : source_patches_) {
        const double omega = 2 * kPi * patch.frequency;
        const double s = std::sin(omega * t_mid + patch.phase.front());
        for (std::size_t k = 0; k < p_.size(); ++k) {
            if (patch.amplitude[k] == 0.0) continue;
            patch.accumulator[k] += dt * patch.amplitude[k] * s;
            p_[k] += dt * patch.accumulator[k];
        }
    }
}

void Field::set_source_enabled(bool enabled) { source_enabled_ = enabled; }

void Field::set_sources(const std::vector<Sources::Entry>& entries) {
    source_patches_.clear();
    const double frequency = source_frequency_hz_;
    for (const auto& entry : entries) {
        SourcePatch patch;
        patch.frequency = frequency;
        patch.amplitude.assign(p_.size(), 0.0);
        patch.phase.assign(p_.size(), entry.phase);
        patch.accumulator.assign(p_.size(), 0.0);
        const double sigma2 = 2 * entry.sigma * entry.sigma;
        for (int j = 0; j < ny_; ++j) {
            const double y = (j + 0.5) * dy_;
            for (int i = 0; i < nx_; ++i) {
                const double x = (i + 0.5) * dx_;
                patch.amplitude[cell_index(nx_, i, j)] = entry.amplitude *
                    std::exp(-((x - entry.x) * (x - entry.x) + (y - entry.y) * (y - entry.y)) / sigma2);
            }
        }
        source_patches_.push_back(std::move(patch));
    }
}

void Field::update_rate() {
    for (std::size_t k = 0; k < p_.size(); ++k)
        rate_[k] = (p_[k] - p_prev_[k]) / dt_;
}

void Field::step() { step(1); }

void Field::step(int n) {
    for (int k = 0; k < n; ++k) step_once();
}

void Field::step_once() {
    const double dt = dt_;
    const double hx = dx_, hy = dy_;
    const int nx = nx_, ny = ny_;
    const double zc = rho_ * c_;

    if (pending_initial_) {
        // 把初始速度推到半时间步：u^{1/2} = u^0 - (dt/2)/rho grad p^0。
        for (int j = 0; j < ny; ++j) {
            for (int i = 1; i < nx; ++i) {
                const std::size_t f = face_x_index(nx, i, j);
                ux_[f] -= 0.5 * dt / rho_ *
                    (p_[cell_index(nx, i, j)] - p_[cell_index(nx, i - 1, j)]) / hx;
            }
        }
        for (int j = 1; j < ny; ++j) {
            for (int i = 0; i < nx; ++i) {
                const std::size_t f = face_y_index(nx, j, i);
                uy_[f] -= 0.5 * dt / rho_ *
                    (p_[cell_index(nx, i, j)] - p_[cell_index(nx, i, j - 1)]) / hy;
            }
        }
        pending_initial_ = 0;
    }

    // 1) 由 n 时刻压力把速度推到 n+1/2（Yee 交错）。
    for (int j = 0; j < ny; ++j) {
        for (int i = 1; i < nx; ++i) {
            const std::size_t f = face_x_index(nx, i, j);
            ux_[f] -= dt / rho_ * (p_[cell_index(nx, i, j)] - p_[cell_index(nx, i - 1, j)]) / hx;
        }
    }
    for (int j = 1; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const std::size_t f = face_y_index(nx, j, i);
            uy_[f] -= dt / rho_ * (p_[cell_index(nx, i, j)] - p_[cell_index(nx, i, j - 1)]) / hy;
        }
    }

    // 2) 外边界阻抗：局部反应，入射与反射按特征关系处理。
    for (int j = 0; j < ny; ++j) {
        const std::size_t f = face_x_index(nx, 0, j);
        const std::size_t fe = face_x_index(nx, nx, j);
        if (edges_.west > 0) {
            const double uavg = 0.5 * (ux_[f] + ux_[f + 1]);
            const double pb = (p_[cell_index(nx, 0, j)] - zc * uavg) / (1 + zc / edges_.west);
            ux_[f] = -pb / edges_.west;
        } else {
            ux_[f] = 0;
        }
        if (edges_.east > 0) {
            const double uavg = 0.5 * (ux_[fe] + ux_[fe - 1]);
            const double pb = (p_[cell_index(nx, nx - 1, j)] + zc * uavg) / (1 + zc / edges_.east);
            ux_[fe] = pb / edges_.east;
        } else {
            ux_[fe] = 0;
        }
    }
    for (int i = 0; i < nx; ++i) {
        const std::size_t f = face_y_index(nx, 0, i);
        const std::size_t fn = face_y_index(nx, ny, i);
        if (edges_.south > 0) {
            const double uavg = 0.5 * (uy_[f] + uy_[f + nx]);
            const double pb = (p_[cell_index(nx, i, 0)] - zc * uavg) / (1 + zc / edges_.south);
            uy_[f] = -pb / edges_.south;
        } else {
            uy_[f] = 0;
        }
        if (edges_.north > 0) {
            const double uavg = 0.5 * (uy_[fn] + uy_[fn - nx]);
            const double pb = (p_[cell_index(nx, i, ny - 1)] + zc * uavg) / (1 + zc / edges_.north);
            uy_[fn] = pb / edges_.north;
        } else {
            uy_[fn] = 0;
        }
    }

    // 3) 屏障面：沿法向的阻性界面，两侧声压与速度决定过面速度。
    for (int j = 0; j < ny; ++j) {
        for (int i = 1; i < nx; ++i) {
            const std::size_t f = face_x_index(nx, i, j);
            if (!screen_face_[f]) continue;
            const double zs = screen_z_[f];
            const double ul = 0.5 * (ux_[f - 1] + ux_[f]);
            const double ur = 0.5 * (ux_[f] + ux_[f + 1]);
            const double pl = p_[cell_index(nx, i - 1, j)];
            const double pr = p_[cell_index(nx, i, j)];
            ux_[f] = (pl - pr + zc * (ul + ur)) / (zs + 2 * zc);
        }
    }

    // 4) 压力推进到 n+1。
    p_prev_.swap(p_);
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const std::size_t k = cell_index(nx, i, j);
            const double div = (ux_[face_x_index(nx, i + 1, j)] - ux_[face_x_index(nx, i, j)]) / hx +
                               (uy_[face_y_index(nx, j + 1, i)] - uy_[face_y_index(nx, j, i)]) / hy;
            p_prev_[k] = (p_prev_[k] * (1 - b_ * dt / 2) - dt * rho_ * c_ * c_ * div) / (1 + b_ * dt / 2);
        }
    }
    p_.swap(p_prev_);
    apply_sources(time_ + dt / 2, dt);
    time_ += dt_;
    update_rate();
}

void Field::advance_to(double target) {
    if (target < time_ - 1e-12) return;
    const int steps = static_cast<int>(std::ceil((target - time_) / dt_ - 1e-9));
    for (int n = 0; n < steps; ++n) step();
}

namespace {
double bilinear_cell(const std::vector<double>& data, int nx, int ny, double dx, double dy,
                     double x, double y) {
    double fx = x / dx - 0.5;
    double fy = y / dy - 0.5;
    fx = std::clamp(fx, 0.0, static_cast<double>(nx - 1));
    fy = std::clamp(fy, 0.0, static_cast<double>(ny - 1));
    const int i0 = std::min(static_cast<int>(std::floor(fx)), nx - 1);
    const int j0 = std::min(static_cast<int>(std::floor(fy)), ny - 1);
    const int i1 = std::min(i0 + 1, nx - 1);
    const int j1 = std::min(j0 + 1, ny - 1);
    const double wx = fx - i0;
    const double wy = fy - j0;
    const auto idx = [nx](int i, int j) { return static_cast<std::size_t>(j) * nx + i; };
    return (data[idx(i0, j0)] * (1 - wx) + data[idx(i1, j0)] * wx) * (1 - wy) +
           (data[idx(i0, j1)] * (1 - wx) + data[idx(i1, j1)] * wx) * wy;
}
}

double Field::sample_pressure(double x, double y) const {
    return bilinear_cell(p_, nx_, ny_, dx_, dy_, x, y);
}
double Field::sample_rate(double x, double y) const {
    return bilinear_cell(rate_, nx_, ny_, dx_, dy_, x, y);
}
double Field::sample_velocity_x(double x, double y) const {
    double fx = x / dx_;
    double fy = y / dy_ - 0.5;
    fx = std::clamp(fx, 0.0, static_cast<double>(nx_));
    fy = std::clamp(fy, 0.0, static_cast<double>(ny_ - 1));
    const int i0 = std::min(static_cast<int>(std::floor(fx)), nx_);
    const int j0 = std::min(static_cast<int>(std::floor(fy)), ny_ - 1);
    const int i1 = std::min(i0 + 1, nx_);
    const int j1 = std::min(j0 + 1, ny_ - 1);
    const double wx = fx - i0, wy = fy - j0;
    const auto idx = [this](int i, int j) { return static_cast<std::size_t>(j) * (nx_ + 1) + i; };
    return (ux_[idx(i0, j0)] * (1 - wx) + ux_[idx(i1, j0)] * wx) * (1 - wy) +
           (ux_[idx(i0, j1)] * (1 - wx) + ux_[idx(i1, j1)] * wx) * wy;
}
double Field::sample_velocity_y(double x, double y) const {
    double fx = x / dx_ - 0.5;
    double fy = y / dy_;
    fx = std::clamp(fx, 0.0, static_cast<double>(nx_ - 1));
    fy = std::clamp(fy, 0.0, static_cast<double>(ny_));
    const int i0 = std::min(static_cast<int>(std::floor(fx)), nx_ - 1);
    const int j0 = std::min(static_cast<int>(std::floor(fy)), ny_);
    const int i1 = std::min(i0 + 1, nx_ - 1);
    const int j1 = std::min(j0 + 1, ny_);
    const double wx = fx - i0, wy = fy - j0;
    const auto idx = [this](int i, int j) { return static_cast<std::size_t>(j) * nx_ + i; };
    return (uy_[idx(i0, j0)] * (1 - wx) + uy_[idx(i1, j0)] * wx) * (1 - wy) +
           (uy_[idx(i0, j1)] * (1 - wx) + uy_[idx(i1, j1)] * wx) * wy;
}

std::vector<double> cosine_mode(int nx, int ny, double lx, double ly,
                                double amplitude, int m, int n) {
    std::vector<double> out(static_cast<std::size_t>(nx) * ny);
    for (int j = 0; j < ny; ++j) {
        const double y = (j + 0.5) * ly / ny;
        for (int i = 0; i < nx; ++i) {
            const double x = (i + 0.5) * lx / nx;
            out[static_cast<std::size_t>(j) * nx + i] =
                amplitude * std::cos(m * kPi * x / lx) * std::cos(n * kPi * y / ly);
        }
    }
    return out;
}

std::vector<double> gaussian_travelling_velocity(int nx, int ny, double lx, double ly,
                                                 double amplitude, double sigma,
                                                 double cx, double cy, double rho,
                                                 double sign) {
    std::vector<double> out(static_cast<std::size_t>(nx + 1) * ny);
    for (int j = 0; j < ny; ++j) {
        const double y = (j + 0.5) * ly / ny;
        const double gy = std::exp(-(y - cy) * (y - cy) / (2 * sigma * sigma));
        for (int i = 0; i <= nx; ++i) {
            const double x = i * lx / nx;
            const double gx = std::exp(-(x - cx) * (x - cx) / (2 * sigma * sigma));
            out[static_cast<std::size_t>(j) * (nx + 1) + i] =
                sign * amplitude * gx * gy / (rho * 343.0);
        }
    }
    return out;
}

} // namespace acoustics

namespace acoustics {

Field::State Field::save_state() const {
    State s;
    s.pressure = p_;
    s.pressure_prev = p_prev_;
    s.rate = rate_;
    s.ux = ux_;
    s.uy = uy_;
    s.time = time_;
    return s;
}

void Field::restore_state(const State& state, bool as_initial) {
    if (state.pressure.size() != p_.size() || state.ux.size() != ux_.size() ||
        state.uy.size() != uy_.size())
        throw std::runtime_error("声场状态尺寸不符");
    p_ = state.pressure;
    p_prev_ = state.pressure_prev;
    rate_ = state.rate;
    ux_ = state.ux;
    uy_ = state.uy;
    time_ = state.time;
    pending_initial_ = 0;
    if (as_initial) {
        // 无上一时刻数据时，用变化率构造半步历史。
        p_prev_ = p_;
        for (std::size_t k = 0; k < p_.size(); ++k) p_prev_[k] = p_[k] - dt_ * rate_[k];
        pending_initial_ = 1;
    }
}

void Field::override_field(const std::vector<double>& pressure,
                           const std::vector<double>& ux,
                           const std::vector<double>& uy, double time) {
    if (pressure.size() != p_.size() || ux.size() != ux_.size() || uy.size() != uy_.size())
        throw std::runtime_error("接替场尺寸不符");
    p_ = pressure;
    ux_ = ux;
    uy_ = uy;
    time_ = time;
    pending_initial_ = 0;
    // 以当前压力重建半步速度，避免速度与压力不一致。
    const int nx = nx_, ny = ny_;
    const double dt = dt_;
    for (int j = 0; j < ny; ++j) {
        for (int i = 1; i < nx; ++i) {
            const std::size_t f = face_x_index(nx, i, j);
            ux_[f] -= 0.5 * dt / rho_ *
                (p_[cell_index(nx, i, j)] - p_[cell_index(nx, i - 1, j)]) / dx_;
        }
    }
    for (int j = 1; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const std::size_t f = face_y_index(nx, j, i);
            uy_[f] -= 0.5 * dt / rho_ *
                (p_[cell_index(nx, i, j)] - p_[cell_index(nx, i, j - 1)]) / dy_;
        }
    }
    p_prev_ = p_;
    for (std::size_t k = 0; k < p_.size(); ++k) p_prev_[k] = p_[k];
    update_rate();
}

} // namespace acoustics
