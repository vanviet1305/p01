#pragma once
// THAM CHIẾU "TREO, ĐỘ CAO DAO ĐỘNG HÌNH SIN" (reference_mode:=z_sin) — thí nghiệm phân biệt B1 (05/12/2026).
//  Mục đích: giữ vị trí ngang và hướng mũi cố định, cho độ cao dao động để LỰC ĐẨY f biến thiên mạnh trong khi
//  khối tâm r_C không đổi. Mômen do lệch khối tâm ∝ f: P07 (bù f·r̂_C) bù đúng ở mọi f; P11 (θ̄_R hằng, N·m) chỉ
//  bù đúng ở f trung bình → sai số tư thế dao động theo f.
//  z (NED) = start.z − A·sin θ (lên trước), θ = 2π·φ(t)/period, φ(t) tăng/giảm tốc êm trong ramp giây (phase_ramp
//  như Case I, đường tròn) để v = 0 ở hai đầu. Gia tốc đỉnh ≈ A·(2π/period)² → f ≈ m(g ± A·ω²).
#include "uav_research/chung/x500_reference.hpp"
#include <cmath>
#include <stdexcept>

namespace uav_research
{
inline double z_sin_duration(double period, int cycles, double ramp) { return cycles * period + ramp; }

inline P01Reference reference_z_sin(double t, const Eigen::Vector3d &start, const Eigen::Vector3d &heading,
                                    double amp, double period, int cycles, double ramp)
{
    if (!std::isfinite(t) || !(period > 0) || cycles < 1 || !(ramp > 0) || !(amp >= 0))
        throw std::invalid_argument("Invalid z_sin parameters");
    const double duration = z_sin_duration(period, cycles, ramp);
    auto d = phase_ramp(t, ramp);
    const auto stop = phase_ramp(t - (duration - ramp), ramp);
    for (int i = 0; i < 5; ++i) d[i] -= stop[i];
    const double w = 2.0 * M_PI / period;
    const double th = w * d[0], t1 = w * d[1], t2 = w * d[2], t3 = w * d[3], t4 = w * d[4];
    const double s = std::sin(th), c = std::cos(th);
    const double g[5] = {amp * s, amp * c, -amp * s, -amp * c, amp * s};   // g(θ) = A·sin θ và đạo hàm theo θ
    double h[5];                                                            // đạo hàm theo thời gian (Faà di Bruno)
    h[0] = g[0];
    h[1] = g[1] * t1;
    h[2] = g[2] * t1 * t1 + g[1] * t2;
    h[3] = g[3] * t1 * t1 * t1 + 3 * g[2] * t1 * t2 + g[1] * t3;
    h[4] = g[4] * std::pow(t1, 4) + 6 * g[3] * t1 * t1 * t2 + 3 * g[2] * t2 * t2 + 4 * g[2] * t1 * t3 + g[1] * t4;

    P01Reference ref = reference_hover(start, heading);
    const Eigen::Vector3d up(0.0, 0.0, -1.0);   // NED: lên = −z
    ref.x = start + h[0] * up;
    ref.v = h[1] * up;
    ref.a = h[2] * up;
    ref.j = h[3] * up;
    ref.snap = h[4] * up;
    return ref;
}
} // namespace uav_research
