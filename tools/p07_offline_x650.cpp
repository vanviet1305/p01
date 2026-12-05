// KIỂM OFFLINE P07 trên mô hình X650 có trễ, so với P01 (không cần ROS/PX4).
// Vật rắn X650 (m 3 kg, J theo x650_parameters), hệ số như node (att_bw_scale 0,7, kx = 4m, kv = 3,2m).
// Trễ xấp xỉ chuỗi đo 01/12: điều khiển 100 Hz giữ mẫu, đo trễ 5 ms, lệnh trễ thuần 13 ms + bậc 1 τ = 35 ms
// trên f và M (thay cho motor). Không mô hình bão hòa rotor. Quỹ đạo Case I 0,5× (P01, w = 3,14), mũi hướng Đông.
// Build: g++ -O2 -std=c++17 -I include -I /usr/include/eigen3 tools/p07_offline_x650.cpp -o /tmp/p07x
// Chạy:  /tmp/p07x <bo> [tre_them_s]   bo = p01 | p07 | p07d (d_err) | p07d0 (d_err, k_rC = 0)
#include "uav_research/danh_sach_bdk.hpp"
#include "uav_research/nen_tang/x500_control.hpp"
#include <cstdio>
#include <cstring>
#include <deque>
#include <random>

using namespace uav_research;

int main(int argc, char **argv)
{
    const std::string bo = argc > 1 ? argv[1] : "p07";
    const double tau_them = argc > 2 ? std::atof(argv[2]) : 0.0;
    const double rCx = argc > 3 ? std::atof(argv[3]) : 0.0;   // lệch khối tâm thật theo x thân (m), từ t = 15 s
    const double sn = argc > 4 ? std::atof(argv[4]) : 0.0;    // nhiễu đo: σ vận tốc (m/s); σ ω = sn/2 (rad/s)
    std::mt19937 rng(1); std::normal_distribution<double> N01(0, 1);
    P01Parameters p = x650_parameters();
    p.attitude_scale *= 0.49; p.rate_scale *= 0.7;
    DocThamSo doc{[&](const std::string &n, double d) {
                      if (n == "k_rC" && bo == "p07d0") return 0.0;
                      if (n == "B_theta_R" && (bo == "p06" || bo == "p11")) return 0.3;
                      return d; },
                  [&](const std::string &n, bool d) { if (n == "p07_ff") return true; return d; }};
    std::unique_ptr<Controller> c;
    if (bo == "p01" || bo == "p07g" || bo == "p11" || bo == "p06") c = tao_bo_dieu_khien(bo == "p07g" ? "p07" : bo, p, p.m, doc);
    else
    {
        auto g = std::make_unique<P07Ctrl>(P07Gains{});
        (void)g;
        // dựng như nhánh "p07" rồi bật d_err nếu cần
        P07Gains gg;
        gg.kv_z = gg.kv_xy = p.kv; gg.lambda_z = gg.lambda_xy = p.kx / p.kv;
        gg.kp = p.attitude_scale; gg.kd = p.rate_scale; gg.gamma_z = gg.gamma_xy = 2.0;
        gg.k_rC = (bo == "p07d0") ? 0.0 : 0.5 * AdaptiveCtrl::default_gains(p).c2 / (p.m * p.g);
        gg.ff = true; gg.d_err = (bo != "p07");
        c = std::make_unique<P07Ctrl>(gg);
    }
    const double dt = 0.0005, Tc = 0.01, T_end = 30.0;
    const Vector3 x0(0, 0, -2);
    Vector3 x = x0, v = Vector3::Zero(), w = Vector3::Zero();
    Matrix3 R = Eigen::AngleAxisd(M_PI / 2, Vector3::UnitZ()).toRotationMatrix();
    const Matrix3 J = p.J;
    std::deque<std::pair<double, Eigen::Vector4d>> hang;   // lệnh chờ trễ thuần
    Eigen::Vector4d u_cmd(p.m * p.g, 0, 0, 0), u_act = u_cmd;
    std::deque<P01State> do_tre;                           // trạng thái chờ trễ đo
    double next_c = 0, rms = 0, emax = 0; int n = 0;
    const double tau = 0.035 + tau_them, tre_thuan = 0.013, tre_do = 0.005;
    for (double t = 0; t < T_end; t += dt)
    {
        P01State s; s.x = x; s.v = v + sn * Vector3(N01(rng), N01(rng), N01(rng)); s.R = R;
        s.omega = w + 0.5 * sn * Vector3(N01(rng), N01(rng), N01(rng));
        do_tre.push_back(s);
        while (do_tre.size() > (size_t)(tre_do / dt) + 1) do_tre.pop_front();
        if (t >= next_c)
        {
            next_c += Tc;
            const double tt = std::max(0.0, t - 5.0);   // 5 s treo rồi Case I 0,5×
            P01Reference r = reference_case1(0.5 * tt);
            const Vector3 o0 = reference_case1(0).x;
            r.x = x0 + (r.x - o0); r.v *= 0.5; r.a *= 0.25; r.j *= 0.125; r.snap *= 0.0625;
            if (t < 5.0) { r.v.setZero(); r.a.setZero(); r.j.setZero(); r.snap.setZero(); }
            r.b1 = Vector3::UnitY(); r.b1_dot.setZero(); r.b1_ddot.setZero();
            P01Control o = c->compute(do_tre.front(), p, r, Tc, true);
            hang.push_back({t + tre_thuan, Eigen::Vector4d(o.f, o.M.x(), o.M.y(), o.M.z())});
            const double e = (do_tre.front().x - r.x).norm();
            if (t > 6.0) { rms += e * e; ++n; emax = std::max(emax, e); }
            if (!std::isfinite(e) || e > 5.0) { std::printf("%s tre_them=%.3f: PHAN KY t=%.2f\n", bo.c_str(), tau_them, t); return 0; }
        }
        while (!hang.empty() && hang.front().first <= t) { u_cmd = hang.front().second; hang.pop_front(); }
        u_act += dt / tau * (u_cmd - u_act);
        const double rx = t >= 15.0 ? rCx : 0.0;
        const Vector3 M(u_act[1], u_act[2] - rx * u_act[0], u_act[3]);   // (17): M = M_c + r_x Z_c, Z_c = −f
        const Vector3 a = Vector3(0, 0, p.g) - u_act[0] / p.m * R.col(2);
        const Vector3 wd = J.inverse() * (M - w.cross(J * w));
        x += dt * v; v += dt * a; w += dt * wd;
        R = R * Eigen::AngleAxisd(w.norm() * dt, w.norm() > 1e-12 ? Vector3(w.normalized()) : Vector3::UnitX()).toRotationMatrix();
    }
    std::printf("%s tre_them=%.3f rCx=%.4f nhieu=%.3f: RMS %.2f cm, max %.2f cm\n", bo.c_str(), tau_them, rCx, sn, 100 * std::sqrt(rms / n), 100 * emax);
}
