// KIỂM OFFLINE D01 (bộ quan sát nhiễu NDO (4) độ lợi hằng), không cần ROS/PX4. Hai chế độ:
// (1) "qs": BỘ QUAN SÁT ĐỨNG RIÊNG trên chất điểm m v̇ = m g e3 − f b3 + Δ, lực đẩy thật = lệnh (không trễ).
//     Kiểm: lực bậc → Δ̂ hội tụ đúng; lực hình sin → tỉ số biên độ, trễ pha khớp lý thuyết L/(s+L):
//     |Δ̂/Δ| = l/√(ω²+l²), pha −atan(ω/l).
// (2) vòng kín X650 (cùng mô hình với p07_offline_x650.cpp): 100 Hz giữ mẫu, đo trễ 5 ms, lệnh trễ thuần 13 ms
//     + bậc 1 τ = 35 ms (+ tre_them) trên f và M; không bão hòa rotor. Treo 5 s rồi Case I 0,5×, mũi hướng Đông.
//     Lực nhiễu theo x thế giới từ t = 15 s: "buoc" (A N), "sin<f>" (A·sin 2πf t), "sinb<f>" (sin + bậc A/2).
// Build: g++ -O2 -std=c++17 -I include -I /usr/include/eigen3 tools/d01_offline_x650.cpp -o /tmp/d01x
// Chạy:  /tmp/d01x qs <l> <buoc|sin<f>>
//        /tmp/d01x <p11|p07|d01> <he_so> [tre_them_s] [nhieu] [A_N] [sn]
//        he_so = gamma_x (p11, p07) hoặc l_dob (d01); p11 ở đây tắt θ̄_R (gamma_R 0) giống d01 → chỉ so kênh lực.
//        Thêm (06/12): /tmp/d01x <bo> <he_so> <tre> <nhieu> <A> <sn> <odom> <RTF> <lech>
//          odom = 1: vị trí lấy mẫu 250 Hz, v = sai phân vị trí (như gz_ground_truth); RTF: hệ số thời gian thực Gazebo;
//          lech (m): điểm đo thấp hơn khối tâm (0,24 = lỗi đo trước 06/12 → D01 l 4 mất ổn định, tái hiện Gazebo).
//          Biến môi trường TREO=1: treo tại chỗ, nhiễu bật t = 10 s (ca treo_* của thí nghiệm D).
#include "uav_research/danh_sach_bdk.hpp"
#include "uav_research/nen_tang/x500_control.hpp"
#include <cstdio>
#include <cstring>
#include <deque>
#include <random>

using namespace uav_research;

// Lực nhiễu (N, hệ quán tính NED) theo kiểu: "none", "buoc", "sin<f>", "sinb<f>".
static double T_ON = 15.0;
static Vector3 luc_nhieu(const std::string &kieu, double A, double t)
{
    if (t < T_ON || kieu == "none") return Vector3::Zero();
    const double s = t - T_ON;
    if (kieu == "buoc") return Vector3(A, 0, 0);
    if (kieu.rfind("sinb", 0) == 0) return Vector3(A * std::sin(2 * M_PI * std::atof(kieu.c_str() + 4) * s) + 0.5 * A, 0, 0);
    if (kieu.rfind("sin", 0) == 0) return Vector3(A * std::sin(2 * M_PI * std::atof(kieu.c_str() + 3) * s), 0, 0);
    return Vector3::Zero();
}

static int che_do_quan_sat(double l, const std::string &kieu)
{
    const double m = 3.0, g = 9.81, h = 0.01, dt = 0.0005, A = 2.0;
    D01Gains k; k.l_xy = k.l_z = l; k.h_on = -1.0;   // bỏ cổng cất cánh
    D01Observer o; o.reset();
    Vector3 x(0, 0, -2), v = Vector3::Zero();
    double next = 0, f = m * g, sai = 0, dinh_D = 0, dinh_Dh = 0; int n = 0;
    Vector3 Dh = Vector3::Zero();
    double t_qua_0_D = -1, t_qua_0_Dh = -1, Dtruoc = 0, Dhtruoc = 0;
    for (double t = 0; t < 40.0; t += dt)
    {
        const Vector3 D = luc_nhieu(kieu, A, t);
        if (t >= next)
        {
            next += h;
            Dh = o.update(x, v, m, g, h, true, k);
            f = m * g + 1.5 * std::sin(1.3 * t);          // lực đẩy thay đổi tùy ý: Δ̂ không được phụ thuộc f
            o.ghi_luc(f, Vector3::UnitZ());
            if (t > 30.0)
            {
                sai = std::max(sai, std::abs(Dh.x() - D.x()));
                dinh_D = std::max(dinh_D, std::abs(D.x() - (kieu.rfind("sinb", 0) == 0 ? 0.5 * A : 0.0)));
                dinh_Dh = std::max(dinh_Dh, std::abs(Dh.x() - (kieu.rfind("sinb", 0) == 0 ? 0.5 * A : 0.0)));
                // thời điểm qua 0 đi lên lần đầu sau 30 s → trễ pha
                if (t_qua_0_D < 0 && Dtruoc < 0 && D.x() >= 0) t_qua_0_D = t;
                if (t_qua_0_D > 0 && t_qua_0_Dh < 0 && Dhtruoc < 0 && Dh.x() >= 0) t_qua_0_Dh = t;
                Dtruoc = D.x(); Dhtruoc = Dh.x(); ++n;
            }
        }
        const Vector3 a = Vector3(0, 0, g) - f / m * Vector3::UnitZ() + D / m;
        x += dt * v; v += dt * a;
    }
    if (kieu == "buoc")
        std::printf("qs l=%.1f buoc 2 N: Dhat_x cuoi %.4f N, Dhat_z %.4f N (dung: 2, 0)\n", l, Dh.x(), Dh.z());
    else
    {
        const double w = 2 * M_PI * std::atof(kieu.c_str() + (kieu.rfind("sinb", 0) == 0 ? 4 : 3));
        std::printf("qs l=%.1f %s: bien do %.3f (ly thuyet %.3f), tre pha %.1f do (ly thuyet %.1f), Dhat_z %.4f\n", l,
                    kieu.c_str(), dinh_Dh / dinh_D, l / std::sqrt(w * w + l * l), 360.0 * (t_qua_0_Dh - t_qua_0_D) * w / (2 * M_PI),
                    std::atan(w / l) * 180 / M_PI, Dh.z());
    }
    (void)sai; (void)n;
    return 0;
}

int main(int argc, char **argv)
{
    const std::string bo = argc > 1 ? argv[1] : "d01";
    if (bo == "qs") return che_do_quan_sat(argc > 2 ? std::atof(argv[2]) : 4.0, argc > 3 ? argv[3] : "buoc");
    const double he_so = argc > 2 ? std::atof(argv[2]) : 4.0;
    const double tau_them = argc > 3 ? std::atof(argv[3]) : 0.0;
    const std::string kieu = argc > 4 ? argv[4] : "buoc";
    const double A = argc > 5 ? std::atof(argv[5]) : 2.0;
    const double sn = argc > 6 ? std::atof(argv[6]) : 0.0;   // nhiễu đo: σ vận tốc (m/s); σ ω = sn/2 (rad/s)
    const double lech = argc > 9 ? std::atof(argv[9]) : 0.0;
    const bool treo = std::getenv("TREO") != nullptr; if (treo) T_ON = 10.0;
    const bool che_do_odom = argc > 7 && std::atoi(argv[7]) == 1;
    std::mt19937 rng(1); std::normal_distribution<double> N01(0, 1);
    P01Parameters p = x650_parameters();
    p.attitude_scale *= 0.49; p.rate_scale *= 0.7;   // att_bw_scale 0,7 như node
    DocThamSo doc{[&](const std::string &n, double d) {
                      if (n == "gamma_x" || n == "l_dob") return he_so;
                      if (n == "gamma_R") return 0.0;
                      if (n == "dob_h_on") return -1.0;   // bắt đầu trên không
                      if (n == "B_theta_R") return 0.3;
                      return d; },
                  [&](const std::string &, bool d) { return d; }};
    std::unique_ptr<Controller> c = tao_bo_dieu_khien(bo, p, p.m, doc);
    const double RTF = argc > 8 ? std::atof(argv[8]) : 1.0;
    const double dt = 0.0005, Tc = 0.01 * RTF, T_end = 45.0;
    const Vector3 x0(0, 0, -2);
    Vector3 x = x0, v = Vector3::Zero(), w = Vector3::Zero();
    Matrix3 R = Eigen::AngleAxisd(M_PI / 2, Vector3::UnitZ()).toRotationMatrix();
    const Matrix3 J = p.J;
    std::deque<std::pair<double, Eigen::Vector4d>> hang;
    Eigen::Vector4d u_cmd(p.m * p.g, 0, 0, 0), u_act = u_cmd;
    std::deque<P01State> do_tre;
    double next_c = 0, rms = 0, emax = 0, rms2 = 0, emax2 = 0, Mhf = 0; int n = 0, n2 = 0;
    Vector3 Mtruoc = Vector3::Zero();
    const double tau = 0.035 + tau_them, tre_thuan = 0.013, tre_do = 0.005;
    for (double t = 0; t < T_end; t += dt)
    {
        static double t_od = 0; static Vector3 x_od_cu = x, v_od = Vector3::Zero(); static P01State s_od;
        if (che_do_odom) {
          if (t >= t_od) { const Vector3 xm = x + R * Vector3(0, 0, lech); t_od += 0.004; v_od = (xm - x_od_cu) / 0.004; x_od_cu = xm; s_od.x = xm; s_od.v = v_od; s_od.R = R; }
          s_od.omega = w; do_tre.push_back(s_od);
        } else {
        P01State s; s.x = x; s.v = v + sn * Vector3(N01(rng), N01(rng), N01(rng)); s.R = R;
        s.omega = w + 0.5 * sn * Vector3(N01(rng), N01(rng), N01(rng));
        do_tre.push_back(s); }
        while (do_tre.size() > (size_t)(tre_do / dt) + 1) do_tre.pop_front();
        if (t >= next_c)
        {
            next_c += Tc;
            const double tt = std::max(0.0, t / RTF - 5.0);
            P01Reference r = reference_case1(treo ? 0.0 : 0.5 * tt);
            const Vector3 o0 = reference_case1(0).x;
            r.x = x0 + (r.x - o0); r.v *= 0.5; r.a *= 0.25; r.j *= 0.125; r.snap *= 0.0625;
            if (t < 5.0 || treo) { r.v.setZero(); r.a.setZero(); r.j.setZero(); r.snap.setZero(); }
            r.b1 = Vector3::UnitY(); r.b1_dot.setZero(); r.b1_ddot.setZero();
            P01Control o = c->compute(do_tre.front(), p, r, Tc / RTF, true);
            hang.push_back({t + tre_thuan, Eigen::Vector4d(o.f, o.M.x(), o.M.y(), o.M.z())});
            const double e = (do_tre.front().x - r.x).norm();
            if (t > 6.0) { rms += e * e; ++n; emax = std::max(emax, e); }
            if (t > T_ON) { rms2 += e * e; ++n2; emax2 = std::max(emax2, e); }
            if (t > 6.0) Mhf += (o.M - Mtruoc).squaredNorm();
            Mtruoc = o.M;
            if (!std::isfinite(e) || e > 5.0)
            {
                std::printf("%s he_so=%.1f tre_them=%.3f %s: PHAN KY t=%.2f\n", bo.c_str(), he_so, tau_them, kieu.c_str(), t);
                return 0;
            }
        }
        while (!hang.empty() && hang.front().first <= t) { u_cmd = hang.front().second; hang.pop_front(); }
        u_act += dt / tau * (u_cmd - u_act);
        const Vector3 a = Vector3(0, 0, p.g) - u_act[0] / p.m * R.col(2) + luc_nhieu(kieu, A, t) / p.m;
        const Vector3 wd = J.inverse() * (u_act.tail<3>() - w.cross(J * w));
        x += dt * v; v += dt * a; w += dt * wd;
        R = R * Eigen::AngleAxisd(w.norm() * dt, w.norm() > 1e-12 ? Vector3(w.normalized()) : Vector3::UnitX()).toRotationMatrix();
    }
    std::printf("%s he_so=%.1f tre_them=%.3f %s A=%.1f sn=%.3f: RMS %.2f / max %.2f cm; sau 15 s RMS %.2f / max %.2f cm; dM %.4f\n",
                bo.c_str(), he_so, tau_them, kieu.c_str(), A, sn, 100 * std::sqrt(rms / n), 100 * emax,
                100 * std::sqrt(rms2 / n2), 100 * emax2, std::sqrt(Mhf / n));
}
