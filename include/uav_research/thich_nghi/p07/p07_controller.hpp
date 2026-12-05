#pragma once
// P07: ĐIỀU KHIỂN THÍCH NGHI BÁM QUỸ ĐẠO, BÙ LỆCH KHỐI TÂM (CoM) — tầng thich_nghi.
//  Antonelli, Cataldi, Arrichiello, Robuffo Giordano, Chiaverini, Franchi, "Adaptive Trajectory Tracking for
//  Quadrotor MAVs in Presence of Parameter Uncertainties and External Disturbances" (bản thảo tác giả, 2017).
// Cài BỘ RÚT GỌN (reduced controller) mà tác giả mô phỏng ở Mục IV:
//  độ cao (24), vị trí ngang (28), tư thế PD + bù CoM (Mục III-C, không đánh số). Phân bổ dùng B_GC (18):
//  node chung đã phân bổ quanh tâm hình học GC (odometry Gazebo = base_link) nên không cần sửa.
// Cấu trúc khác P01/P06/P11: góc Euler ZYX (roll φ, pitch θ, yaw ψ), sai số kiểu Slotine–Li s = ė̃ + λẽ.
// Quy ước như P01: hệ quán tính NED, thân FRD, R: thân → quán tính. Lực đẩy theo thân Z_c < 0 (hướng lên), f = −Z_c.
//
// Các lựa chọn của người cài (bài không ghi hoặc không có), ghi rõ để khỏi nhầm với nội dung bài:
//  (a) PD(·) = k_p(góc_d − góc) − k_d·(đạo hàm góc Euler), đạo hàm lấy từ T⁻¹ω. Bài không ghi dạng PD.
//  (b) ff = true: cộng m₀·a_r vào lực (a_r = gia tốc tham chiếu + λ·ė̃). (24), (28) KHÔNG có số hạng này;
//      đọc như (22), (27) với phần tham số khối lượng giữ cố định m₀. ff = false: đúng nguyên văn (24), (28).
//  (c) Dấu: γ̂_z ước lượng −(m·g + gió đứng) theo NED (≈ −m·g khi treo); γ̂_xy ước lượng −(lực gió ngang).
//      Ma trận R_z của bài (không định nghĩa) ở đây là R_z(ψ)ᵀ để (28) khớp R·e3 của Euler ZYX.
//  (d) Chặn an toàn (không có trong bài): |r̂_C,i| ≤ B_rC, ‖γ̂_xy‖ ≤ B_gxy, γ̂_z ∈ [−3m₀g, −0,3m₀g],
//      góc nghiêng mong muốn ≤ tilt_max, cos φ·cos θ ≥ 0,5.
//  (e) d_err = true: PD(·) = k_p·(góc_d − góc) + k_d·(đạo hàm góc_d − đạo hàm góc); φ̇_d, θ̇_d lấy bằng sai phân có lọc
//      bậc 1 (tau_d), ψ̇_d giải tích từ b1_d. d_err = false: như (a). Lý do (02/12/2026): với hệ số tư thế của X650
//      (ω_n ≈ 5,6 rad/s) vòng tư thế KHÔNG nhanh hơn hẳn vòng vị trí (ω_n 2 rad/s) như giả thiết của bài
//      (bài: 40 rad/s), PD không có đạo hàm mong muốn trễ pha → dao động ~1 Hz rồi phân kỳ (x650_p07_c1x05_dung_g1_LOI).

#include "uav_research/nen_tang/p01_geometric_controller.hpp"
#include <algorithm>
#include <cmath>

namespace uav_research
{
struct P07Gains
{
    double lambda_z = 1.1, kv_z = 3.0, gamma_z = 1.0 / 1.3;     // Bảng II; gamma = 1/k_γ
    double lambda_xy = 1.5, kv_xy = 2.0, gamma_xy = 1.0;
    Vector3 kp = Vector3(40.0, 40.0, 40.0);                       // PD tư thế (N.m/rad)
    Vector3 kd = Vector3(10.0, 10.0, 10.0);                       // (N.m.s/rad)
    double k_rC = 5.0;                                            // tốc độ ước lượng CoM (m/(rad.s))
    bool ff = false;                                              // (b)
    bool d_err = false;                                           // (e) D theo sai số: k_d·(η̇_d − η̇)
    double tau_d = 0.02;                                          // (e) hằng số lọc đạo hàm φ_d, θ_d (s)
    double B_rC = 0.10, B_gxy = 10.0, tilt_max = 0.6;             // (d); tilt_max: chặn ‖[cφ sθ, −sφ]‖
};

struct P07Control : P01Control
{
    double gz_hat = 0.0;                 // γ̂_z (N)
    Vector3 gxy_hat = Vector3::Zero();   // γ̂_xy (N), chỉ dùng x, y
    Vector3 rC_hat = Vector3::Zero();    // r̂_C (m), chỉ dùng x, y
    Vector3 eul = Vector3::Zero();       // φ, θ, ψ thực
    Vector3 eul_d = Vector3::Zero();     // φ_d, θ_d, ψ_d
    double Zc = 0.0;
};

inline double p07_wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

class P07Controller
{
public:
    void reset() { init_ = false; gxy_.setZero(); rC_.setZero(); have_prev_ = false; rate_d_.setZero(); }
    void set_state(double gz, const Vector3 &gxy, const Vector3 &rC) { init_ = true; gz_ = gz; gxy_ = gxy; rC_ = rC; }

    // integrate = false: giữ nguyên ước lượng (chờ trên đất, hạ cánh).
    P07Control compute(const P01State &s, const P01Parameters &p, const P07Gains &g, const P01Reference &r,
                       double dt, bool integrate)
    {
        const double m0 = p.m, gr = p.g;
        if (!init_) { gz_ = -m0 * gr; init_ = true; }   // Bảng I: ước lượng ban đầu theo khối lượng danh định
        P07Control o;
        const Matrix3 &R = s.R;

        // ---- Góc Euler ZYX từ R và đạo hàm (2): η̇₂ = T⁻¹ν₂ ----
        const double phi = std::atan2(R(2, 1), R(2, 2));
        const double th = -std::asin(std::clamp(R(2, 0), -1.0, 1.0));
        const double psi = std::atan2(R(1, 0), R(0, 0));
        const double cph = std::cos(phi), sph = std::sin(phi), cth = std::cos(th), tth = std::tan(th);
        const Vector3 &w = s.omega;
        const double phi_dot = w.x() + sph * tth * w.y() + cph * tth * w.z();
        const double th_dot = cph * w.y() - sph * w.z();
        const double psi_dot = (sph * w.y() + cph * w.z()) / cth;

        // ---- Sai số Slotine–Li: ẽ = x_d − x ----
        const Vector3 et = r.x - s.x, et_dot = r.v - s.v;
        const double sz = et_dot.z() + g.lambda_z * et.z();
        const Vector3 sxy(et_dot.x() + g.lambda_xy * et.x(), et_dot.y() + g.lambda_xy * et.y(), 0.0);
        const double ar_z = r.a.z() + g.lambda_z * et_dot.z();
        const Vector3 ar_xy(r.a.x() + g.lambda_xy * et_dot.x(), r.a.y() + g.lambda_xy * et_dot.y(), 0.0);

        // ---- Độ cao (24) ----
        const double cc = std::max(cph * cth, 0.5);
        const double Zc = (gz_ + (g.ff ? m0 * ar_z : 0.0) + g.kv_z * sz) / cc;

        // ---- Vị trí ngang (28): hướng lực đẩy ngang mong muốn [cφ_d sθ_d, −sφ_d] ----
        const Vector3 Fxy = gxy_ + (g.ff ? Vector3(m0 * ar_xy) : Vector3::Zero()) + g.kv_xy * sxy;   // N, quán tính
        const double cps = std::cos(psi), sps = std::sin(psi);
        double u1 = (cps * Fxy.x() + sps * Fxy.y()) / Zc;    // R_z(ψ)ᵀ·F / Z_c
        double u2 = (-sps * Fxy.x() + cps * Fxy.y()) / Zc;
        const double nu = std::hypot(u1, u2);
        if (nu > g.tilt_max) { u1 *= g.tilt_max / nu; u2 *= g.tilt_max / nu; }
        const double phi_d = std::asin(-u2);
        const double th_d = std::asin(std::clamp(u1 / std::cos(phi_d), -1.0, 1.0));
        const double psi_d = std::atan2(r.b1.y(), r.b1.x());

        // ---- Đạo hàm góc mong muốn (chỉ dùng khi d_err) ----
        if (g.d_err && dt > 0.0)
        {
            if (have_prev_)
            {
                const double a = std::min(dt / g.tau_d, 1.0);
                rate_d_.x() += a * ((phi_d - prev_d_.x()) / dt - rate_d_.x());
                rate_d_.y() += a * ((th_d - prev_d_.y()) / dt - rate_d_.y());
            }
            prev_d_ = Vector3(phi_d, th_d, psi_d);
            have_prev_ = true;
        }
        const double nb = r.b1.x() * r.b1.x() + r.b1.y() * r.b1.y();
        rate_d_.z() = nb > 1e-9 ? (r.b1.x() * r.b1_dot.y() - r.b1.y() * r.b1_dot.x()) / nb : 0.0;
        const Vector3 rd = g.d_err ? rate_d_ : Vector3::Zero();

        // ---- Tư thế: PD + bù CoM (Mục III-C) ----
        const double e_phi = phi_d - phi, e_th = th_d - th, e_psi = p07_wrap(psi_d - psi);
        const double Kc = g.kp.x() * e_phi + g.kd.x() * (rd.x() - phi_dot) + rC_.y() * Zc;
        const double Mc = g.kp.y() * e_th + g.kd.y() * (rd.y() - th_dot) - rC_.x() * Zc;
        const double Nc = g.kp.z() * e_psi + g.kd.z() * (rd.z() - psi_dot);

        // ---- Đầu ra theo giao diện chung ----
        o.f = -Zc;
        o.M = Vector3(Kc, Mc, Nc);
        o.ex = -et;
        o.ev = -et_dot;
        o.eR = Vector3(-e_phi, -e_th, -e_psi);   // sai số góc (rad), dấu như P01 (thực − mong muốn)
        o.eOmega = Vector3(phi_dot, th_dot, psi_dot);
        o.Rd = (Eigen::AngleAxisd(psi_d, Vector3::UnitZ()) * Eigen::AngleAxisd(th_d, Vector3::UnitY()) *
                Eigen::AngleAxisd(phi_d, Vector3::UnitX())).toRotationMatrix();
        o.Psi = 0.5 * (Matrix3::Identity() - o.Rd.transpose() * R).trace();
        o.A = Vector3(Fxy.x(), Fxy.y(), Zc * cc);
        o.Zc = Zc;
        o.eul = Vector3(phi, th, psi);
        o.eul_d = Vector3(phi_d, th_d, psi_d);

        // ---- Luật thích nghi (24), (28), Mục III-C; Euler hiển, bước như P06 ----
        if (integrate && dt > 0.0)
        {
            const double h = std::min(dt, 0.05);
            gz_ += h * g.gamma_z * sz;
            gxy_ += h * g.gamma_xy * sxy;
            rC_.x() += h * g.k_rC * (th_d - th);
            rC_.y() += h * g.k_rC * (phi - phi_d);
            gz_ = std::clamp(gz_, -3.0 * m0 * gr, -0.3 * m0 * gr);
            if (gxy_.norm() > g.B_gxy) gxy_ *= g.B_gxy / gxy_.norm();
            rC_.x() = std::clamp(rC_.x(), -g.B_rC, g.B_rC);
            rC_.y() = std::clamp(rC_.y(), -g.B_rC, g.B_rC);
        }
        o.gz_hat = gz_;
        o.gxy_hat = gxy_;
        o.rC_hat = rC_;
        if (!std::isfinite(o.f) || !o.M.allFinite()) throw std::runtime_error("P07 control contains non-finite values");
        return o;
    }

private:
    bool init_ = false;
    double gz_ = 0.0;
    Vector3 gxy_ = Vector3::Zero(), rC_ = Vector3::Zero();
    bool have_prev_ = false;
    Vector3 prev_d_ = Vector3::Zero(), rate_d_ = Vector3::Zero();
};
} // namespace uav_research

// ===================================================================================================================
// P07 TRÊN KHUNG HÌNH HỌC (controller:=p07, 02/12/2026) — bản dùng để so sánh.
// Lý do: bản Euler + PD ở trên (controller:=p07e) phân kỳ trên X650 ở cả hai cách viết PD (xem (e)): vòng tư thế X650
// (ω_n ≈ 5,6 rad/s, trễ ~60 ms) không nhanh hơn hẳn vòng vị trí như giả thiết của bài; thêm đạo hàm góc mong muốn bằng
// sai phân thì thành phản hồi gia tốc đo có trễ → dao động 2,5 Hz. Bài (Mục III-C) chỉ nêu PD là VÍ DỤ của bộ tư thế
// ("có thể dùng nhiều luật"), nên ở đây giữ phần riêng của P07 và dùng luật tư thế hình học P06 (có Ω_c, Ω̇_c giải tích):
//  - Vòng vị trí: dùng chung P06 (θ̄_x, W_x = I). Tương đương bộ rút gọn (24), (28) có feedforward:
//    −θ̄_x ↔ γ̂ + m₀g·e3, c1 ↔ λ, γ_x ↔ 1/k_γ (khác: Slotine–Li có thêm m₀λė̃, P06 không có).
//  - Vòng tư thế: P06 liên kết, THAY −θ̄_R bằng bù khối tâm theo lực đẩy (Mục III-C, (17)): M −= f·[r̂_C,y, −r̂_C,x, 0]
//    (K_c = … + r̂_C,y Z_c, M_c = … − r̂_C,x Z_c với Z_c = −f). Không thích nghi mômen yaw (bài: yaw không bị CoM ảnh hưởng).
//  - Luật cập nhật CoM: ṙ_C,x = k_rC(θ_d − θ) ≈ −k_rC·e_R,y, ṙ_C,y = k_rC(φ − φ_d) ≈ k_rC·e_R,x (e_R ≈ góc thực − mong muốn).
//  - Lưu r̂_C trong ô θ̄_R của lớp chung: k_rC = gamma_R, chặn ‖r̂_C‖ ≤ B_theta_R (m). Cột CSV thR_x, thR_y = r̂_C,x, r̂_C,y (m).
// ===================================================================================================================
#include "uav_research/nen_tang/p06_controller.hpp"
namespace uav_research
{
class P07GeoController : public AdaptiveGeometricController
{
public:
    std::string name() const override { return "p07"; }

protected:
    void attitude_law(const AdaptiveAttitudeInput &in, AdaptiveControl &o) const override
    {
        const Matrix3 &R = in.s.R;
        const Vector3 &W = in.s.omega;
        const Vector3 kR = in.p.attitude_scale, kW = in.p.rate_scale;
        const Matrix3 &J = in.p.J;
        const Vector3 RtRcWc = R.transpose() * in.Rc * in.Wc;
        const Vector3 &rC = in.th_R;                                   // r̂_C (m)
        const Vector3 bu_com(rC.y() * o.f, -rC.x() * o.f, 0.0);       // mômen trọng lực ước lượng quanh GC
        o.eOmega = W - RtRcWc;
        o.M = -kR.cwiseProduct(o.eR) - kW.cwiseProduct(o.eOmega) - bu_com +
              hat3(RtRcWc) * J * RtRcWc + J * R.transpose() * in.Rc * in.Wc_dot;
        o.theta_R_dot = in.adapting ? Vector3(in.g.gamma_R * Vector3(-o.eR.y(), o.eR.x(), 0.0)) : Vector3::Zero();
    }
};
} // namespace uav_research
