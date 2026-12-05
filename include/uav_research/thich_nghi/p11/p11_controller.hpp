#pragma once
// P11: BỘ ĐIỀU KHIỂN HÌNH HỌC THÍCH NGHI VỚI TƯ THẾ TÁCH (decoupled attitude) — tầng thich_nghi.
//  Gamagedara, Bisheban, Kaufman, Lee, "Geometric adaptive controls of a quadrotor UAV with decoupled
//  attitude dynamics" (bản thảo tác giả, ASME). Roll/pitch trên S² (hướng b3), yaw trên S¹ (quay quanh b3),
//  mỗi phần có hệ số thích nghi riêng (c2 cho b3, c3 cho yaw, công thức (71)).
// Chuyển từ mã MATLAB của tác giả: fdcl-gwu/decoupled-yaw-controller-comparison, commit 1d067d5, FDCL/attitude_control.m.
// Vòng vị trí, tư thế mong muốn R_c và chống windup θ̄_R dùng chung với P06 (nen_tang/p06_controller.hpp);
// tệp này chỉ ghi đè luật tư thế. Đối chiếu MATLAB và các chỗ viết khác mã gốc: xem đầu nen_tang/p06_controller.hpp.
// Hệ số: k_b = kR.x, k_w = kW.x (cần kR.x ≈ kR.y), k_y = kR.z, k_wy = kW.z.
// Trạng thái kiểm chứng: trùng MATLAB 0,01 mm (25/11/2026); tách khỏi tệp P06 ngày 28/11/2026, kết quả trùng từng bit với bản cũ.

#include "uav_research/nen_tang/p06_controller.hpp"
#include <string>

namespace uav_research
{
class P11Controller : public AdaptiveGeometricController
{
public:
    std::string name() const override { return "p11"; }

protected:
    void attitude_law(const AdaptiveAttitudeInput &in, AdaptiveControl &o) const override
    {
        // ---- P11: roll/pitch trên S² + yaw trên S¹ (attitude_control.m), W_R = I ----
        const Vector3 e1 = Vector3::UnitX(), e2 = Vector3::UnitY(), e3 = Vector3::UnitZ();
        const Matrix3 &R = in.s.R;
        const Vector3 &W = in.s.omega;
        const Vector3 kR = in.p.attitude_scale, kW = in.p.rate_scale;
        const Matrix3 &J = in.p.J;
        const Matrix3 &Rc = in.Rc;
        const Vector3 &Wc = in.Wc, &Wc_dot = in.Wc_dot, &b3 = in.b3;
        const Vector3 &b3c = in.b3c, &b3c_d = in.b3c_d, &b3c_dd = in.b3c_dd, &b1c = in.b1c;
        const Vector3 &th_R = in.th_R;
        const AdaptiveGains &g = in.g;

        const Vector3 b1 = R * e1, b2 = R * e2;
        const double W3 = b3.dot(Rc * Wc);
        const double W3_dot = b3.dot(Rc * Wc_dot) + (R * hat3(W) * e3).dot(Rc * Wc);
        const Vector3 w = W.x() * b1 + W.y() * b2;
        const Vector3 b3_dot_w = hat3(w) * b3;
        const Vector3 wd = hat3(b3c) * b3c_d;
        const Vector3 wd_dot = hat3(b3c) * b3c_dd;
        const Matrix3 hb3 = hat3(b3);
        o.eb = hat3(b3c) * b3;
        const Vector3 ew = w + hb3 * hb3 * wd;
        const double J1 = J(0, 0), J3 = J(2, 2);
        const Vector3 tau = -kR.x() * o.eb - kW.x() * ew - J1 * b3.dot(wd) * b3_dot_w - J1 * hb3 * hb3 * wd_dot -
                            th_R.x() * b1 - th_R.y() * b2;
        const double tau1 = b1.dot(tau), tau2 = b2.dot(tau);
        o.ey = -b2.dot(b1c);
        o.ewy = W.z() - W3;
        o.M = Vector3(tau1 + J3 * W.z() * W.y(), tau2 - J3 * W.z() * W.x(),
                      -kR.z() * o.ey - kW.z() * o.ewy - th_R.z() + J3 * W3_dot);
        // e_Omega để ghi log và so sánh: dùng dạng như P06
        o.eOmega = W - R.transpose() * Rc * Wc;
        const Vector3 ew_c2eb = g.k_eW * ew + g.c2 * o.eb;   // k_eW: xem AdaptiveGains (1 = đúng bài)
        o.theta_R_dot = in.adapting ? Vector3(g.gamma_R * Vector3(ew_c2eb.dot(b1), ew_c2eb.dot(b2), g.k_eW * o.ewy + g.c3 * o.ey))
                                    : Vector3::Zero();
    }
};
} // namespace uav_research
