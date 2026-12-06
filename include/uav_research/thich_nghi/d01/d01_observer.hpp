#pragma once
// D01: BỘ QUAN SÁT NHIỄU PHI TUYẾN (NDO) độ lợi hằng = ESO bậc rút gọn — kênh tịnh tiến.
//  Nguồn: D01 (Actuators 2024, khảo sát DOB/ESO/thích nghi cho UAV bốn rotor), Mục 3.1 phương trình (4)
//  và Mục 3.2 phương trình (23); với độ lợi hằng hai luật trùng nhau (bản dịch D01, mục L15).
//  Bản in dùng trục z hướng LÊN (+U/m − g e3); ở đây viết lại theo quy ước P01/PX4: NED, z hướng XUỐNG:
//     m v̇ = m g e3 − f R e3 + Δ_x                    (Δ_x: nhiễu lực, N, hệ quán tính)
//     ż = −L z − L (L v + g e3 − (f/m) R e3),  d̂ = z + L v,  Δ̂_x = m d̂
//  L = diag(l_xy, l_xy, l_z) (rad/s). Sai số: d/dt Δ̃ = −L Δ̃ + Δ̇ → Δ̂ = L/(s+L)·Δ (lọc thông thấp bậc một).
// Rời rạc hóa: dạng tương đương d̂̇ = L (r − d̂), r = v̇ − g e3 + (f/m) b3 (phần dư gia tốc). Trên mỗi bước h
//  (f, b3 giữ mẫu), lấy r_k = (v_k − v_{k−1})/h − g e3 + (f_{k−1}/m) b3_{k−1} = phần dư TRUNG BÌNH đúng trên khoảng h,
//  rồi d̂_k = d̂_{k−1} + (1 − e^{−L h})(r_k − d̂_{k−1}) (lọc thông thấp rời rạc chính xác). Không cần biến phụ z:
//  z = d̂ − L v chỉ là cách viết liên tục để tránh đạo hàm v; ở đây hiệu v_k − v_{k−1} nhân (1 − e^{−Lh})/h ≈ L
//  nên mức khuếch đại nhiễu đo vận tốc như bản liên tục (≈ L). Ổn định với mọi l, h.
//  Kiểm 06/12: dạng z + ZOH lệch xác lập ≈ l h/2 (2 % ở l 4, 8 % ở l 16, h 10 ms) → bỏ.
// Chỗ khác bài (đề xuất của đồ án, 06/12/2026):
//  (a) f, R dùng của BƯỚC TRƯỚC (lực đã phát ra trong khoảng h vừa qua); gọi ghi_luc() sau khi tính điều khiển.
//      f là LỆNH: sai khác lệnh – lực thật (trễ motor, bão hòa) lẫn vào Δ̂ — cơ chế cần quan sát ở tre25.
//  (b) Cổng cất cánh: chỉ ước lượng khi UAV đã lên quá h_on so với độ cao lúc bắt đầu active (tránh tính
//      phản lực mặt đất vào Δ̂). Trước đó Δ̂ = 0. Đã mở thì giữ mở cho tới reset().
//  (c) Chặn ‖Δ̂_x‖ ≤ B_d (N).
//  (d) active = false (trên đất, lúc hạ cánh): giữ nguyên Δ̂ (v vẫn được ghi để bước sau có hiệu vận tốc đúng).

#include "uav_research/nen_tang/p01_geometric_controller.hpp"
#include <cmath>

namespace uav_research
{
struct D01Gains
{
    double l_xy = 4.0;   // băng thông bộ quan sát phương ngang (rad/s)
    double l_z = 4.0;    // băng thông bộ quan sát phương đứng (rad/s)
    double B_d = 10.0;   // chặn ‖Δ̂_x‖ (N), cùng mức B_theta_x của P06/P11
    double h_on = 0.05;  // cổng cất cánh: lên cao quá h_on (m) so với điểm bắt đầu active thì mới ước lượng
};

class D01Observer
{
public:
    void reset()
    {
        d_hat_.setZero();
        v_truoc_.setZero();
        b3_truoc_ = Vector3::UnitZ();
        f_truoc_ = 0.0;
        z_moc_ = 0.0;
        co_luc_ = co_v_ = co_moc_ = bat_ = false;
    }

    // Ghi lực đẩy f (N) và hướng b3 = R e3 vừa phát ra; gọi SAU khi tính điều khiển mỗi bước.
    void ghi_luc(double f, const Vector3 &b3)
    {
        f_truoc_ = f;
        b3_truoc_ = b3;
        co_luc_ = true;
    }

    // Cập nhật một bước. x, v: vị trí, vận tốc (NED). m, g: tham số mô hình. h: bước thời gian (s).
    // Trả về Δ̂_x (N).
    Vector3 update(const Vector3 &x, const Vector3 &v, double m, double g, double h, bool active, const D01Gains &k)
    {
        const bool du = co_v_ && co_luc_ && h > 0.0;   // đủ dữ liệu bước trước
        const Vector3 v_cu = v_truoc_;
        v_truoc_ = v;
        co_v_ = true;
        if (!active) return m * d_hat_;                 // (d) giữ nguyên Δ̂
        // (b) cổng cất cánh; NED: lên cao = z giảm
        if (!co_moc_) { z_moc_ = x.z(); co_moc_ = true; }
        if (!bat_ && (z_moc_ - x.z()) > k.h_on) bat_ = true;
        if (!bat_) { d_hat_.setZero(); return Vector3::Zero(); }
        if (!du) return m * d_hat_;
        // phần dư gia tốc trung bình trên khoảng h vừa qua (f, b3 của bước trước)
        a_do_ = (v - v_cu) / h;                                          // gia tốc đo (sai phân v)
        a_mh_ = g * Vector3::UnitZ() - (f_truoc_ / m) * b3_truoc_;        // gia tốc theo mô hình
        const Vector3 r = a_do_ - a_mh_;
        const Vector3 a(1.0 - std::exp(-k.l_xy * h), 1.0 - std::exp(-k.l_xy * h), 1.0 - std::exp(-k.l_z * h));
        d_hat_ += a.cwiseProduct(r - d_hat_);
        // (c) chặn ‖Δ̂‖ ≤ B_d
        const double n = m * d_hat_.norm();
        if (n > k.B_d) d_hat_ *= k.B_d / n;
        return m * d_hat_;
    }

    bool bat() const { return bat_; }                 // đã qua cổng cất cánh chưa
    const Vector3 &d_hat() const { return d_hat_; }   // ước lượng nhiễu dạng gia tốc (m/s²)
    // Chẩn đoán (06/12): hai thành phần của phần dư ở bước gần nhất, m/s².
    const Vector3 &a_do() const { return a_do_; }     // gia tốc đo = (v_k − v_{k−1})/h
    const Vector3 &a_mh() const { return a_mh_; }     // gia tốc mô hình = g e3 − (f/m) b3

private:
    Vector3 d_hat_ = Vector3::Zero(), v_truoc_ = Vector3::Zero(), a_do_ = Vector3::Zero(), a_mh_ = Vector3::Zero();
    Vector3 b3_truoc_ = Vector3::UnitZ();
    double f_truoc_ = 0.0, z_moc_ = 0.0;
    bool co_luc_ = false, co_v_ = false, co_moc_ = false, bat_ = false;
};
} // namespace uav_research
