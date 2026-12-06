#pragma once
// DANH SÁCH BỘ ĐIỀU KHIỂN: giao diện chung + bộ bọc (adapter) từng bài + hàm tạo theo tên (tao_bo_dieu_khien).
// THÊM MỘT BÀI MỚI: (1) viết lõi trong thich_nghi/<bài>/; (2) thêm include + một nhánh trong tao_bo_dieu_khien
// (và bộ bọc nếu cần). Không sửa node uav_simple, không sửa script.
// Các bài hiện có: nen_tang/ P01, P02, P06; thich_nghi/ P07, P11, D01.
// Mọi bộ nhận CÙNG trạng thái (P01State), CÙNG tham chiếu (P01Reference), CÙNG tham số UAV (P01Parameters)
// và trả về lực f + mômen M (P01Control). Node uav_simple chỉ gọi qua giao diện này,
// nên phân bổ rotor, quỹ đạo, ghi CSV là chung → so sánh công bằng giữa các bài.
// Lõi toán của từng bài giữ nguyên trong tệp riêng (p01_geometric_controller.hpp, p02_controller.hpp);
// tệp này chỉ "bọc" (adapter) chúng lại.

#include "uav_research/nen_tang/p01_geometric_controller.hpp"
#include "uav_research/nen_tang/p02_controller.hpp"
#include "uav_research/nen_tang/p06_controller.hpp"
#include "uav_research/thich_nghi/p11/p11_controller.hpp"
#include "uav_research/thich_nghi/p07/p07_controller.hpp"
#include "uav_research/thich_nghi/d01/d01_observer.hpp"
#include <functional>
#include <cmath>
#include <cstdio>
#include <memory>
#include <ostream>
#include <stdexcept>
#include <string>

namespace uav_research
{
class Controller
{
public:
    virtual ~Controller() = default;

    // Tên ngắn in ra log, ví dụ "p01".
    virtual std::string name() const = 0;

    // Xóa trạng thái bên trong (tích phân, ước lượng thích nghi). Node gọi khi chạm đất.
    virtual void reset() {}

    // Tính f, M. dt: bước thời gian thực (s). integrate: node cho phép cộng dồn trạng thái
    // bên trong ở giai đoạn này (cất cánh, bay, bay về); false lúc chờ trên đất và lúc hạ cánh.
    virtual P01Control compute(const P01State &state, const P01Parameters &p,
                               const P01Reference &r, double dt, bool integrate) = 0;

    // Cột CSV riêng của bộ điều khiển: mỗi cột bắt đầu bằng dấu phẩy, ví dụ ",ei_x,ei_y".
    // Giá trị của lần compute() gần nhất được ghi bằng csv_row() theo đúng thứ tự đó.
    virtual std::string csv_header() const { return ""; }
    virtual void csv_row(std::ostream &) const {}

    // Chuỗi ngắn thêm vào dòng log 1 lần/giây, ví dụ " ei_z=0.123".
    virtual std::string status() const { return ""; }

    // Mô tả hệ số, in một lần lúc khởi động.
    virtual std::string describe() const { return ""; }
};

// ===== P01: Lee, Leok, McClamroch, CDC 2010. Không có trạng thái bên trong. =====
class P01Ctrl : public Controller
{
public:
    std::string name() const override { return "p01"; }

    P01Control compute(const P01State &state, const P01Parameters &p,
                       const P01Reference &r, double, bool) override
    {
        return compute_p01_control_with_reference(state, p, r);
    }
};

// ===== P02: Goodarzi, Lee, Lee, arXiv:1304.6765v1. Hai tích phân e_i (vị trí), e_I (tư thế). =====
class P02Ctrl : public Controller
{
public:
    P02Ctrl(const P02Gains &g, bool use_integral) : g_(g), use_integral_(use_integral) {}

    std::string name() const override { return "p02"; }
    void reset() override { ctrl_.reset(); }

    P01Control compute(const P01State &state, const P01Parameters &p,
                       const P01Reference &r, double dt, bool integrate) override
    {
        last_ = ctrl_.compute(state, p, g_, r, dt, use_integral_ && integrate);
        return last_;   // cắt về P01Control (f, M và các sai số chung)
    }

    std::string csv_header() const override { return ",ei_x,ei_y,ei_z,eI_x,eI_y,eI_z"; }
    void csv_row(std::ostream &o) const override
    {
        for (int i = 0; i < 3; ++i) o << ',' << last_.ei[i];
        for (int i = 0; i < 3; ++i) o << ',' << last_.eI[i];
    }
    std::string status() const override { return " ei_z=" + std::to_string(last_.ei.z()); }
    std::string describe() const override
    {
        return "ki=" + std::to_string(g_.ki) + " c1=" + std::to_string(g_.c1) + " sigma=" + std::to_string(g_.sigma) +
               " kI=(" + std::to_string(g_.kI.x()) + "," + std::to_string(g_.kI.z()) + ") c2=" + std::to_string(g_.c2) +
               " integral=" + std::to_string(use_integral_);
    }

private:
    P02Gains g_;
    bool use_integral_ = true;
    P02Controller ctrl_;
    P02Control last_;
};
// ===== P06 (nen_tang/p06_controller.hpp) và P11 (thich_nghi/p11/p11_controller.hpp): thích nghi hình học =====
// θ̄_x, θ̄_R chỉ cập nhật khi node cho phép (integrate), đứng yên ở giai đoạn khác; xóa khi chạm đất.
class AdaptiveCtrl : public Controller
{
public:
    AdaptiveCtrl(std::unique_ptr<AdaptiveGeometricController> ctrl, const AdaptiveGains &g) : g_(g), ctrl_(std::move(ctrl)) {}

    std::string name() const override { return ctrl_->name(); }
    void reset() override { ctrl_->reset(); }

    P01Control compute(const P01State &state, const P01Parameters &p,
                       const P01Reference &r, double dt, bool integrate) override
    {
        last_ = ctrl_->compute(state, p, g_, r, dt, integrate);
        return last_;
    }

    std::string csv_header() const override
    {
        return ",thx_x,thx_y,thx_z,thR_x,thR_y,thR_z,eR_x,eR_y,eR_z,eb_x,eb_y,eb_z,ey,ewy";
    }
    void csv_row(std::ostream &o) const override
    {
        for (int i = 0; i < 3; ++i) o << ',' << last_.theta_x[i];
        for (int i = 0; i < 3; ++i) o << ',' << last_.theta_R[i];
        for (int i = 0; i < 3; ++i) o << ',' << last_.eR[i];
        for (int i = 0; i < 3; ++i) o << ',' << last_.eb[i];
        o << ',' << last_.ey << ',' << last_.ewy;
    }
    std::string status() const override
    {
        char b[96];
        std::snprintf(b, sizeof b, " thx=(%.2f,%.2f,%.2f)", last_.theta_x.x(), last_.theta_x.y(), last_.theta_x.z());
        return b;
    }
    std::string describe() const override
    {
        char b[200];
        std::snprintf(b, sizeof b, "gamma_x=%.3f gamma_R=%.3f B_theta_x=%.1f B_theta_R=%.3g c1=%.3f c2=%.3f c3=%.3f",
                      g_.gamma_x, g_.gamma_R, g_.B_theta_x, g_.B_theta_R, g_.c1, g_.c2, g_.c3);
        return b;
    }

    // Giá trị c1, c2, c3 mặc định theo điều kiện của bài (P06 (31)–(32) dạng mã tác giả; P11 (71) cho c3).
    static AdaptiveGains default_gains(const P01Parameters &p)
    {
        AdaptiveGains g;
        g.c1 = std::min(std::sqrt(p.kx / p.m), 4.0 * p.kx * p.kv / (p.kv * p.kv + 4.0 * p.m * p.kx));
        const double kR = p.attitude_scale.x(), kW = p.rate_scale.x(), J1 = p.J(0, 0), B2 = 1.0;
        g.c2 = std::min(std::sqrt(kR / J1), 4.0 * kR * kW / ((kW + J1 * B2) * (kW + J1 * B2) + 4.0 * J1 * kR));
        const double ky = p.attitude_scale.z(), kwy = p.rate_scale.z(), J3 = p.J(2, 2);
        g.c3 = std::min(std::sqrt(ky / J3), 4.0 * ky * kwy / (kwy * kwy + 4.0 * J3 * ky));
        g.gamma_x = 2.0;
        g.gamma_R = 0.5;
        g.B_theta_x = 10.0;
        return g;
    }

private:
    AdaptiveGains g_;
    std::unique_ptr<AdaptiveGeometricController> ctrl_;
    AdaptiveControl last_;
};
// ===== P07e (thich_nghi/p07/p07_controller.hpp): Antonelli và cộng sự, bản Euler + PD đúng cấu trúc bài =====
// (phân kỳ trên X650, giữ để ghi lỗ hổng; bản so sánh là "p07" trên khung hình học, dùng AdaptiveCtrl)
class P07Ctrl : public Controller
{
public:
    explicit P07Ctrl(const P07Gains &g) : g_(g) {}

    std::string name() const override { return "p07e"; }
    void reset() override { ctrl_.reset(); }

    P01Control compute(const P01State &state, const P01Parameters &p,
                       const P01Reference &r, double dt, bool integrate) override
    {
        last_ = ctrl_.compute(state, p, g_, r, dt, integrate);
        return last_;
    }

    std::string csv_header() const override
    {
        return ",gz_hat,gxy_x,gxy_y,rC_x,rC_y,phi,theta,psi,phi_d,theta_d,psi_d";
    }
    void csv_row(std::ostream &o) const override
    {
        o << ',' << last_.gz_hat << ',' << last_.gxy_hat.x() << ',' << last_.gxy_hat.y() << ',' << last_.rC_hat.x()
          << ',' << last_.rC_hat.y();
        for (int i = 0; i < 3; ++i) o << ',' << last_.eul[i];
        for (int i = 0; i < 3; ++i) o << ',' << last_.eul_d[i];
    }
    std::string status() const override
    {
        char b[112];
        std::snprintf(b, sizeof b, " gz=%.2f gxy=(%.2f,%.2f) rC=(%.4f,%.4f)", last_.gz_hat, last_.gxy_hat.x(),
                      last_.gxy_hat.y(), last_.rC_hat.x(), last_.rC_hat.y());
        return b;
    }
    std::string describe() const override
    {
        char b[220];
        std::snprintf(b, sizeof b, "lambda=(%.3f,%.3f) kv=(%.3f,%.3f) gamma=(%.3f,%.3f) k_rC=%.5f ff=%d d_err=%d B_rC=%.3f tilt_max=%.2f",
                      g_.lambda_xy, g_.lambda_z, g_.kv_xy, g_.kv_z, g_.gamma_xy, g_.gamma_z, g_.k_rC, (int)g_.ff, (int)g_.d_err,
                      g_.B_rC, g_.tilt_max);
        return b;
    }

private:
    P07Gains g_;
    P07Controller ctrl_;
    P07Control last_;
};
// ===== D01 (thich_nghi/d01/d01_observer.hpp): bộ quan sát nhiễu NDO (4) = ESO rút gọn (23), kênh lực =====
// Vòng vị trí và tư thế dùng lại P11 (tư thế tách yaw) với γ_x = 0: θ̄_x không tự cập nhật mà được GÁN = Δ̂_x
// của bộ quan sát mỗi bước (θ̄̇_x = 0 trong A_dot, A_ddot: coi Δ̂_x như hằng khi tính Ω_c). Kênh mômen: θ̄_R của P11,
// mặc định TẮT (gamma_R = 0) để thí nghiệm D chỉ so cơ chế lực. Không sửa P06/P11/P07.
// Cột CSV giống AdaptiveCtrl (thx_* = Δ̂_x, N) + dob_on (đã qua cổng cất cánh).
class D01Ctrl : public Controller
{
public:
    // ap = false: chế độ CHẨN ĐOÁN — bộ quan sát vẫn chạy và ghi CSV nhưng KHÔNG trừ Δ̂ khỏi lực (θ̄_x = 0),
    // tức bay như P11 không thích nghi lực; dùng để xem phần dư khi vòng kín không chịu ảnh hưởng của Δ̂.
    D01Ctrl(const D01Gains &k, const AdaptiveGains &g, bool ap) : k_(k), g_(g), ap_(ap) {}

    std::string name() const override { return "d01"; }
    void reset() override { obs_.reset(); lo_.reset(); }

    P01Control compute(const P01State &state, const P01Parameters &p,
                       const P01Reference &r, double dt, bool integrate) override
    {
        const double h = std::min(dt, 0.05);   // cùng giới hạn bước như P06 khi vòng lặp chạy trễ
        const Vector3 D = obs_.update(state.x, state.v, p.m, p.g, h, integrate, k_);
        dhat_ = D;
        lo_.set_theta(ap_ ? D : Vector3::Zero(), lo_.theta_R());
        last_ = lo_.compute(state, p, g_, r, dt, integrate);
        obs_.ghi_luc(last_.f, state.R * Vector3::UnitZ());   // lực vừa phát → dùng ở bước sau
        return last_;
    }

    std::string csv_header() const override
    {
        return ",thx_x,thx_y,thx_z,thR_x,thR_y,thR_z,eR_x,eR_y,eR_z,eb_x,eb_y,eb_z,ey,ewy,dob_on,"
               "dhat_x,dhat_y,dhat_z,ado_x,ado_y,ado_z,amh_x,amh_y,amh_z";
    }
    void csv_row(std::ostream &o) const override
    {
        for (int i = 0; i < 3; ++i) o << ',' << last_.theta_x[i];
        for (int i = 0; i < 3; ++i) o << ',' << last_.theta_R[i];
        for (int i = 0; i < 3; ++i) o << ',' << last_.eR[i];
        for (int i = 0; i < 3; ++i) o << ',' << last_.eb[i];
        o << ',' << last_.ey << ',' << last_.ewy << ',' << (obs_.bat() ? 1 : 0);
        for (int i = 0; i < 3; ++i) o << ',' << dhat_[i];
        for (int i = 0; i < 3; ++i) o << ',' << obs_.a_do()[i];
        for (int i = 0; i < 3; ++i) o << ',' << obs_.a_mh()[i];
    }
    std::string status() const override
    {
        char b[112];
        std::snprintf(b, sizeof b, " Dhat=(%.2f,%.2f,%.2f) on=%d ap=%d", dhat_.x(), dhat_.y(), dhat_.z(),
                      (int)obs_.bat(), (int)ap_);
        return b;
    }
    std::string describe() const override
    {
        char b[220];
        std::snprintf(b, sizeof b, "l_xy=%.3f l_z=%.3f B_d=%.1f h_on=%.3f gamma_R=%.3f k_eW=%.2f B_theta_R=%.3g c2=%.3f c3=%.3f",
                      k_.l_xy, k_.l_z, k_.B_d, k_.h_on, g_.gamma_R, g_.k_eW, g_.B_theta_R, g_.c2, g_.c3);
        return b;
    }

private:
    D01Gains k_;
    AdaptiveGains g_;
    bool ap_ = true;
    Vector3 dhat_ = Vector3::Zero();
    D01Observer obs_;
    P11Controller lo_;
    AdaptiveControl last_;
};
// ===== Hàm tạo bộ điều khiển theo tên =====
// Đọc tham số riêng của bộ đã chọn qua hai hàm của node (khai báo tham số ROS khi gọi):
// so(tên, mặc định) cho số thực, dung(tên, mặc định) cho đúng/sai.
struct DocThamSo
{
    std::function<double(const std::string &, double)> so;
    std::function<bool(const std::string &, bool)> dung;
};

inline std::unique_ptr<Controller> tao_bo_dieu_khien(const std::string &ten, const P01Parameters &p,
                                                     double gain_mass, const DocThamSo &doc)
{
    if (ten == "p01")
        return std::make_unique<P01Ctrl>();
    if (ten == "p02")
    {
        // Hệ số P02 (mặc định xem P02Gains). ki mặc định = 1.0 * gain_mass_kg.
        P02Gains g;
        g.ki = doc.so("ki", 1.0 * gain_mass);
        g.c1 = doc.so("c1", g.c1);
        g.sigma = doc.so("sigma", g.sigma);
        g.c2 = doc.so("c2", g.c2);
        const double kI_xy = doc.so("kI_xy", g.kI.x());
        const double kI_z = doc.so("kI_z", g.kI.z());
        g.kI = Vector3(kI_xy, kI_xy, kI_z);
        // use_integral:=false → tắt cộng dồn tích phân (còn lại khác P01 ở dạng mômen (26)).
        return std::make_unique<P02Ctrl>(g, doc.dung("use_integral", true));
    }
    if (ten == "p06" || ten == "p11")
    {
        // Hệ số thích nghi. c1, c2, c3 mặc định tính từ điều kiện của bài với hệ số hiện tại (xem default_gains).
        AdaptiveGains g = AdaptiveCtrl::default_gains(p);
        g.gamma_x = doc.so("gamma_x", g.gamma_x);
        g.gamma_R = doc.so("gamma_R", g.gamma_R);
        g.B_theta_x = doc.so("B_theta_x", g.B_theta_x);
        g.B_theta_R = doc.so("B_theta_R", g.B_theta_R);   // chống windup θ̄_R; mặc định tắt
        g.c1 = doc.so("c1", g.c1);
        g.c2 = doc.so("c2", g.c2);
        g.c3 = doc.so("c3", g.c3);
        g.k_eW = doc.so("k_eW", g.k_eW);   // trọng số e_Ω trong luật θ̄_R (thí nghiệm C); 1 = đúng bài
        std::unique_ptr<AdaptiveGeometricController> lo;
        if (ten == "p11") lo = std::make_unique<P11Controller>();
        else lo = std::make_unique<AdaptiveGeometricController>();
        return std::make_unique<AdaptiveCtrl>(std::move(lo), g);
    }
    if (ten == "p07e")
    {
        // Phần tuyến tính GHÉP BẰNG P01 để so sánh công bằng: k_v·s = k_v·ė̃ + k_v·λ·ẽ ⇒ k_v = kv, λ = kx/kv.
        // PD tư thế dùng hệ số tư thế của P01: k_p = kR (attitude_scale), k_d = kW (rate_scale).
        // gamma_x = 1/k_γ cho cả độ cao và ngang (cùng thang với γ_x của P11 và k_i của P02 trong quy tắc chỉnh hệ số).
        // k_rC mặc định: tốc độ thích nghi mômen tương đương P11, k_rC·m·g = γ_R·c2 (γ_R = 0,5).
        P07Gains g;
        g.kv_z = g.kv_xy = p.kv;
        g.lambda_z = g.lambda_xy = p.kx / p.kv;
        g.kp = p.attitude_scale;
        g.kd = p.rate_scale;
        g.gamma_z = g.gamma_xy = doc.so("gamma_x", 2.0);
        const double c2 = AdaptiveCtrl::default_gains(p).c2;
        g.k_rC = doc.so("k_rC", 0.5 * c2 / (p.m * p.g));
        g.ff = doc.dung("p07_ff", true);
        // p07_d_err: D theo sai số (xem (e) trong p07_controller.hpp). false = bản 01/12 đã phân kỳ trên X650.
        g.d_err = doc.dung("p07_d_err", true);
        g.B_rC = doc.so("B_rC", g.B_rC);
        g.tilt_max = doc.so("tilt_max", g.tilt_max);
        return std::make_unique<P07Ctrl>(g);
    }
    if (ten == "p07")
    {
        // P07 trên khung hình học (xem cuối thich_nghi/p07/p07_controller.hpp). Vòng vị trí = P06 (gamma_x, c1);
        // ô θ̄_R chứa r̂_C (m): gamma_R = k_rC, B_theta_R = chặn ‖r̂_C‖ (m).
        // k_rC mặc định: tốc độ bù mômen tương đương P06/P11, k_rC·m·g = γ_R·c2 (γ_R = 0,5).
        AdaptiveGains g = AdaptiveCtrl::default_gains(p);
        g.gamma_x = doc.so("gamma_x", g.gamma_x);
        g.B_theta_x = doc.so("B_theta_x", g.B_theta_x);
        g.c1 = doc.so("c1", g.c1);
        g.gamma_R = doc.so("k_rC", 0.5 * g.c2 / (p.m * p.g));
        g.B_theta_R = doc.so("B_rC", 0.10);
        return std::make_unique<AdaptiveCtrl>(std::make_unique<P07GeoController>(), g);
    }
    if (ten == "d01")
    {
        // D01: NDO (4) độ lợi hằng. l_dob (rad/s) = băng thông bộ quan sát; l_dob_z mặc định = l_dob.
        // Tư thế P11; gamma_R mặc định 0 (tắt θ̄_R). γ_x = 0: θ̄_x do bộ quan sát gán, phép chiếu B_theta_x tắt
        // (chặn ‖Δ̂‖ bằng B_dob trong bộ quan sát).
        D01Gains k;
        k.l_xy = doc.so("l_dob", k.l_xy);
        k.l_z = doc.so("l_dob_z", k.l_xy);
        k.B_d = doc.so("B_dob", k.B_d);
        k.h_on = doc.so("dob_h_on", k.h_on);
        AdaptiveGains g = AdaptiveCtrl::default_gains(p);
        g.gamma_x = 0.0;
        g.B_theta_x = 1e9;
        g.gamma_R = doc.so("gamma_R", 0.0);
        g.B_theta_R = doc.so("B_theta_R", g.B_theta_R);
        g.c2 = doc.so("c2", g.c2);
        g.c3 = doc.so("c3", g.c3);
        g.k_eW = doc.so("k_eW", g.k_eW);
        // dob_ap:=false → chế độ chẩn đoán: chạy bộ quan sát, KHÔNG bù (xem D01Ctrl).
        return std::make_unique<D01Ctrl>(k, g, doc.dung("dob_ap", true));
    }
    throw std::invalid_argument("controller phải là p01, p02, p06, p07, p07e, p11 hoặc d01");
}
} // namespace uav_research
