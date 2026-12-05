// KIỂM OFFLINE P07 với kịch bản Mục IV của bài (không cần ROS/PX4).
// Gọi đúng lõi include/uav_research/thich_nghi/p07/p07_controller.hpp.
// Vật rắn đặt gốc tại khối tâm; bộ điều khiển thấy vị trí/vận tốc của TÂM HÌNH HỌC (GC),
// mômen thực theo (17): K = K_c − r_C,y·Z_c, M = M_c + r_C,x·Z_c (lệch CoM theo z không ảnh hưởng, (13)).
// Kịch bản (Bảng I–III, Mục IV): m 1,5 kg, I 0,025·I₃, r_C ban đầu [5 3 0] cm, ước lượng ban đầu m 1,49 kg,
// gắp vật 0,5 kg tại [0,13 0,11 0] m lúc 40 s, thả lúc 90 s; gió 2 N theo x [30–40], [50–60] s,
// −1 N theo y [30–40], [60–70] s (đọc từ Hình 2f). Bài không cho tọa độ điểm vật → người cài chọn (2; 1) m.
// Build: g++ -O2 -std=c++17 -I include -I /usr/include/eigen3 tools/p07_offline.cpp -o /tmp/p07_offline
// Chạy:  /tmp/p07_offline [adapt=1] > p07_offline.csv
#include "uav_research/thich_nghi/p07/p07_controller.hpp"
#include <cstdio>
#include <cstdlib>

using namespace uav_research;

struct Body { Vector3 p, v, w; Matrix3 R; };

// Quỹ đạo bậc năm giữa hai điểm (vị trí, vận tốc, gia tốc).
static void quintic(const Vector3 &a, const Vector3 &b, double t0, double T, double t, Vector3 &x, Vector3 &v, Vector3 &acc)
{
    double s = std::clamp((t - t0) / T, 0.0, 1.0);
    double q = 10 * s * s * s - 15 * s * s * s * s + 6 * s * s * s * s * s;
    double qd = (30 * s * s - 60 * s * s * s + 30 * s * s * s * s) / T;
    double qdd = (60 * s - 180 * s * s + 120 * s * s * s) / (T * T);
    if (t < t0 || t > t0 + T) { qd = 0; qdd = 0; }
    x = a + q * (b - a); v = qd * (b - a); acc = qdd * (b - a);
}

int main(int argc, char **argv)
{
    const bool adapt = argc < 2 || std::atoi(argv[1]) != 0;
    const double g0 = 9.81, dt = 0.001, Iq = 0.025;
    double m = 1.5;
    Vector3 rC(0.05, 0.03, 0.0);
    const Vector3 A(0, 0, -1), B(2, 1, -1);

    P01Parameters par; par.m = 1.49; par.g = g0;
    P07Gains gn;   // Bảng II, ff = false (đúng nguyên văn (24), (28))
    if (!adapt) { gn.gamma_z = 0; gn.gamma_xy = 0; gn.k_rC = 0; }
    P07Controller c;

    Body b{A + rC, Vector3::Zero(), Vector3::Zero(), Matrix3::Identity()};
    std::printf("t,ex,ey,ez,en,gz,gx,gy,rcx,rcy,rcx_true,rcy_true,phi,theta,phid,thetad\n");
    for (int k = 0; k <= 100000; ++k)
    {
        const double t = k * dt;
        // gắp / thả vật: giữ GC liên tục, đổi m và r_C
        auto change = [&](double mn, const Vector3 &rn) {
            const Vector3 gc = b.p - b.R * rC, vgc = b.v - b.R * b.w.cross(rC);
            m = mn; rC = rn; b.p = gc + b.R * rC; b.v = vgc + b.R * b.w.cross(rC);
        };
        if (k == 40000) change(2.0, (1.5 * Vector3(0.05, 0.03, 0) + 0.5 * Vector3(0.13, 0.11, 0)) / 2.0);
        if (k == 90000) change(1.5, Vector3(0.05, 0.03, 0));

        P01Reference r{};
        r.j.setZero(); r.snap.setZero(); r.b1 = Vector3::UnitX(); r.b1_dot.setZero(); r.b1_ddot.setZero();
        if (t < 80) quintic(A, B, 10, 10, t, r.x, r.v, r.a); else quintic(B, A, 80, 10, t, r.x, r.v, r.a);

        P01State s;
        s.R = b.R; s.omega = b.w;
        s.x = b.p - b.R * rC; s.v = b.v - b.R * b.w.cross(rC);
        P07Control u = c.compute(s, par, gn, r, dt, true);

        Vector3 wind(((t >= 30 && t < 40) || (t >= 50 && t < 60)) ? 2.0 : 0.0,
                     ((t >= 30 && t < 40) || (t >= 60 && t < 70)) ? -1.0 : 0.0, 0.0);
        const Vector3 tau(u.M.x() - rC.y() * u.Zc, u.M.y() + rC.x() * u.Zc, u.M.z());   // (17)

        if (k % 50 == 0)
        {
            const Vector3 e = s.x - r.x;
            std::printf("%.3f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.5f,%.5f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f\n", t, e.x(), e.y(),
                        e.z(), e.norm(), u.gz_hat, u.gxy_hat.x(), u.gxy_hat.y(), u.rC_hat.x(), u.rC_hat.y(), rC.x(), rC.y(),
                        u.eul.x(), u.eul.y(), u.eul_d.x(), u.eul_d.y());
        }
        // RK4 vật rắn (lực, mômen giữ nguyên trong bước)
        auto deriv = [&](const Body &q, Body &d) {
            d.p = q.v;
            d.v = Vector3(0, 0, g0) + (q.R * Vector3(0, 0, u.Zc) + wind) / m;
            d.w = (tau - q.w.cross(Iq * q.w)) / Iq;
            d.R = q.R * hat3(q.w);
        };
        auto add = [](const Body &q, const Body &d, double h) {
            return Body{q.p + h * d.p, q.v + h * d.v, q.w + h * d.w, q.R + h * d.R};
        };
        Body k1, k2, k3, k4;
        deriv(b, k1); deriv(add(b, k1, dt / 2), k2); deriv(add(b, k2, dt / 2), k3); deriv(add(b, k3, dt), k4);
        b.p += dt / 6 * (k1.p + 2 * k2.p + 2 * k3.p + k4.p);
        b.v += dt / 6 * (k1.v + 2 * k2.v + 2 * k3.v + k4.v);
        b.w += dt / 6 * (k1.w + 2 * k2.w + 2 * k3.w + k4.w);
        b.R += dt / 6 * (k1.R + 2 * k2.R + 2 * k3.R + k4.R);
        Eigen::JacobiSVD<Matrix3> svd(b.R, Eigen::ComputeFullU | Eigen::ComputeFullV);   // chuẩn hóa lại R
        b.R = svd.matrixU() * svd.matrixV().transpose();
    }
    return 0;
}
