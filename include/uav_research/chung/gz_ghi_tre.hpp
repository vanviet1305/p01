#pragma once
// GHI DỮ LIỆU ĐO TRỄ CHUỖI ĐIỀU KHIỂN (chỉ mô phỏng). Một tệp CSV, mọi dòng cùng đồng hồ steady_clock của node:
//   loai,ns,sim,v0,v1,v2,v3
//   u    : lệnh rotor node gửi PX4 (0..1)                       — ghi trong vòng điều khiển
//   lenh : lệnh tốc độ rotor PX4 gửi Gazebo (rad/s)            — /<model>/command/motor_speed
//   quay : tốc độ quay thật của khớp rotor trong Gazebo         — /world/<world>/model/<model>/joint_state
//          (MulticopterMotorModel đặt vận tốc khớp = ω / rotorVelocitySlowdownSim → chỉ khác hệ số)
//   odo  : odometry thật (v0..v2 = vị trí ENU)                  — /model/<model>/odometry
// ns  = thời điểm NODE nhận/gửi (steady_clock, ns); sim = tem thời gian mô phỏng trong bản tin (s), nan nếu không có.
// Phân tích bằng tương quan chéo: tools/do_tre.py.
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <mutex>
#include <string>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/transport/Node.hh>

namespace uav_research
{
class GzGhiTre
{
public:
    bool start(const std::string &path, const std::string &world, const std::string &model)
    {
        f_.open(path);
        if (!f_) return false;
        f_ << "loai,ns,sim,v0,v1,v2,v3\n";
        bool ok = node_.Subscribe("/" + model + "/command/motor_speed", &GzGhiTre::on_lenh, this);
        ok = node_.Subscribe("/world/" + world + "/model/" + model + "/joint_state", &GzGhiTre::on_quay, this) && ok;
        ok = node_.Subscribe("/model/" + model + "/odometry", &GzGhiTre::on_odo, this) && ok;
        return ok;
    }

    void ghi_u(const std::array<double, 4> &u)
    {
        ghi("u", NAN, u[0], u[1], u[2], u[3]);
    }

private:
    static double tem(const gz::msgs::Header &h)
    {
        return h.has_stamp() ? h.stamp().sec() + 1e-9 * h.stamp().nsec() : std::numeric_limits<double>::quiet_NaN();
    }

    void ghi(const char *loai, double sim, double a, double b, double c, double d)
    {
        const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        std::lock_guard<std::mutex> k(m_);
        if (!f_) return;
        f_ << loai << ',' << ns << ',' << sim << ',' << a << ',' << b << ',' << c << ',' << d << '\n';
    }

    void on_lenh(const gz::msgs::Actuators &m)
    {
        if (m.velocity_size() < 4) return;
        ghi("lenh", m.has_header() ? tem(m.header()) : NAN, m.velocity(0), m.velocity(1), m.velocity(2), m.velocity(3));
    }

    void on_quay(const gz::msgs::Model &m)
    {
        std::array<double, 4> w{NAN, NAN, NAN, NAN};
        for (const auto &j : m.joint())
            for (int i = 0; i < 4; ++i)
                if (j.name() == "rotor_" + std::to_string(i) + "_joint" && j.has_axis1()) w[i] = j.axis1().velocity();
        ghi("quay", m.has_header() ? tem(m.header()) : NAN, w[0], w[1], w[2], w[3]);
    }

    void on_odo(const gz::msgs::Odometry &m)
    {
        ghi("odo", m.has_header() ? tem(m.header()) : NAN, m.pose().position().x(), m.pose().position().y(),
            m.pose().position().z(), 0.0);
    }

    gz::transport::Node node_;
    std::ofstream f_;
    std::mutex m_;
};
} // namespace uav_research
