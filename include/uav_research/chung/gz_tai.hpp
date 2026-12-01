#pragma once
// TẢI THẬT TRONG GAZEBO (chỉ dùng trong mô phỏng): tách vật "tai" khỏi thân UAV qua plugin DetachableJoint.
// Plugin khai báo trong px4_x650/models/x650/model.sdf: khi vật tên "tai" xuất hiện trong world, plugin tự gắn
// cứng nó vào base_link tại vị trí tương đối lúc đó. Gửi gz.msgs.Empty lên /<vehicle>/tai/tach → tách, vật rơi tự do.
// Khác ApplyLinkWrench (payload_kg): vật thật có khối lượng quán tính → thêm nhiễu phụ thuộc gia tốc Δm·ẍ.
// Việc TẠO vật (trước cất cánh) và XÓA vật (sau chuyến) do script chay_ma_tran.sh làm, node chỉ gửi lệnh tách.
#include <string>

#include <gz/msgs/empty.pb.h>
#include <gz/transport/Node.hh>

namespace uav_research
{
class GzTai
{
public:
    void start(const std::string &vehicle)
    {
        pub_ = node_.Advertise<gz::msgs::Empty>("/" + vehicle + "/tai/tach");
    }

    // Gửi lệnh tách. Trả về false nếu plugin chưa nhận topic (sai tên mô hình hoặc PX4 chưa chạy).
    bool tach()
    {
        gz::msgs::Empty m;
        return pub_.HasConnections() && pub_.Publish(m);
    }

private:
    gz::transport::Node node_;
    gz::transport::Node::Publisher pub_;
};
} // namespace uav_research
