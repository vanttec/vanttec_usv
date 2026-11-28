#include <memory>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "usv_interfaces/msg/heading.hpp"
#include "sbg_driver/msg/sbg_ekf_quat.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

class MagOrientation : public rclcpp::Node {
public:
  MagOrientation() : Node("mag_orientation_node") {
    subscription = this->create_subscription<sbg_driver::msg::SbgEkfQuat>(
      "/sbg/ekf_quat", 10, std::bind(&MagOrientation::sbg_callback, this, std::placeholders::_1));

    publisher = this->create_publisher<usv_interfaces::msg::Heading>("usv/mag_heading", 10);

    RCLCPP_INFO(this->get_logger(), "Nodo de Orientación por Magnetómetro iniciado.");
  }

private:
  void sbg_callback(const sbg_driver::msg::SbgEkfQuat::SharedPtr msg) {

    bool ready = (msg->status.solution_mode >= 2) &&
                 (msg->status.heading_valid) &&
                 (msg->status.mag_ref_used);

    if (!ready) {
     RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
       "DATOS NO CONFIABLES - Modo: %d | Heading: %s | Mag: %s",
        msg->status.solution_mode,
        msg->status.heading_valid ? "OK" : "INVALID",
        msg->status.mag_ref_used ? "USED" : "NOT USED");
    }

    tf2::Quaternion q(
      msg->quaternion.x,
      msg->quaternion.y,
      msg->quaternion.z,
      msg->quaternion.w
    );

    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);


    auto msg_out = usv_interfaces::msg::Heading();
    msg_out.header.stamp = msg->header.stamp;
    msg_out.header.frame_id = "ned";
    msg_out.status = msg->status.solution_mode;
    msg_out.heading_valid = msg->status.heading_valid;
    msg_out.mag_ref_used = msg->status.mag_ref_used;
    msg_out.yaw = yaw;
    publisher->publish(msg_out);

    RCLCPP_INFO(this->get_logger(), "Heading: %.3f rad (%.2f * PI)", yaw, yaw / M_PI);
  }

  rclcpp::Subscription<sbg_driver::msg::SbgEkfQuat>::SharedPtr subscription;
  rclcpp::Publisher<usv_interfaces::msg::Heading>::SharedPtr publisher;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MagOrientation>());
  rclcpp::shutdown();
  return 0;
}
