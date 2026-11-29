#include <memory>
#include <cmath>
#include <stdexcept>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "sbg_driver/msg/sbg_ekf_quat.hpp"
#include "sbg_driver/msg/sbg_ekf_nav.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "usv_interfaces/msg/usv_loc.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/vector3.hpp"


class Localization : public rclcpp::Node {
public:
  Localization() : Node("localization_node") {
    subscription_quat = this->create_subscription<sbg_driver::msg::SbgEkfQuat>(
      "/sbg/ekf_quat", 10, std::bind(&Localization::quat_callback, this, std::placeholders::_1));

    subscription_nav = this->create_subscription<sbg_driver::msg::SbgEkfNav>(
      "/sbg/ekf_nav", 10, std::bind(&Localization::nav_callback, this, std::placeholders::_1));

    subscription_imu = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", 10, std::bind(&Localization::imu_callback, this, std::placeholders::_1));
    

    publisher_loc = this->create_publisher<usv_interfaces::msg::UsvLoc>("usv/loc", 10);
    publisher_pose = this->create_publisher<geometry_msgs::msg::Pose2D>("usv/state/pose", 10);
    publisher_vel = this->create_publisher<geometry_msgs::msg::Vector3>("usv/state/velocity", 10);

    // ---------- Datum (origen del marco NED local) ----------
    // use_fixed_datum = true  -> origen fijo del YAML del sitio; el mapa es el mismo en cada corrida.
    // use_fixed_datum = false -> origen = promedio de los primeros origin_samples fixes válidos.
    const bool use_fixed = this->declare_parameter<bool>("use_fixed_datum", false);
    const double datum_lat = this->declare_parameter<double>("datum_lat", 0.0);
    const double datum_lon = this->declare_parameter<double>("datum_lon", 0.0);
    origin_samples_ = this->declare_parameter<int>("origin_samples", 1);
    if (origin_samples_ < 1) {
      throw std::invalid_argument("origin_samples debe ser >= 1");
    }

    if (use_fixed) {
      if (datum_lat < -90.0 || datum_lat > 90.0 || datum_lon < -180.0 || datum_lon > 180.0) {
        throw std::invalid_argument("datum_lat/datum_lon fuera de rango");
      }
      setOrigin(datum_lat, datum_lon);
      RCLCPP_INFO(this->get_logger(), "Datum FIJO: lat %.9f, lon %.9f", lat0, lon0);
    } else {
      RCLCPP_INFO(this->get_logger(), "Datum AUTO: promediando %d fixes válidos", origin_samples_);
    }

    RCLCPP_INFO(this->get_logger(), "Nodo de Localization iniciado.");
  }

private:
  rclcpp::Subscription<sbg_driver::msg::SbgEkfQuat>::SharedPtr subscription_quat;
  rclcpp::Subscription<sbg_driver::msg::SbgEkfNav>::SharedPtr subscription_nav;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subscription_imu;

  rclcpp::Publisher<usv_interfaces::msg::UsvLoc>::SharedPtr publisher_loc;
  rclcpp::Publisher<geometry_msgs::msg::Pose2D>::SharedPtr publisher_pose;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr publisher_vel;

  bool origin_set = false;
  bool angles_valid = false;
  bool pose_valid = false;
  double lat0 = 0.0;
  double lon0 = 0.0;
  double cos_lat0 = 0.0;
  double roll = 0.0; 
  double pitch = 0.0; 
  double yaw = 0.0;
  double r = 0.0;
  bool imu_received = false;
  bool quat_received = false; // true tras el primer /sbg/ekf_quat; evita publicar el yaw = 0.0 de inicialización

  int origin_samples_ = 1;
  int samples_taken_ = 0;
  double lat_sum_ = 0.0;
  double lon_sum_ = 0.0;

  void setOrigin(double lat, double lon) {
    lat0 = lat;
    lon0 = lon;
    cos_lat0 = std::cos(lat0 * M_PI / 180.0);
    origin_set = true;
  }

  struct NedPosition{
    double x;
    double y;
  };

  NedPosition latLonToNED(double lat, double lon){
    constexpr double R_TIERRA = 6371000.0; // radio medio de la Tierra en metros

    double delta_lat_rad = (lat - lat0) * M_PI / 180.0;
    double delta_lon_rad = (lon - lon0) * M_PI / 180.0;
    NedPosition pos;
    pos.x = delta_lat_rad * R_TIERRA;
    pos.y = delta_lon_rad * cos_lat0 * R_TIERRA;

    return pos;
  }

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg){
    r = msg->angular_velocity.z; // Signo por confirmar en la SBG fisica
    imu_received = true;
  }

  void quat_callback(const sbg_driver::msg::SbgEkfQuat::SharedPtr msg) {

    angles_valid = (msg->status.solution_mode == 4) && (msg->status.heading_valid) && (msg->status.attitude_valid);

    tf2::Quaternion q(
      msg->quaternion.x,
      msg->quaternion.y,
      msg->quaternion.z,
      msg->quaternion.w
    );

    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    quat_received = true;

    if (!angles_valid) {
     RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "DATOS NO CONFIABLES - Modo: %d | Attitude: %s | Heading: %s |Mag: %s",
        msg->status.solution_mode,
        msg->status.attitude_valid ? "VALID" : "INVALID",
        msg->status.heading_valid ? "VALID" : "INVALID",
        msg->status.mag_ref_used ? "USED" : "NOT USED");
    }
  }



  void nav_callback(const sbg_driver::msg::SbgEkfNav::SharedPtr msg){
    if (!origin_set){
        if(msg->status.solution_mode == 4 && msg->status.position_valid){
            lat_sum_ += msg->latitude;
            lon_sum_ += msg->longitude;
            samples_taken_++;
            if (samples_taken_ >= origin_samples_) {
                setOrigin(lat_sum_ / samples_taken_, lon_sum_ / samples_taken_);
                RCLCPP_INFO(this->get_logger(),
                  "Datum AUTO listo (%d muestras): datum_lat: %.9f  datum_lon: %.9f",
                  samples_taken_, lat0, lon0);
            }
        }
        if (!origin_set) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
          "Esperando datum (%d/%d muestras). Sin GNSS no se fija: x, y = 0", 
          samples_taken_, origin_samples_);
        }
    }

    if (!quat_received) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "Esperando primer /sbg/ekf_quat, no se publica pose");
      return;
    }

    pose_valid = (msg->status.solution_mode == 4) && (msg->status.position_valid);

    if (!pose_valid) {
     RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
        "DATOS NO CONFIABLES - Mode: %d | Position: %s",
        msg->status.solution_mode,
        msg->status.position_valid ? "VALID" : "INVALID");
    }

    NedPosition pos{0.0, 0.0};
    if (origin_set) {
      pos = latLonToNED(msg->latitude, msg->longitude);
    }

    usv_interfaces::msg::UsvLoc msg_out;
    msg_out.header.stamp = this->now();
    msg_out.header.frame_id = "ned";
    msg_out.status = msg->status.solution_mode;
    msg_out.latitud = msg->latitude;
    msg_out.longitud = msg->longitude;
    msg_out.position_valid = msg->status.position_valid && origin_set;
    msg_out.x = pos.x;
    msg_out.y = pos.y;


    msg_out.attitude_valid= msg->status.attitude_valid;
    msg_out.heading_valid = msg->status.heading_valid;
    msg_out.roll = roll;
    msg_out.pitch = pitch;
    msg_out.yaw = yaw;

    publisher_loc->publish(msg_out);

    const double v_N = msg->velocity.x;
    const double v_E = msg->velocity.y;
    
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);

    const double u = v_N * c + v_E * s;
    const double v = -v_N * s + v_E * c;

    if(imu_received){
      geometry_msgs::msg::Vector3 vel_msg;
      vel_msg.x = u; // surge: avance hacia la proa en m/s
      vel_msg.y = v; // sway: dezlizamiento a estribor en m/s
      vel_msg.z = r; // yaw rate (rad/s), positivo a estribor (NED)

      publisher_vel->publish(vel_msg);
    }

    geometry_msgs::msg::Pose2D pose_msg;
    pose_msg.x = pos.x;
    pose_msg.y = pos.y;
    pose_msg.theta = yaw;
    publisher_pose->publish(pose_msg);
  }

};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Localization>());
  rclcpp::shutdown();
  return 0;
}