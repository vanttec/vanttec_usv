#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <iostream>
#include <map>
#include <vector>
#include <cmath>
#include <eigen3/Eigen/Dense>

#include "rclcpp/rclcpp.hpp"
#include "usv_interfaces/msg/object_list.hpp"
#include "usv_interfaces/msg/object.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "color_vote.h"
#include "static_landmark.h"

using namespace std::chrono_literals;
using namespace std::placeholders;

struct MarkerProps {
  int type;
  double x, y, z, z_trans;
};

class GlobalObstacleRegisterNode : public rclcpp::Node {
public:
    GlobalObstacleRegisterNode() : Node("global_obstacle_register_node") {
        // Parameters
        // Static landmark filter (see static_landmark.h). Defaults are in NoiseModel.
        const static_landmark::NoiseModel d;
        this->declare_parameter("sigma_floor", d.sigma_floor);              // m
        this->declare_parameter("sigma_range_per_m", d.sigma_range_per_m);  // m per m of range
        this->declare_parameter("sigma_bearing", d.sigma_bearing);          // rad
        this->declare_parameter("process_noise", d.process_noise);          // m^2/s
        this->declare_parameter("max_variance", d.max_variance);            // m^2, cap on P
        this->declare_parameter("gate_chi2", d.gate_chi2);                  // 9.21 = 99 % for 2 dof
        // Confirmation: publish an obstacle only after confirm_hits detections within
        // confirm_window s. A tentative one is dropped after tentative_lifetime s.
        // confirm_hits 1 turns the rule off.
        this->declare_parameter("confirm_hits", 2);
        this->declare_parameter("confirm_window", 0.5);        // s
        this->declare_parameter("tentative_lifetime", 1.0);    // s
        this->declare_parameter("max_tracking_distance", 35.0);   // Covers gates up to 100 ft apart
        this->declare_parameter("tracking_lifetime", 30.0);       // Seconds to keep tracking an obstacle without updates
        this->declare_parameter("color_vote_window", 10);         // Last N color readings used for the majority vote
        this->declare_parameter("inference_topics", std::vector<std::string>{
            "/bebblebrox/objects/yolo", "/bebblebrox/objects/shapes"});
        
        noise_.sigma_floor = this->get_parameter("sigma_floor").as_double();
        noise_.sigma_range_per_m = this->get_parameter("sigma_range_per_m").as_double();
        noise_.sigma_bearing = this->get_parameter("sigma_bearing").as_double();
        noise_.process_noise = this->get_parameter("process_noise").as_double();
        noise_.max_variance = this->get_parameter("max_variance").as_double();
        noise_.gate_chi2 = this->get_parameter("gate_chi2").as_double();
        confirm_hits_ = static_cast<std::size_t>(std::max<int64_t>(1, this->get_parameter("confirm_hits").as_int()));
        confirm_window_ = this->get_parameter("confirm_window").as_double();
        tentative_lifetime_ = this->get_parameter("tentative_lifetime").as_double();
        max_tracking_distance_ = this->get_parameter("max_tracking_distance").as_double();
        tracking_lifetime_ = this->get_parameter("tracking_lifetime").as_double();
        color_vote_window_ = static_cast<std::size_t>(this->get_parameter("color_vote_window").as_int());
        
        // Publishers
        object_list_global_pub_ = this->create_publisher<usv_interfaces::msg::ObjectList>("/obj_list_global", 10);
        object_list_local_pub_ = this->create_publisher<usv_interfaces::msg::ObjectList>("/obj_list", 10);
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/marker_array", 10);
        on_watch_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/on_watch", 10);

        // Subscribers
        pose_sub_ = this->create_subscription<geometry_msgs::msg::Pose2D>(
            "/usv/state/pose", 10, 
            std::bind(&GlobalObstacleRegisterNode::pose_callback, this, _1));
        
        // Copy first: as_string_array() returns a reference into a temporary Parameter.
        const auto topics = this->get_parameter("inference_topics").as_string_array();
        for (const auto& topic : topics) {
            inferences_subs_.push_back(this->create_subscription<usv_interfaces::msg::ObjectList>(
                topic, 10,
                std::bind(&GlobalObstacleRegisterNode::inferences_callback, this, _1)));
        }
        
        // Timer for periodic publishing and cleanup
        timer_ = this->create_wall_timer(
            50ms, std::bind(&GlobalObstacleRegisterNode::timer_callback, this));
        
        RCLCPP_INFO(this->get_logger(), "Dynamic Obstacle Tracker Node initialized");
    }

private:
    // ROS2 Components
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<usv_interfaces::msg::ObjectList>::SharedPtr object_list_local_pub_, object_list_global_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_, on_watch_marker_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Pose2D>::SharedPtr pose_sub_;
    std::vector<rclcpp::Subscription<usv_interfaces::msg::ObjectList>::SharedPtr> inferences_subs_;
    
    // Configuration parameters
    static_landmark::NoiseModel noise_;
    std::size_t confirm_hits_;
    double confirm_window_;
    double tentative_lifetime_;
    double max_tracking_distance_;
    double tracking_lifetime_;
    std::size_t color_vote_window_;
    
    // Vehicle state
    geometry_msgs::msg::Pose2D pose_;
    
    // Global storage
    usv_interfaces::msg::ObjectList global_obstacles_;
    usv_interfaces::msg::ObjectList local_obstacles_;
    visualization_msgs::msg::MarkerArray global_markers_;
    visualization_msgs::msg::MarkerArray watch_markers_;
    
    // Obstacle tracking - stores last update time for each obstacle
    std::vector<rclcpp::Time> obstacle_last_seen_;
    std::vector<std::deque<int8_t>> color_history_;
    // Kalman state of each obstacle, and when its covariance was last grown
    std::vector<static_landmark::Landmark> landmarks_;
    std::vector<rclcpp::Time> landmark_stamp_;
    // Confirmation state: only confirmed obstacles are published
    std::vector<bool> confirmed_;
    std::vector<std::deque<double>> hit_times_;
    std::vector<rclcpp::Time> first_seen_;
    int next_obstacle_id_ = 0;
    
    // Color definitions
    int color_list[6][4]{
        {1,0,0,1},  // Red
        {0,1,0,1},  // Green
        {0,0,1,1},  // Blue
        {1,1,0,1},  // Yellow
        {0,0,0,1},  // Black
        {0,0,0,0}   // Transparent
    };
    
    // Marker type definitions
    std::map<std::string, MarkerProps> marker_type = {
        {"round", MarkerProps{2, 0.5, 0.5, 0.5, 0}},
        {"boat", MarkerProps{2, 1.0, 1.0, 1.0, 0}},
        {"marker", MarkerProps{3, 0.5, 0.5, 1, 0.25}},
        {"picture", MarkerProps{1, 0.5, 0.5, 0.5, 0.25}},
    };
    
    void pose_callback(const geometry_msgs::msg::Pose2D::SharedPtr msg) {
        pose_ = *msg;
    }
    
    void inferences_callback(const usv_interfaces::msg::ObjectList::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Received %zu inferences", msg->obj_list.size());

        // Vision pads ObjectList with ignore entries at (0, 0); they are not obstacles.
        std::vector<const usv_interfaces::msg::Object*> dets;
        std::vector<Eigen::Vector2d> zs;
        std::vector<Eigen::Matrix2d> Rs;
        for (const auto& inference : msg->obj_list) {
            if (inference.color < 0 || inference.type == "ignore") continue;
            auto g = local_to_global(inference.x, inference.y);
            dets.push_back(&inference);
            zs.emplace_back(g.first, g.second);
            Rs.push_back(static_landmark::measurement_cov(
                inference.x, inference.y, pose_.theta, noise_));
        }
        if (dets.empty()) return;

        // Grow each covariance for the time since it was last touched.
        const auto now = this->now();
        for (std::size_t i = 0; i < landmarks_.size(); ++i) {
            static_landmark::predict(landmarks_[i], (now - landmark_stamp_[i]).seconds(), noise_);
            landmark_stamp_[i] = now;
        }

        // Filter update; new landmarks are appended in detection order.
        const auto assigned = static_landmark::apply_frame(landmarks_, zs, Rs, noise_.gate_chi2);
        for (std::size_t k = 0; k < dets.size(); ++k) {
            if (assigned[k] >= global_obstacles_.obj_list.size()) {
                add_obstacle(*dets[k], now);
            } else {
                update_obstacle(assigned[k], *dets[k], now);
            }
        }
    }

    // The landmark itself is already at the back of landmarks_ (apply_frame).
    void add_obstacle(const usv_interfaces::msg::Object& inference, const rclcpp::Time& now) {
        const auto& lm = landmarks_[global_obstacles_.obj_list.size()];
        usv_interfaces::msg::Object new_obj;
        new_obj.x = lm.x.x();
        new_obj.y = lm.x.y();
        new_obj.v_x = 0.0;  // buoys are static landmarks
        new_obj.v_y = 0.0;
        new_obj.color = inference.color;
        new_obj.type = inference.type.empty() ? "marker" : inference.type;
        const int id = next_obstacle_id_++;  // shared by uuid and RViz marker
        new_obj.uuid = "obs_" + std::to_string(id);
        new_obj.confidence = inference.confidence;
        new_obj.last_seen = now;

        global_obstacles_.obj_list.push_back(new_obj);
        obstacle_last_seen_.push_back(now);
        color_history_.push_back({});
        vote_color(color_history_.back(), inference.color, color_vote_window_);
        landmark_stamp_.push_back(now);
        first_seen_.push_back(now);
        hit_times_.push_back({});
        confirmed_.push_back(static_landmark::confirm_hit(
            hit_times_.back(), now.seconds(), confirm_hits_, confirm_window_));

        // Create marker for visualization
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "world";
        marker.header.stamp = now;
        marker.id = id;
        marker.type = marker_type[new_obj.type].type;
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.pose.position.x = new_obj.x;
        marker.pose.position.y = new_obj.y;
        marker.pose.position.z = marker_type[new_obj.type].z_trans;

        marker.scale = geometry_msgs::build<geometry_msgs::msg::Vector3>()
            .x(marker_type[new_obj.type].x)
            .y(marker_type[new_obj.type].y)
            .z(marker_type[new_obj.type].z);

        int color_idx = new_obj.color >= 0 && new_obj.color < 6 ? new_obj.color : 0;
        marker.color = std_msgs::build<std_msgs::msg::ColorRGBA>()
            .r(color_list[color_idx][0])
            .g(color_list[color_idx][1])
            .b(color_list[color_idx][2])
            .a(color_list[color_idx][3]);

        global_markers_.markers.push_back(marker);

        if (confirmed_.back()) {
            RCLCPP_INFO(this->get_logger(), "Added new obstacle at (%f, %f)", new_obj.x, new_obj.y);
        }
    }

    // The landmark itself is already updated (apply_frame); copy it to the message.
    void update_obstacle(std::size_t idx, const usv_interfaces::msg::Object& inference,
                         const rclcpp::Time& now) {
        const auto& lm = landmarks_[idx];

        auto& obs = global_obstacles_.obj_list[idx];
        auto& marker = global_markers_.markers[idx];
        obs.x = lm.x.x();
        obs.y = lm.x.y();
        marker.pose.position.x = obs.x;
        marker.pose.position.y = obs.y;

        // Color follows the majority of recent readings, so color changes reach the planner
        obs.color = vote_color(color_history_[idx], inference.color, color_vote_window_);
        obs.confidence = inference.confidence;
        if (obs.color >= 0 && obs.color < 6) {
            marker.color.r = color_list[obs.color][0];
            marker.color.g = color_list[obs.color][1];
            marker.color.b = color_list[obs.color][2];
        }

        obstacle_last_seen_[idx] = now;
        obs.last_seen = now;

        if (!confirmed_[idx] && static_landmark::confirm_hit(
                hit_times_[idx], now.seconds(), confirm_hits_, confirm_window_)) {
            confirmed_[idx] = true;
            RCLCPP_INFO(this->get_logger(), "Confirmed %s at (%f, %f) after %.2f s",
                obs.uuid.c_str(), obs.x, obs.y, (now - first_seen_[idx]).seconds());
        }

        RCLCPP_DEBUG(this->get_logger(), "Updated %s at (%f, %f), sigma %.2f m",
            obs.uuid.c_str(), obs.x, obs.y, std::sqrt(lm.P.trace() / 2.0));
    }

    void timer_callback() {
        // Clean up expired obstacles
        cleanup_old_obstacles();
        
        // Update local obstacles list from global list
        update_local_obstacles();
        
        // Publish everything; tentative obstacles stay internal
        usv_interfaces::msg::ObjectList confirmed_list;
        visualization_msgs::msg::MarkerArray confirmed_markers;
        for (std::size_t i = 0; i < global_obstacles_.obj_list.size(); ++i) {
            if (!confirmed_[i]) continue;
            confirmed_list.obj_list.push_back(global_obstacles_.obj_list[i]);
            confirmed_markers.markers.push_back(global_markers_.markers[i]);
        }
        object_list_global_pub_->publish(confirmed_list);
        object_list_local_pub_->publish(local_obstacles_);
        marker_pub_->publish(confirmed_markers);
        on_watch_marker_pub_->publish(watch_markers_);
    }
    
    void cleanup_old_obstacles() {
        auto current_time = this->now();
        std::vector<std::size_t> to_remove;
        
        // Find obstacles that haven't been seen for a while
        for (std::size_t i = 0; i < obstacle_last_seen_.size(); ++i) {
            double time_since_last_seen = (current_time - obstacle_last_seen_[i]).seconds();
            bool expired_tentative = !confirmed_[i] &&
                (current_time - first_seen_[i]).seconds() > tentative_lifetime_;
            if (time_since_last_seen > tracking_lifetime_ || expired_tentative) {
                to_remove.push_back(i);
            }
        }
        
        // Remove them in reverse order to maintain valid indices
        visualization_msgs::msg::MarkerArray deleted;
        for (auto it = to_remove.rbegin(); it != to_remove.rend(); ++it) {
            std::size_t idx = *it;
            
            // Remove from all containers
            global_obstacles_.obj_list.erase(global_obstacles_.obj_list.begin() + idx);
            obstacle_last_seen_.erase(obstacle_last_seen_.begin() + idx);
            color_history_.erase(color_history_.begin() + idx);
            landmarks_.erase(landmarks_.begin() + idx);
            landmark_stamp_.erase(landmark_stamp_.begin() + idx);
            first_seen_.erase(first_seen_.begin() + idx);
            hit_times_.erase(hit_times_.begin() + idx);
            const bool was_shown = confirmed_[idx];
            confirmed_.erase(confirmed_.begin() + idx);
            
            // Send the DELETE to RViz, then drop the marker. Ids are not renumbered,
            // so each marker keeps the number of its uuid.
            if (idx < global_markers_.markers.size()) {
                auto marker = global_markers_.markers[idx];
                marker.action = visualization_msgs::msg::Marker::DELETE;
                if (was_shown) deleted.markers.push_back(marker);
                global_markers_.markers.erase(global_markers_.markers.begin() + idx);
            }
        }
        if (!deleted.markers.empty()) marker_pub_->publish(deleted);
    }
    
    void update_local_obstacles() {
        // Clear current local obstacles
        local_obstacles_.obj_list.clear();
        watch_markers_.markers.clear();
        
        for (std::size_t i = 0; i < global_obstacles_.obj_list.size(); ++i) {
            if (!confirmed_[i]) continue;
            const auto& global_obj = global_obstacles_.obj_list[i];
            
            // Convert to vehicle-relative coordinates
            auto local_pos = global_to_local(global_obj.x, global_obj.y);
            double local_x = local_pos.first;
            double local_y = local_pos.second;
            
            // Calculate distance to obstacle
            double distance = std::hypot(local_x, local_y);
            
            // Check if in tracking range and field of view
            bool in_range = distance < max_tracking_distance_;
            bool in_fov = local_x > 0 && std::fabs(std::atan2(local_y, local_x)) < 1.0; // ~60 degree FOV
            
            // Create watch marker
            visualization_msgs::msg::Marker watch_marker;
            watch_marker.header.frame_id = "world";
            watch_marker.header.stamp = this->now();
            watch_marker.id = i;
            watch_marker.type = marker_type[global_obj.type].type;
            
            watch_marker.pose.position.x = global_obj.x;
            watch_marker.pose.position.y = global_obj.y;
            watch_marker.pose.position.z = marker_type[global_obj.type].z_trans;
            
            watch_marker.scale = geometry_msgs::build<geometry_msgs::msg::Vector3>()
                .x(marker_type[global_obj.type].x * 2.0)
                .y(marker_type[global_obj.type].y * 2.0)
                .z(marker_type[global_obj.type].z * 2.0);
            
            if (in_range && in_fov) {
                // Add to local list if in range and field of view
                usv_interfaces::msg::Object local_obj;
                local_obj.x = local_x;
                local_obj.y = local_y;
                local_obj.v_x = global_obj.v_x; // Keep same velocity for now
                local_obj.v_y = global_obj.v_y;
                local_obj.color = global_obj.color;
                local_obj.type = global_obj.type;
                local_obj.uuid = global_obj.uuid;
                local_obj.confidence = global_obj.confidence;
                local_obj.last_seen = global_obj.last_seen;
                
                local_obstacles_.obj_list.push_back(local_obj);
                
                // Highlight in watch markers
                int color_idx = global_obj.color >= 0 && global_obj.color < 6 ? global_obj.color : 0;
                watch_marker.color = std_msgs::build<std_msgs::msg::ColorRGBA>()
                    .r(color_list[color_idx][0])
                    .g(color_list[color_idx][1])
                    .b(color_list[color_idx][2])
                    .a(0.5);
                watch_marker.action = visualization_msgs::msg::Marker::ADD;
            } else {
                // Not in view, mark for deletion in watch markers
                watch_marker.action = visualization_msgs::msg::Marker::DELETE;
            }
            
            watch_markers_.markers.push_back(watch_marker);
        }
    }
    
    // Coordinate transformation utilities
    std::pair<double, double> local_to_global(double local_x, double local_y) {
        double global_x = pose_.x + local_x * std::cos(pose_.theta) - local_y * std::sin(pose_.theta);
        double global_y = pose_.y + local_x * std::sin(pose_.theta) + local_y * std::cos(pose_.theta);
        return {global_x, global_y};
    }
    
    std::pair<double, double> global_to_local(double global_x, double global_y) {
        double dx = global_x - pose_.x;
        double dy = global_y - pose_.y;
        double local_x = dx * std::cos(-pose_.theta) - dy * std::sin(-pose_.theta);
        double local_y = dx * std::sin(-pose_.theta) + dy * std::cos(-pose_.theta);
        return {local_x, local_y};
    }
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GlobalObstacleRegisterNode>());
    rclcpp::shutdown();
    return 0;
}