#include <memory>
#include <vector>
#include <algorithm>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"

using std::placeholders::_1;

class MazeSolver : public rclcpp::Node
{
public:
  MazeSolver()
  : Node("maze_solver_cpp")
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
    subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", qos, std::bind(&MazeSolver::scan_callback, this, _1));

    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    
    linear_speed_ = 0.25;
    turn_speed_ = 0.6;      
    
    stop_distance_ = 1.0;   
    clear_distance_ = 1.3;  
    backup_distance_ = 0.4; 

    state_ = 0; 
    turn_direction_ = 1; 

    RCLCPP_INFO(this->get_logger(), "A robot elindult!");
  }

private:
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    std::vector<float> ranges = msg->ranges;
    int n = ranges.size();

    
    for (size_t i = 0; i < ranges.size(); ++i) {
      if (std::isinf(ranges[i]) || ranges[i] == 0.0f) {
        ranges[i] = 3.5f;
      }
    }

    
    auto get_avg_range = [&](int start_deg, int end_deg) {
      float sum = 0.0;
      int count = 0;
      
      int start_idx = (start_deg * n) / 360;
      int end_idx = (end_deg * n) / 360;

      for (int i = start_idx; i < end_idx; ++i) {
        
        int idx = i % n; 
        if (ranges[idx] < 3.0) { 
             sum += ranges[idx];
             count++;
        }
      }
      return (count > 0) ? (sum / count) : 3.5f;
    };
    
    
    auto get_min_range = [&](int start_deg, int end_deg) {
      float min_val = 3.5f;
      int start_idx = (start_deg * n) / 360;
      int end_idx = (end_deg * n) / 360;
      for (int i = start_idx; i < end_idx; ++i) {
        int idx = i % n;
        if (ranges[idx] < min_val) min_val = ranges[idx];
      }
      return min_val;
    };

   
    float front = get_min_range(340, 360); 
    if (ranges[0] < front) front = ranges[0]; 

    
    float diag_left = get_avg_range(20, 70);
    float diag_right = get_avg_range(290, 340);

    auto cmd = geometry_msgs::msg::Twist();

    
    if (front < backup_distance_) {
        RCLCPP_WARN(this->get_logger(), "Túl közel (%.2f)! TOLATÁS 🔙", front);
        cmd.linear.x = -0.15;
        cmd.angular.z = 0.0;
        state_ = 0; 
    }
    else if (state_ == 0) {
      
      if (front < stop_distance_) {
        
        state_ = 1;
        cmd.linear.x = 0.0;

        
        RCLCPP_INFO(this->get_logger(), "Döntés: BalÁtló=%.2f vs JobbÁtló=%.2f", diag_left, diag_right);
        
        if (diag_left > diag_right) {
            turn_direction_ = 1; 
            RCLCPP_INFO(this->get_logger(), "Fordulás BALRA");
        } else {
            turn_direction_ = -1; 
            RCLCPP_INFO(this->get_logger(), "Fordulás JOBBRA");
        }
      } 
      else {
        
        cmd.linear.x = linear_speed_;
        cmd.angular.z = 0.0;
      }
    }
    else if (state_ == 1) {
      
      cmd.linear.x = 0.0;
      cmd.angular.z = turn_speed_ * turn_direction_;

      
      if (front > clear_distance_) {
        state_ = 0;
        RCLCPP_INFO(this->get_logger(), "Út tiszta");
      }
    }

    publisher_->publish(cmd);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  double linear_speed_, turn_speed_;
  double stop_distance_, clear_distance_, backup_distance_;
  int state_, turn_direction_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MazeSolver>());
  rclcpp::shutdown();
  return 0;
}