#pragma once

#include <iostream>
#include <vector>
#include <cmath>

#include <rclcpp/rclcpp.hpp>
#include <chrono>
#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "std_msgs/msg/bool.hpp"

/*待优化
1.命令行坐标输入 //完成，传入整个数组，在每三个解析即可
2.完全arm后再启动 //不用管这个
3.Rviz中显示轨迹
*/
//首先我要将当前位置作为起点，而不是随意给定
class ToFly : public rclcpp::Node {
public:
    ToFly() : Node("tofly") {
        offboard_control_mode_publisher_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
            "/fmu/in/offboard_control_mode", 10);
        trajectory_setpoint_publisher_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
            "/fmu/in/trajectory_setpoint", 10);
        vehicle_command_publisher_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
            "/fmu/in/vehicle_command", 10);

        //接收路径
        path_subription_ = this->create_subscription<nav_msgs::msg::Path>(
            "/computed_path", 10,
            std::bind(&ToFly::path_callback, this, std::placeholders::_1)
        );

        //接收启动信号
        start_subscription = this->create_subscription<std_msgs::msg::Bool>(
            "/START", 10,
            std::bind(&ToFly::start_callback, this, std::placeholders::_1)
        );

        start = false;
        goal_flag = false;
        landed = false;
        offboard_setpoint_counter_ = 0;
        auto timer_callback = [this]() -> void {
            publish_offboard_control_mode();
            if (landed) {
                this->publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
                this->disarm();
            }
            else if (goal_flag) {
                publish_trajectory_setpoint();
            }
            else if (start) {
                if (offboard_setpoint_counter_ == 10) {
                    this->publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
                    this->arm();
                }
                publish_initial_tra();
                if (offboard_setpoint_counter_ < 11) offboard_setpoint_counter_++;
            }
        };
        timer_ = this->create_wall_timer(std::chrono::milliseconds(100), timer_callback);
    }

    void arm();
    void disarm();

private:
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
    rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
    rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_publisher_;

    uint64_t offboard_setpoint_counter_;

    void publish_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0);
    void publish_offboard_control_mode();
    void publish_trajectory_setpoint();

    int traj_index = 0;//确定现在跟踪哪个点

    //真正的离散的路径点
    std::vector<double> x_pos_, y_pos_, z_pos_;

    //接收路径点
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subription_;
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg);
    //路径信号
    bool goal_flag;

    //需要设定启动信号，接收、
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr start_subscription;
    void start_callback(const std_msgs::msg::Bool::SharedPtr msg);
    bool start;//启动信号
    //启动初始升空部分，接收到信号后直接启动
    void publish_initial_tra();

    bool landed;//准备着陆
};