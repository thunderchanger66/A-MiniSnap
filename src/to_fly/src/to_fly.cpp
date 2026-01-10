#include "to_fly/to_fly.hpp"

void ToFly::publish_vehicle_command(uint16_t command, float param1, float param2) {
    px4_msgs::msg::VehicleCommand msg{};
    msg.param1 = param1;
    msg.param2 = param2;
    msg.command = command;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    vehicle_command_publisher_->publish(msg);
}

void ToFly::publish_offboard_control_mode() {
    px4_msgs::msg::OffboardControlMode msg{};
    msg.position = true;
	msg.velocity = false;
	msg.acceleration = false;
	msg.attitude = false;
	msg.body_rate = false;
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	offboard_control_mode_publisher_->publish(msg);
}

void ToFly::arm() {
    publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);
	RCLCPP_INFO(this->get_logger(), "Arm command send");
}

void ToFly::disarm() {
    publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0);
    RCLCPP_INFO(this->get_logger(), "Disarm command send");
}

void ToFly::publish_trajectory_setpoint()
{
    if (x_pos_.empty() || y_pos_.empty() || z_pos_.empty()) {
        RCLCPP_WARN(this->get_logger(), "Trajectory empty, skipping publish");
        return;
    }
	px4_msgs::msg::TrajectorySetpoint msg{};
    int idx = std::min(traj_index, (int)x_pos_.size() - 1);
    //!!!!!!忘记了ROS与PX4的坐标表示不一样，Z轴反过来的，一开始飞机不动，是Z轴没加负号
	msg.position = {(float)y_pos_[idx], (float)x_pos_[idx], -(float)z_pos_[idx]};
    //RCLCPP_INFO(this->get_logger(), "Position is %f, %f, %f\n", msg.position[0], msg.position[1], msg.position[2]);
    traj_index++;
	msg.yaw = std::atan2(y_pos_[idx], x_pos_[idx]); // [-PI:PI]

    if (!start && (std::abs(y_pos_[idx]) < 0.1) && (std::abs(x_pos_[idx]) < 0.1)) {
        msg.position = {0.0, 0.0, 0.0};
        msg.yaw = -3.14;
    }
    else if(!start && (std::abs(y_pos_[idx]) < 0.1) && (std::abs(x_pos_[idx]) < 0.1) && (std::abs(z_pos_[idx]) < 0.1)) {
        disarm();
    }

	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	trajectory_setpoint_publisher_->publish(msg);
}

void ToFly::path_callback(const nav_msgs::msg::Path::SharedPtr msg) {
    goal_flag = true;
    traj_index = 0;
    size_t size = msg->poses.size();
    x_pos_.clear();
    y_pos_.clear();
    z_pos_.clear();
    x_pos_.reserve(size);
    y_pos_.reserve(size);
    z_pos_.reserve(size);
    for (size_t i = 0; i < size; i++) {
        x_pos_.push_back(msg->poses.at(i).pose.position.x);
        y_pos_.push_back(msg->poses.at(i).pose.position.y);
        z_pos_.push_back(msg->poses.at(i).pose.position.z);
    }
    RCLCPP_INFO(this->get_logger(), "Received path with %zu poses", size);
}

//启动信号
void ToFly::start_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    if (msg->data) start = true;
    else if (!msg->data) start = false;
}

void ToFly::publish_initial_tra() {
    px4_msgs::msg::TrajectorySetpoint msg{};
    msg.position = {0.0, 0.0, -0.5};
    msg.yaw = -3.14;
    msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
    trajectory_setpoint_publisher_->publish(msg);
}