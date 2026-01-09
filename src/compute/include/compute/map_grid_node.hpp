#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "compute/astar.hpp"

class MapGridNode : public rclcpp::Node {
public:
    MapGridNode() : Node("map_grid_node") {
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "/map",
            rclcpp::QoS(1).transient_local().reliable(),
            std::bind(&MapGridNode::mapCallback, this, std::placeholders::_1)
        );

        goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/goal_pose",
            10,
            std::bind(&MapGridNode::goalCallback, this, std::placeholders::_1)
        );
    }

private:
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

    int width_, height_;
    double resolution_;
    double origin_x_, origin_y_;

    std::vector<std::vector<int>> grid_;
    //避障需要膨胀后
    std::vector<std::vector<int>> inflated_grid;
    //膨胀函数
    void inflateObstacles(const std::vector<std::vector<int>>& raw_grid,
    std::vector<std::vector<int>>& inflated_grid,
    int width, int height, int inflate_radius_cells);

    //A*
    Astar astar;

    //接收goal_pose，为终点
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
};