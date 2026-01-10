#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "std_msgs/msg/bool.hpp"

#include "compute/astar.hpp"
#include "compute/mini_snap.hpp"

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

        path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
            "/computed_path", 10
        );

        rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);
        pos_sub = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
            "fmu/out/vehicle_odometry", qos, 
            std::bind(&MapGridNode::poscallback, this, std::placeholders::_1)
        );
        pos_now_ = {0, 0};
        first_place = {0.0, 0.0, 0.5};// 起点就是0，0

        end = false;
        end_subscription = this->create_subscription<std_msgs::msg::Bool>(
            "/START", 10,
            std::bind(&MapGridNode::end_callback, this, std::placeholders::_1)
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
    void inflateObstacles(int inflate_radius_cells);

    //A*
    Astar astar;

    //接收goal_pose，为终点
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    //MiniSnap
    TrajectoryMake tra_;

    //发布路径点，直接用nav_msgs::msg::Path
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    nav_msgs::msg::Path path_;

    //无人机半径
    double drone_radius_ = 0.4;

    //当前位置(2D)
    std::pair<int, int> pos_now_;
    rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr pos_sub;
    void poscallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);
    //还要一个初始位置
    std::vector<float> first_place;

    //设定无人机高度
    double height = 0.5;

    //结束
    //需要设定启动信号，接收、
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr end_subscription;
    void end_callback(const std_msgs::msg::Bool::SharedPtr msg);
    bool end;//结束

    //路径规划总结成一个函数，需要在每次goalcallback和结束时调用
    void tra_plan(std::pair<int, int>& TO);
};