#include <rclcpp/rclcpp.hpp>
#include "compute/map_grid_node.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MapGridNode>());
    rclcpp::shutdown();
    return 0;
}