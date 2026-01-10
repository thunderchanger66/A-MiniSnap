#include <rclcpp/rclcpp.hpp>
#include "to_fly/to_fly.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ToFly>());
    rclcpp::shutdown();
    return 0;
}