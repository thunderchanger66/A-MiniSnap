#include "compute/map_grid_node.hpp"

#include <Eigen/Dense>

void MapGridNode::inflateObstacles(const std::vector<std::vector<int>>& raw_grid,
    std::vector<std::vector<int>>& inflated_grid,
    int width, int height, int inflate_radius_cells) {
    inflated_grid.assign(height, std::vector<int>(width, 0));
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            // 原始障碍
            if (raw_grid[y][x] < 0 || raw_grid[y][x] > 50) {
                // 在半径内膨胀
                for (int dy = -inflate_radius_cells; dy <= inflate_radius_cells; ++dy) {
                    for (int dx = -inflate_radius_cells; dx <= inflate_radius_cells; ++dx) {
                        int ny = y + dy;
                        int nx = x + dx;
                        if (nx < 0 || nx >= width || ny < 0 || ny >= height)
                            continue;
                        // 圆形膨胀（推荐）
                        if (dx*dx + dy*dy <= inflate_radius_cells * inflate_radius_cells) {
                            inflated_grid[ny][nx] = 1;
                        }
                    }
                }
            }
        }
    }
}

void MapGridNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    width_ = msg->info.width;
    height_ = msg->info.height;
    resolution_ = msg->info.resolution;
    origin_x_ = msg->info.origin.position.x;
    origin_y_ = msg->info.origin.position.y;

    // 分配二维 grid
    grid_.resize(height_, std::vector<int>(width_));

    for (int x = 0; x < width_; ++x) {
        for (int y = 0; y < height_; ++y) {
            int idx = y * width_ + x;
            grid_[y][x] = msg->data[idx];
        }
    }

    //进行膨胀，必须
    int drone_radius_ = 0.5;
    int inflate_radius_cells = static_cast<int>(std::ceil(drone_radius_ / resolution_));
    inflateObstacles(grid_, inflated_grid, width_, height_, inflate_radius_cells);

    RCLCPP_INFO(this->get_logger(),
        "Map received: %d x %d, resolution=%.2f",
        width_, height_, resolution_);
}

void MapGridNode::goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    double goal_x = msg->pose.position.x;
    double goal_y = msg->pose.position.y;
    RCLCPP_INFO(this->get_logger(),
            "Received goal in frame [%s]: x=%.2f, y=%.2f",
            msg->header.frame_id.c_str(), goal_x, goal_y);
    int gx = static_cast<int>((goal_x - origin_x_) / resolution_);
    int gy = static_cast<int>((goal_y - origin_y_) / resolution_);
    if (gx < 0 || gx >= width_ || gy < 0 || gy >= height_) {
        RCLCPP_WARN(this->get_logger(), "Goal outside map!");
        return;
    }
    //注意，这里是经过变换到grid后的起点和终点，A*求解
    std::vector<std::pair<int, int>> path = astar.findPath(inflated_grid, {27, 30}, {gx, gy});
    // for (auto &point : path) {
    //     RCLCPP_INFO(this->get_logger(), "%d, %d\n", point.first, point.second);
    // }
    //再次变换为世界坐标系的点，用作MiniSnap用
    std::vector<Eigen::Vector3d> pts;
    for (auto &p : path) {
        double wx = (p.first + 0.5) * resolution_ + origin_x_; // cell center
        double wy = (p.second + 0.5) * resolution_ + origin_y_;
        pts.emplace_back(wx, wy, 0.1);
    }
    //求解minisanp
    {
        tra_.setWaypoints(pts);
        tra_.solve();
        tra_.sample();
        RCLCPP_INFO(this->get_logger(), "The number of sample points is %d.\n", tra_.get_count_());
    }
    path_.poses.clear();
    //这里需要发布计算好的点，供无人机使用
    {
        path_.header.stamp = this->now();
        path_.header.frame_id = "map";

        size_t N = tra_.get_x_().size();

        for (size_t i = 0; i < N; ++i) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = path_.header;

            pose.pose.position.x = tra_.get_x_()[i];
            pose.pose.position.y = tra_.get_y_()[i];
            pose.pose.position.z = tra_.get_z_()[i];

            pose.pose.orientation.w = 1.0;  // 不关心朝向

            path_.poses.push_back(pose);
        }

        path_pub_->publish(path_);
    }
    
}
