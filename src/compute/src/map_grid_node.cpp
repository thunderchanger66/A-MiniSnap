#include "compute/map_grid_node.hpp"

#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <algorithm>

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

// Bresenham line-of-sight check on grid (0=free, non-zero=occupied)
static bool lineFree(const std::vector<std::vector<int>>& grid, int x0, int y0, int x1, int y1) {
    if (grid.empty()) return false;
    int height = static_cast<int>(grid.size());
    int width = static_cast<int>(grid[0].size());

    int dx = std::abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    int x = x0, y = y0;
    while (true) {
        if (x < 0 || x >= width || y < 0 || y >= height) return false;
        if (grid[y][x] != 0) return false;
        if (x == x1 && y == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x += sx; }
        if (e2 <= dx) { err += dx; y += sy; }
    }
    return true;
}

// Simplify path by greedily selecting the farthest visible waypoint (with optional min distance)
static std::vector<std::pair<int,int>> simplifyPathVisibility(const std::vector<std::pair<int,int>>& path,
    const std::vector<std::vector<int>>& grid, int min_dist_cells) {
    std::vector<std::pair<int,int>> out;
    if (path.empty()) return out;
    out.push_back(path.front());
    size_t cur = 0;
    while (cur < path.size() - 1) {
        size_t next = cur + 1;
        // try to find farthest reachable point with distance >= min_dist_cells
        for (size_t j = path.size() - 1; j > cur; --j) {
            int dx = path[j].first - path[cur].first;
            int dy = path[j].second - path[cur].second;
            if (dx*dx + dy*dy < min_dist_cells * min_dist_cells) continue;
            if (lineFree(grid, path[cur].first, path[cur].second, path[j].first, path[j].second)) {
                next = j;
                break;
            }
        }
        // if no far point found due to min_dist constraint, try without distance constraint
        if (next == cur + 1) {
            for (size_t j = path.size() - 1; j > cur; --j) {
                if (lineFree(grid, path[cur].first, path[cur].second, path[j].first, path[j].second)) {
                    next = j;
                    break;
                }
            }
        }
        // fallback to next point
        out.push_back(path[next]);
        cur = next;
    }
    return out;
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
    // 简化路径并转换为世界坐标系的点，用作MiniSnap用
    size_t orig_n = path.size();
    int min_dist_cells = static_cast<int>(std::ceil(0.05 / resolution_)); // 0.5 m threshold
    std::vector<std::pair<int,int>> simplified = simplifyPathVisibility(path, inflated_grid, std::max(1, min_dist_cells));
    RCLCPP_INFO(this->get_logger(), "A* points: %zu -> simplified: %zu (min_dist=%.2fm)",
        orig_n, simplified.size(), std::max(1, min_dist_cells)*resolution_);

    std::vector<Eigen::Vector3d> pts;
    for (auto &p : simplified) {
        double wx = (p.first + 0.5) * resolution_ + origin_x_; // cell center
        double wy = (p.second + 0.5) * resolution_ + origin_y_;
        pts.emplace_back(wx, wy, 0.1);
    }

    // 求解 MiniSnap，并记录耗时
    {
        auto t0 = std::chrono::steady_clock::now();
        tra_.setWaypoints(pts);
        tra_.solve();
        auto t1 = std::chrono::steady_clock::now();
        tra_.sample();
        auto t2 = std::chrono::steady_clock::now();
        long long ms_solve = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
        long long ms_sample = std::chrono::duration_cast<std::chrono::milliseconds>(t2 - t1).count();
        RCLCPP_INFO(this->get_logger(), "MiniSnap solve=%lld ms, sample=%lld ms, sample_points=%d",
            ms_solve, ms_sample, tra_.get_count_());
    }
    //这里需要发布计算好的点，供无人机使用
    {
        path_.header.stamp = this->now();
        path_.header.frame_id = "map";

        size_t N = tra_.get_x_().size();
        path_.poses.clear();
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
