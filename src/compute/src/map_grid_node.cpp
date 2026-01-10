#include "compute/map_grid_node.hpp"

#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <algorithm>

void MapGridNode::inflateObstacles(int inflate_radius_cells) {
    inflated_grid.assign(height_, std::vector<int>(width_, 0));
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            // 原始障碍
            if (grid_[y][x] < 0 || grid_[y][x] > 50) {
                // 在半径内膨胀
                for (int dy = -inflate_radius_cells; dy <= inflate_radius_cells; ++dy) {
                    for (int dx = -inflate_radius_cells; dx <= inflate_radius_cells; ++dx) {
                        int ny = y + dy;
                        int nx = x + dx;
                        if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_)
                            continue;
                        // 圆形膨胀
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
    int inflate_radius_cells = std::ceil((drone_radius_ + 0.5 * resolution_) / resolution_);
    inflateObstacles(inflate_radius_cells);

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

static double pointLineDistance(const std::pair<int,int>& p, const std::pair<int,int>& a, const std::pair<int,int>& b) { 
    double x = p.first; double y = p.second; 
    double x1 = a.first; double y1 = a.second; 
    double x2 = b.first; double y2 = b.second; 
    double dx = x2 - x1; double dy = y2 - y1; 
    if (dx*dx + dy*dy < 1e-6) return std::hypot(x - x1, y - y1); 
    double t = ((x - x1)*dx + (y - y1)*dy) / (dx*dx + dy*dy); 
    t = std::clamp(t, 0.0, 1.0); 
    double proj_x = x1 + t * dx; 
    double proj_y = y1 + t * dy; 
    return std::hypot(x - proj_x, y - proj_y); 
}

static void rdpRecursiveSafe(const std::vector<std::pair<int,int>>& path, size_t s, size_t e, double eps, const std::vector<std::vector<int>>& grid, std::vector<bool>& keep) {
    if (e <= s + 1) return;

    // 如果首尾不可直达，禁止合并
    if (!lineFree(grid,
        path[s].first, path[s].second,
        path[e].first, path[e].second))
    {
        size_t mid = (s + e) / 2;
        keep[mid] = true;
        rdpRecursiveSafe(path, s, mid, eps, grid, keep);
        rdpRecursiveSafe(path, mid, e, eps, grid, keep);
        return;
    }

    double max_dist = 0.0;
    size_t idx = s;

    for (size_t i = s + 1; i < e; ++i) {
        double d = pointLineDistance(path[i], path[s], path[e]);
        if (d > max_dist) {
            max_dist = d;
            idx = i;
        }
    }

    if (max_dist > eps) {
        keep[idx] = true;
        rdpRecursiveSafe(path, s, idx, eps, grid, keep);
        rdpRecursiveSafe(path, idx, e, eps, grid, keep);
    }
}

static std::vector<std::pair<int,int>> simplifyPathRDP(const std::vector<std::pair<int,int>>& path, const std::vector<std::vector<int>>& grid, double epsilon_cells){
    if (path.size() < 2) return path;

    std::vector<bool> keep(path.size(), false);
    keep.front() = true;
    keep.back()  = true;

    rdpRecursiveSafe(path, 0, path.size()-1,
                     epsilon_cells, grid, keep);

    std::vector<std::pair<int,int>> out;
    for (size_t i = 0; i < path.size(); ++i)
        if (keep[i]) out.push_back(path[i]);

    return out;
}

static void splitSegmentRecursive(const std::pair<int,int>& a, const std::pair<int,int>& b, const std::vector<std::vector<int>>& grid, std::vector<std::pair<int,int>>& out) {
    if (lineFree(grid, a.first,a.second, b.first,b.second)) {
        out.push_back(b);
        return;
    }

    // 再切
    std::pair<int,int> mid{(a.first + b.first)/2, (a.second + b.second)/2};

    // 防止死循环
    if (mid == a || mid == b) {
        out.push_back(b);
        return;
    }

    splitSegmentRecursive(a, mid, grid, out);
    splitSegmentRecursive(mid, b, grid, out);
}

static std::vector<std::pair<int,int>> splitUnsafeSegments(const std::vector<std::pair<int,int>>& path, const std::vector<std::vector<int>>& grid) {
    std::vector<std::pair<int,int>> out;
    out.push_back(path.front());

    for (size_t i = 1; i < path.size(); ++i) {
        splitSegmentRecursive(out.back(), path[i], grid, out);
    }
    return out;
}

void MapGridNode::tra_plan(std::pair<int, int>& TO) {
    auto raw_path = astar.findPath(inflated_grid, pos_now_, {TO.first, TO.second});
    if (raw_path.size() < 2) return;

    // ===== 1. RDP 简化 =====
    double epsilon_cells = std::max(1.0, drone_radius_ / resolution_);

    auto simplified = simplifyPathRDP(raw_path, inflated_grid, epsilon_cells);

    // ===== 2. 防穿障切分 =====
    auto safe_path = splitUnsafeSegments(simplified, inflated_grid);

    // ===== 3. 转为世界坐标 =====
    std::vector<Eigen::Vector3d> pts;
    for (auto &p : safe_path) {
        double wx = (p.first + 0.5) * resolution_ + origin_x_;
        double wy = (p.second + 0.5) * resolution_ + origin_y_;
        pts.emplace_back(wx, wy, height);
    }

    // ===== 4. MiniSnap =====
    tra_.clear();
    tra_.setWaypoints(pts);
    tra_.solve();
    tra_.sample();

    // ===== 5. 发布 =====
    path_.poses.clear();
    path_.header.frame_id = "map";
    path_.header.stamp = now();

    for (size_t i = 0; i < tra_.get_x_().size(); ++i) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = path_.header;
        pose.pose.position.x = tra_.get_x_()[i];
        pose.pose.position.y = tra_.get_y_()[i];
        pose.pose.position.z = tra_.get_z_()[i];
        pose.pose.orientation.w = 1.0;
        path_.poses.push_back(pose);
    }

    path_pub_->publish(path_);
}


void MapGridNode::goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    int gx = (msg->pose.position.x - origin_x_) / resolution_;
    int gy = (msg->pose.position.y - origin_y_) / resolution_;
    std::pair<int, int> g = {gx, gy};
    tra_plan(g);
}

void MapGridNode::poscallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg) {
    pos_now_.second = (msg->position[0] - origin_x_) / resolution_;
    pos_now_.first = (msg->position[1] - origin_y_) / resolution_;
}

void MapGridNode::end_callback(const std_msgs::msg::Bool::SharedPtr msg) {
    if (!msg->data) {
        end = true;
        int gx = (first_place[0] - origin_x_) / resolution_;
        int gy = (first_place[1] - origin_y_) / resolution_;
        std::pair<int, int> g = {gx, gy};
        tra_plan(g);
    }
}
