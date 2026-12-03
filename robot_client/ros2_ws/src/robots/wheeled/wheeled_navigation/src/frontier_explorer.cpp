// 基于边界（frontier）的自主探索节点。
//
// 从 /map 找可达前沿，再按 Nav2 全局代价地图上的最低累计代价选目标。
// 找不到边界（图探完）后调用 Nav2 地图写盘接口保存地图并退出。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <utility>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/get_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_map_server/map_io.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class ExploreNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GetCostmap = nav2_msgs::srv::GetCostmap;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  ExploreNode() : Node("frontier_explorer")
  {
    declare_parameter("min_frontier_cells", 8);      // 边界聚类至少 8 格（0.4m）
    declare_parameter("start_search_radius", 0.15);
    declare_parameter("min_goal_distance", 0.30);   // 大于 Nav2 的 0.25 m 到达容差
    declare_parameter("visited_radius", 0.25);      // 避免重复提交已到达的前沿
    declare_parameter("blacklist_radius", 0.6);      // 失败目标拉黑半径（m）
    declare_parameter("save_path", "explored_factory");
    declare_parameter("map_topic", "/map");
    declare_parameter("costmap_service", "/global_costmap/get_costmap");
    declare_parameter("robot_frame", "base_footprint");
    declare_parameter("map_frame", "map");

    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      get_parameter("map_topic").as_string(), rclcpp::QoS(1).transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) { map_ = *msg; have_map_ = true; });

    costmap_client_ = create_client<GetCostmap>(get_parameter("costmap_service").as_string());
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    timer_ = create_wall_timer(std::chrono::seconds(3), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "探索节点启动，等待地图与 Nav2...");
  }

private:
  struct Frontier
  {
    double x, y;
    double cost;
  };

  void tick()
  {
    if (costmap_request_) {
      if (std::chrono::steady_clock::now() < costmap_deadline_) {
        return;
      }
      costmap_client_->remove_pending_request(*costmap_request_);
      costmap_request_.reset();
      RCLCPP_WARN(get_logger(), "全局代价地图请求超时，将重新请求");
    }
    if (navigating_) {
      return;
    }
    if (!have_map_ || map_.info.resolution <= 0.0 || map_.data.empty() ||
        map_.data.size() != std::size_t(map_.info.width) * map_.info.height) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "等待 /map ...");
      return;
    }
    if (!nav_client_->wait_for_action_server(std::chrono::seconds(0))) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "等待 navigate_to_pose action ...");
      return;
    }

    if (!costmap_client_->service_is_ready()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "等待 Nav2 全局代价地图");
      return;
    }
    costmap_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    costmap_request_ = costmap_client_->async_send_request(
      std::make_shared<GetCostmap::Request>(),
      [this](rclcpp::Client<GetCostmap>::SharedFuture result) {
        costmap_request_.reset();
        selectGoal(result.get()->map);
      }).request_id;
  }

  void selectGoal(const nav2_msgs::msg::Costmap & costmap)
  {
    if (costmap.header.frame_id != get_parameter("map_frame").as_string() ||
        map_.header.frame_id != costmap.header.frame_id || costmap.metadata.resolution <= 0.0 ||
        costmap.data.empty() ||
        costmap.data.size() != std::size_t(costmap.metadata.size_x) * costmap.metadata.size_y) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "等待坐标系一致的全局代价地图");
      return;
    }
    double rx, ry;
    if (!robotPose(rx, ry)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "TF 拿不到机器人位置");
      return;
    }

    const auto seed = searchSeed(costmap, rx, ry);
    if (!seed) {
      empty_rounds_ = 0;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000, "机器人附近没有可用探索起点，等待地图更新");
      return;
    }
    const auto costs = travelCosts(costmap, seed->cost_cell);
    const auto frontiers = findFrontiers(seed->x, seed->y, rx, ry, costmap, costs);
    if (frontiers.empty()) {
      ++empty_rounds_;
      RCLCPP_INFO(get_logger(), "未发现可用边界 (%d/2)", empty_rounds_);
      if (empty_rounds_ >= 2) {
        finish();
      }
      return;
    }
    empty_rounds_ = 0;

    const auto & target = *std::min_element(
      frontiers.begin(), frontiers.end(),
      [](const Frontier & a, const Frontier & b) { return a.cost < b.cost; });
    RCLCPP_INFO(get_logger(), "前沿路径代价 %.2f", target.cost);
    sendGoal(target.x, target.y, rx, ry);
  }

  bool robotPose(double & x, double & y)
  {
    try {
      auto tf = tf_buffer_->lookupTransform(
        get_parameter("map_frame").as_string(),
        get_parameter("robot_frame").as_string(), tf2::TimePointZero);
      x = tf.transform.translation.x;
      y = tf.transform.translation.y;
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  std::size_t index(int x, int y) const
  {
    return std::size_t(y) * map_.info.width + x;
  }

  double mapYaw() const
  {
    const auto & q = map_.info.origin.orientation;
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  }

  std::pair<int, int> robotCell(double rx, double ry) const
  {
    const auto & info = map_.info;
    const double dx = rx - info.origin.position.x, dy = ry - info.origin.position.y;
    const double c = std::cos(mapYaw()), s = std::sin(mapYaw());
    const double x = std::floor((c * dx + s * dy) / info.resolution);
    const double y = std::floor((-s * dx + c * dy) / info.resolution);
    if (x < 0 || y < 0 || x >= info.width || y >= info.height) {
      return {-1, -1};
    }
    return {static_cast<int>(x), static_cast<int>(y)};
  }

  static std::size_t costmapIndex(const nav2_msgs::msg::Costmap & map, double x, double y)
  {
    const auto & meta = map.metadata;
    // Nav2 costmap_2d uses an axis-aligned grid in its global frame.
    const double col = std::floor((x - meta.origin.position.x) / meta.resolution);
    const double row = std::floor((y - meta.origin.position.y) / meta.resolution);
    if (col < 0 || row < 0 || col >= meta.size_x || row >= meta.size_y) {
      return map.data.size();
    }
    return static_cast<std::size_t>(row) * meta.size_x + static_cast<std::size_t>(col);
  }

  struct SearchSeed
  {
    int x, y;
    std::size_t cost_cell;
  };

  // Raw Nav2 costs: 253 inscribed, 254 lethal, 255 unknown.
  static constexpr uint8_t blocked_cost = 253;
  static constexpr uint8_t unknown_cost = 255;

  std::optional<SearchSeed> searchSeed(
    const nav2_msgs::msg::Costmap & costmap, double rx, double ry) const
  {
    const auto [sx, sy] = robotCell(rx, ry);
    const auto cost_start = costmapIndex(costmap, rx, ry);
    if (sx < 0 || cost_start == costmap.data.size()) {
      return std::nullopt;
    }
    const auto occupancy = map_.data[index(sx, sy)];
    const auto cost = costmap.data[cost_start];
    if (occupancy == 0 && cost < blocked_cost) {
      return SearchSeed{sx, sy, cost_start};
    }
    if (occupancy > 0 || (cost >= blocked_cost && cost != unknown_cost)) {
      return std::nullopt;
    }

    const auto & info = map_.info;
    const double radius = get_parameter("start_search_radius").as_double();
    if (!std::isfinite(radius) || radius <= 0.0) {
      return std::nullopt;
    }
    const int span = static_cast<int>(std::ceil(radius / info.resolution));
    const double c = std::cos(mapYaw()), s = std::sin(mapYaw());
    const double sample_step = 0.5 * std::min(info.resolution, costmap.metadata.resolution);
    double best = radius;
    std::optional<SearchSeed> seed;
    for (int y = std::max(0, sy - span); y < static_cast<int>(info.height) && y <= sy + span; ++y) {
      for (int x = std::max(0, sx - span); x < static_cast<int>(info.width) && x <= sx + span; ++x) {
        if (map_.data[index(x, y)] != 0) {
          continue;
        }
        const double mx = (x + 0.5) * info.resolution, my = (y + 0.5) * info.resolution;
        const double dx = info.origin.position.x + c * mx - s * my - rx;
        const double dy = info.origin.position.y + s * mx + c * my - ry;
        const double distance = std::hypot(dx, dy);
        const auto target = costmapIndex(costmap, rx + dx, ry + dy);
        if (distance > best || target == costmap.data.size() || costmap.data[target] >= blocked_cost) {
          continue;
        }
        // Allow a short segment through unknown cells, but never jump across an obstacle.
        const int samples = std::max(1, static_cast<int>(std::ceil(distance / sample_step)));
        bool clear = true;
        for (int i = 1; i < samples; ++i) {
          const double wx = rx + dx * i / samples, wy = ry + dy * i / samples;
          const auto [ix, iy] = robotCell(wx, wy);
          const auto cell = costmapIndex(costmap, wx, wy);
          if (ix < 0 || map_.data[index(ix, iy)] > 0 || cell == costmap.data.size() ||
              (costmap.data[cell] >= blocked_cost && costmap.data[cell] != unknown_cost)) {
            clear = false;
            break;
          }
        }
        if (clear) {
          best = distance;
          seed = SearchSeed{x, y, target};
        }
      }
    }
    return seed;
  }

  static std::vector<double> travelCosts(const nav2_msgs::msg::Costmap & map, std::size_t start)
  {
    using Entry = std::pair<double, std::size_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    std::vector<double> costs(map.data.size(), std::numeric_limits<double>::infinity());
    costs[start] = 0;
    queue.emplace(0, start);
    const int width = map.metadata.size_x, height = map.metadata.size_y;
    const std::pair<int, int> directions[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    while (!queue.empty()) {
      const auto [cost, cell] = queue.top();
      queue.pop();
      if (cost > costs[cell]) {
        continue;
      }
      for (const auto & [dx, dy] : directions) {
        const int nx = static_cast<int>(cell % width) + dx;
        const int ny = static_cast<int>(cell / width) + dy;
        if (nx < 0 || ny < 0 || nx >= width || ny >= height) {
          continue;
        }
        const auto next = std::size_t(ny) * width + nx;
        if (map.data[next] >= blocked_cost) {
          continue;
        }
        const double step = map.metadata.resolution * (1.0 + map.data[next] / 252.0);
        if (cost + step < costs[next]) {
          costs[next] = cost + step;
          queue.emplace(costs[next], next);
        }
      }
    }
    return costs;
  }

  std::vector<Frontier> findFrontiers(
    int sx, int sy, double rx, double ry, const nav2_msgs::msg::Costmap & costmap,
    const std::vector<double> & costs)
  {
    using Cell = std::pair<int, int>;
    const auto & info = map_.info;
    const int width = info.width, height = info.height;
    const auto inside = [=](int x, int y) { return x >= 0 && x < width && y >= 0 && y < height; };
    const Cell directions[] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    std::vector<uint8_t> visited(map_.data.size()), frontier(map_.data.size());
    std::vector<Cell> frontier_cells;
    std::queue<Cell> queue;
    queue.emplace(sx, sy);
    visited[index(sx, sy)] = 1;
    while (!queue.empty()) {
      const auto [x, y] = queue.front();
      queue.pop();
      bool touches_unknown = false;
      for (const auto & [dx, dy] : directions) {
        const int nx = x + dx, ny = y + dy;
        if (!inside(nx, ny)) {
          continue;
        }
        const auto next = index(nx, ny);
        touches_unknown |= map_.data[next] == -1;
        if (map_.data[next] == 0 && !visited[next]) {
          visited[next] = 1;
          queue.emplace(nx, ny);
        }
      }
      if (touches_unknown) {
        frontier[index(x, y)] = 1;
        frontier_cells.emplace_back(x, y);
      }
    }

    // 只聚类 BFS 可达的边界格，并从每簇挑累计路径代价最低的自由格。
    std::vector<Frontier> out;
    const double min_distance = get_parameter("min_goal_distance").as_double();
    const auto min_cells = get_parameter("min_frontier_cells").as_int();
    const double c = std::cos(mapYaw()), s = std::sin(mapYaw());
    for (const auto & cell : frontier_cells) {
      if (!frontier[index(cell.first, cell.second)]) {
        continue;
      }
      std::vector<Cell> cluster{cell};
      frontier[index(cell.first, cell.second)] = 0;
      for (std::size_t i = 0; i < cluster.size(); ++i) {
        const auto [x, y] = cluster[i];
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = x + dx, ny = y + dy;
            if (inside(nx, ny) && frontier[index(nx, ny)]) {
              frontier[index(nx, ny)] = 0;
              cluster.emplace_back(nx, ny);
            }
          }
        }
      }
      if (static_cast<long>(cluster.size()) < min_cells) {
        continue;
      }
      Frontier target{0, 0, std::numeric_limits<double>::infinity()};
      for (const auto & [x, y] : cluster) {
        const double mx = (x + 0.5) * info.resolution, my = (y + 0.5) * info.resolution;
        const double wx = info.origin.position.x + c * mx - s * my;
        const double wy = info.origin.position.y + s * mx + c * my;
        const auto cell_index = costmapIndex(costmap, wx, wy);
        if (cell_index < costs.size() && costs[cell_index] < target.cost &&
            std::hypot(wx - rx, wy - ry) >= min_distance && !excluded(wx, wy))
        {
          target = {wx, wy, costs[cell_index]};
        }
      }
      if (std::isfinite(target.cost)) {
        out.push_back(target);
      }
    }
    return out;
  }

  bool excluded(double x, double y) const
  {
    const auto within = [x, y](const auto & goals, double radius) {
      return std::any_of(goals.begin(), goals.end(), [=](const auto & point) {
        return std::hypot(x - point.first, y - point.second) <= radius;
      });
    };
    return within(completed_goals_, get_parameter("visited_radius").as_double()) ||
           within(blacklist_, get_parameter("blacklist_radius").as_double());
  }

  void sendGoal(double gx, double gy, double rx, double ry)
  {
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = get_parameter("map_frame").as_string();
    goal.pose.header.stamp = get_clock()->now();
    goal.pose.pose.position.x = gx;
    goal.pose.pose.position.y = gy;
    // 面向边界方向
    double yaw = std::atan2(gy - ry, gx - rx);
    goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

    RCLCPP_INFO(get_logger(), "前往边界 (%.2f, %.2f)", gx, gy);
    navigating_ = true;
    current_goal_ = {gx, gy};

    auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    // Nav2 还没激活完时 goal 会被拒：不拉黑，下一轮重试
    opts.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
        if (!handle) {
          RCLCPP_WARN(get_logger(), "目标被拒（Nav2 未就绪?），稍后重试");
          navigating_ = false;
        }
      };
    opts.result_callback = [this](const GoalHandle::WrappedResult & result) {
        navigating_ = false;
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          completed_goals_.push_back(current_goal_);
          RCLCPP_INFO(get_logger(), "到达 (%.2f, %.2f)", current_goal_.first, current_goal_.second);
        } else if (result.code == rclcpp_action::ResultCode::ABORTED) {
          RCLCPP_WARN(get_logger(), "目标失败(status=%d)，拉黑 (%.2f, %.2f)",
            static_cast<int>(result.code), current_goal_.first, current_goal_.second);
          blacklist_.push_back(current_goal_);
        }
      };
    nav_client_->async_send_goal(goal, opts);
  }

  void finish()
  {
    nav2_map_server::SaveParameters params;
    params.map_file_name = get_parameter("save_path").as_string();
    params.image_format = "pgm";
    params.free_thresh = 0.196;
    params.occupied_thresh = 0.65;
    if (nav2_map_server::saveMapToFile(map_, params)) {
      RCLCPP_INFO(get_logger(), "地图已保存到 %s.pgm / .yaml", params.map_file_name.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "无法保存地图到 %s", params.map_file_name.c_str());
    }
    rclcpp::shutdown();
  }

  nav_msgs::msg::OccupancyGrid map_;
  bool have_map_ = false, navigating_ = false;
  std::optional<int64_t> costmap_request_;
  std::chrono::steady_clock::time_point costmap_deadline_;
  int empty_rounds_ = 0;
  std::pair<double, double> current_goal_{0, 0};
  std::vector<std::pair<double, double>> blacklist_, completed_goals_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::Client<GetCostmap>::SharedPtr costmap_client_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExploreNode>());
  rclcpp::shutdown();
  return 0;
}
