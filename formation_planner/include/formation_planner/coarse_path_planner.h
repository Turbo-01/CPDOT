//
// Created by weijian on 17/11/23.
//
// 四、与论文的对应关系
// coarse_path_planner.h功能	   论文中实现位置
// 节点定义（Node3d）	             类似于论文中 Hybrid A* 搜索点
// hash 编码	                   对应不同栅格状态组合（同伦类别）
// 启发函数 + open list	          算法 1 的初始路径构建
// CheckOneshotPath	            类似于论文中提到的直连可行性检测
// hyperparam_set	               可用于不同车辆动力学约束下的路径采样
#include "environment.h"
#include "planner_config.h"
#include "math/pose.h"

#include <array>
#include <vector>
#include <limits>
#include <unordered_map>

#ifndef SRC_COARSE_PATH_PLANNER_H
#define SRC_COARSE_PATH_PLANNER_H

namespace formation_planner {

// CoarsePathPlanner 是一个类，用于在环境中生成从起点 start 到终点 goal 的粗略路径。
// 其主要作用是在高维代价昂贵的轨迹优化（如软布料托举问题）之前，先生成一条近似可行的轨迹，用于指导后续精细规划。
// 这与第二篇论文提出的两阶段路径优化策略一致：先在空间中找到各个机器人不同的同伦类别路径
// 即大致不绕同一个障碍物），再在此基础上优化真实轨迹
class CoarsePathPlanner {
public:
  CoarsePathPlanner(
    // 初始化路径规划器，接收两个重要模块指针：
    // PlannerConfig: 包含如分辨率、车辆模型等参数。
    // Environment: 表示包含障碍物和地形信息的环境
      std::shared_ptr<PlannerConfig> config,
      std::shared_ptr<Environment> env): config_(std::move(config)), env_(std::move(env)) {
  }
  // 这是最主要的函数，输入起点和终点位姿、超参数集合，输出粗路径。
  // 这与第二篇论文算法中的第一阶段“识别多条同伦类别路径”密切相关。
  // 使用 coarse 路径的目的就是生成路径骨架，供精细规划使用。
  bool Plan(math::Pose start, math::Pose goal, std::vector<math::Pose> &result, const std::vector<std::vector<std::vector<double>>> hyperparam_set);

private:
  static constexpr double inf = std::numeric_limits<double>::max();
  static constexpr uint64_t undefined_index = std::numeric_limits<uint64_t>::max();

  // 2. 网格节点结构体 Node3d 和 Node2d
  // 这两个结构体用来表示路径搜索空间中的状态节点，分别用于：
  //     Node3d: 包含车辆位姿（x, y, θ）用于有方向路径规划；
  //     Node2d: 简化为仅考虑(x, y)的节点，用于估算代价或辅助分析。
  // 两者都实现了 grid-index 映射，用于 hash 快速查找。
  // 特别地，Node3d 的 hash 编码方式压缩了 (x, y, θ) 三维信息，保证每个状态唯一，适用于动态搜索（例如 Hybrid A*）：
  struct Node3d {
    bool is_forward, is_closed = false;
    math::Pose pose;
    double steering;

    Node3d() = default;

    Node3d(math::Pose pose, math::Vec2d origin, const PlannerConfig &config): pose(pose) {
      x_grid = static_cast<int32_t>(floor((pose.x() - origin.x()) / config.xy_resolution));
      y_grid = static_cast<int32_t>(floor((pose.y() - origin.y()) / config.xy_resolution));
      theta_grid = static_cast<int32_t>(floor((pose.theta() - (-M_PI)) / config.theta_resolution));

      assert(abs(x_grid) < 0x00FFFFFF && abs(y_grid) < 0x00FFFFFF && abs(theta_grid) < 0x00003FFF);

      // 1 (x_sign_bit) + 24 (x_grid_bit) + 1 (y_sign_bit) + 24 (y_grid_bit) + 14 (theta_grid_bit)
      index |= (static_cast<uint64_t>(x_grid) & 0x80000000) << 63;
      index |= (static_cast<uint64_t>(x_grid) & 0x00FFFFFF) << 39;
      index |= (static_cast<uint64_t>(y_grid) & 0x80000000) << 38;
      index |= (static_cast<uint64_t>(y_grid) & 0x00FFFFFF) << 14;
      index |= static_cast<uint64_t>(theta_grid) & 0x00003FFF;
    }


    inline void set_cost(double g, double h) {
      g_cost = g;
      f_cost = g + h;
    }

    int32_t x_grid, y_grid, theta_grid;
    uint64_t index = 0, pre_index = undefined_index;
    double g_cost = inf, f_cost = inf;
  };

  struct Node2d {
    int32_t x_grid, y_grid;
    uint64_t index = 0, pre_index = 0;
    double f_cost = inf;
    bool is_closed = false;

    Node2d(math::Pose pose, math::Vec2d origin, const PlannerConfig &config) {
      x_grid = static_cast<int32_t>(floor((pose.x() - origin.x()) / config.grid_xy_resolution));
      y_grid = static_cast<int32_t>(floor((pose.y() - origin.y()) / config.grid_xy_resolution));

      assert(abs(x_grid) < 0xFFFFFFFF && abs(y_grid) < 0xFFFFFFFF);
      index = (static_cast<uint64_t>(x_grid) << 32) | static_cast<uint32_t>(y_grid);
    }

    Node2d(int x_grid, int y_grid): x_grid(x_grid), y_grid(y_grid) {
      index = (static_cast<uint64_t>(x_grid) << 32) | static_cast<uint32_t>(y_grid);
    }

    inline math::Vec2d Generate2DPoint(math::Vec2d origin, const PlannerConfig &config) const {
      math::Vec2d corner(origin.x() + config.grid_xy_resolution * (x_grid + ceil(config.vehicle.offset / 2)), origin.y() + config.grid_xy_resolution * (y_grid + ceil(config.vehicle.offset / 2)));
      return corner;
    }

    inline math::AABox2d GenerateBoxOffset(math::Vec2d origin, const PlannerConfig &config) const {
      math::Vec2d corner(origin.x() + config.grid_xy_resolution * (x_grid + ceil(config.vehicle.offset / 2)), origin.y() + config.grid_xy_resolution * (y_grid + ceil(config.vehicle.offset / 2)));
      return { corner, 2.0 + 1.2, config.vehicle.offset + 1.2 };
    }

    inline math::AABox2d GenerateBox(math::Vec2d origin, const PlannerConfig &config) const {
      math::Vec2d corner(origin.x() + config.grid_xy_resolution * x_grid, origin.y() + config.grid_xy_resolution * y_grid);
      return { corner, config.vehicle.disc_radius * 2, config.vehicle.disc_radius * 2 };
    }
  };

  std::shared_ptr<PlannerConfig> config_;
  std::shared_ptr<Environment> env_;
  math::Vec2d origin_;
  bool is_forward_only_ = false;
  int forward_num_;

  struct cost_cmp {
    bool operator()(const std::pair<uint64_t, double>& left, const std::pair<uint64_t, double>& right) const {
      return left.second >= right.second;
    }
  };
  std::priority_queue<std::pair<uint64_t, double>, std::vector<std::pair<uint64_t, double>>, cost_cmp> open_pq_;
  std::unordered_map<uint64_t, Node3d> open_set_;

  std::priority_queue<std::pair<uint64_t, double>, std::vector<std::pair<uint64_t, double>>, cost_cmp> grid_open_pq_;
  std::unordered_map<uint64_t, Node2d> grid_open_set_;
  // 回溯路径
  std::vector<math::Pose> TraversePath(uint64_t node_index);
	// 生成运动学合法轨迹段
  std::vector<math::Pose> GenerateKinematicPath(math::Pose pose, int is_forward, double steering) const;
  // 展开子节点
  bool ExpandNextNode(const Node3d &node, int next_index, Node3d &next_node, const std::vector<std::vector<std::vector<double>>> hyperparam_set);
  // 计算代价函数
  double EvaluateExpandCost(const Node3d &parent, const Node3d &node);
  // 启发函数（如欧氏距离）
  double EstimateHeuristicCost(const Node3d &node);
  // 估算路径2D风险（可能与障碍物距离等相关）
  double Calculate2DCost(const Node3d &node);
  // 尝试是否能从当前节点直达终点
  bool CheckOneshotPath(const Node3d &node, const Node3d &goal, std::vector<math::Pose> &result, const std::vector<std::vector<std::vector<double>>> hyperparam_set);
  // 基于2D grid 的辅助路径生成
  bool GenerateShortestPath(math::Pose start, math::Pose goal, std::vector<math::Pose> &result);

};

}

#endif //SRC_COARSE_PATH_PLANNER_H
