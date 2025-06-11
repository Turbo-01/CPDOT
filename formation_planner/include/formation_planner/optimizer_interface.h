//
// Created by weijian on 17/11/23.
//
// 它是整个多机器人柔性布料系统中轨迹优化模块的核心接口定义，
// 负责封装优化器的功能并提供统一调用方式。下面按结构逐块解析其作用和实现：
// TrajectoryPoint / FullStates	描述机器人轨迹
// Constraints	表达轨迹边界与目标条件
// IOptimizer	提供多种轨迹优化方法的抽象接口
// SolveFm	支持多机器人协同优化（含高度和走廊约束）
#ifndef SRC_OPTIMIZER_INTERFACE_H
#define SRC_OPTIMIZER_INTERFACE_H
#include <vector>
#include <array>
#include <tuple>
#include <limits>
#include <memory>
#include <Eigen/Dense>

#include "math/pose.h"
#include "planner_config.h"
#include "environment.h"

namespace formation_planner {

constexpr int NVar = 7;
constexpr int num_robot = 3;
constexpr int num_robot_ = 3;
// 定义一个轨迹点的变量个数为 7，对应每一帧机器人状态变量：
// 变量	含义；x, y	位置；theta	朝向角；v	线速度；phi	转向角；a	加速度；omega	转向角速度
using TrajectoryPointVector = Eigen::Matrix<double, NVar, 1>;
using TrajectoryPointVector_temp = Eigen::Matrix<double, NVar + 1, 1>;
// 提供了从向量构造状态、提取 pose() 和 vec() 的方法，便于轨迹与优化变量之间的转化。
struct TrajectoryPoint {
  double x = 0.0, y = 0.0, theta = 0.0, v = 0.0, phi = 0.0, a = 0.0, omega = 0.0;

  TrajectoryPoint() = default;
  explicit TrajectoryPoint(const Eigen::Ref<const TrajectoryPointVector>& vec)
    : x(vec(0)), y(vec(1)), theta(vec(2)), v(vec(3)), phi(vec(4)), a(vec(5)), omega(vec(6)) {}

  inline math::Pose pose() const {
    return {x, y, theta};
  }

  inline math::Vec2d position() const {
    return {x, y};
  }

  inline TrajectoryPointVector vec() const {
    TrajectoryPointVector vec;
    vec << x, y, theta, v, phi, a, omega;
    return vec;
  }
  
};

struct TrajectoryPoint_temp {
  double x = 0.0, y = 0.0, theta = 0.0, v = 0.0, phi = 0.0, a = 0.0, omega = 0.0, t = 0.0;

  TrajectoryPoint_temp() = default;
  explicit TrajectoryPoint_temp(const Eigen::Ref<const TrajectoryPointVector_temp>& vec)
    : x(vec(0)), y(vec(1)), theta(vec(2)), v(vec(3)), phi(vec(4)), a(vec(5)), omega(vec(6)), t(vec(7)) {}

  inline math::Pose pose() const {
    return {x, y, theta};
  }

  inline math::Vec2d position() const {
    return {x, y};
  }

  inline TrajectoryPointVector vec() const {
    TrajectoryPointVector vec;
    vec << x, y, theta, v, phi, a, omega, t;
    return vec;
  }
};

using Trajectory = std::vector<TrajectoryPoint>;
using Trajectory_temp = std::vector<TrajectoryPoint_temp>;
// FullStates 表示一条完整轨迹（多帧状态 + 持续时间）；
struct FullStates {
  double tf;        // 轨迹总时间
  Trajectory states; // 状态序列
};
// Constraints 表示轨迹的起止点和约束走廊边界（用于软约束或空间封闭性控制）。
struct Constraints {
  TrajectoryPoint start, goal;
  Eigen::MatrixXd corridor_lb, corridor_ub; // nfe * ndisc
};

constexpr double inf = std::numeric_limits<double>::max();
// 构造函数传入：
//     配置文件 PlannerConfig；障碍物环境 Environment。
class IOptimizer {
public:
  IOptimizer(std::shared_ptr<PlannerConfig> config, std::shared_ptr<Environment> env): config_(std::move(config)), env_(std::move(env)) {}
  // 用于标准车辆模型的优化轨迹计算；传入猜测解 guess 和约束 profile，返回结果 result。
  virtual bool Solve(double w_inf, const Constraints &profile, const FullStates &guess, FullStates &result, double &infeasibility, double &solve_time) {
    return false;
  }

  virtual bool Solve_diff_drive(double w_inf, const Constraints &profile, const FullStates &guess, const FullStates &pre_sol, FullStates &result, double &infeasibility, double &solve_time) {
    return false;
  }

  virtual bool Solve_replan(double w_inf, const Constraints &profile, const FullStates &guess, const FullStates &pre_sol, FullStates &result, double &infeasibility, double &solution_car_like) {
    return false;
  }
  // 同时优化多条轨迹 guess → result
  // 使用空间走廊约束 corridor_cons 和高度约束 height_cons；
  // 是论文中“柔性布料多机器人协同运动”的核心计算接口。
  virtual bool SolveFm(double w_inf, const std::vector<Constraints> &profile, const std::vector<FullStates> &guess, std::vector<FullStates> &result, double &infeasibility, double& solve_time, 
  const std::vector<std::vector<std::vector<std::vector<double>>>>& corridor_cons, std::vector<double>& height_cons) {
    return false;
  }

protected:
  std::shared_ptr<PlannerConfig> config_;
  std::shared_ptr<Environment> env_;

};

}

#endif //SRC_OPTIMIZER_INTERFACE_H
