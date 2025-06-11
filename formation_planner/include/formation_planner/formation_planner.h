/**
 * file formation_planner.h
 * author Weijian Zhang (wxz163@student.bham.ac.uk)
 * brief head file for formation planning
 * data 2023-11-22
 * 
 * @copyright Copyroght(c) 2023
*/
// 这个文件是整个多机器人系统规划的核心模块，它组织了路径规划器、
// 轨迹优化器、环境感知模块，并集成了布料模型（VVCM）的几何约束。
#include <memory>
#include "optimizer_interface.h"
#include "planner_config.h"
#include "environment.h"
#include "coarse_path_planner.h"
#include <vector>
#include "iris/iris.h"

#ifndef SRC_formation_planner_H
#define SRC_formation_planner_H

namespace formation_planner {
// 构造函数：将配置参数和环境模型注册为成员变量，初始化 
// CoarsePathPlanner、IOptimizer 等子模块。
class FormationPlanner {
public:
  explicit FormationPlanner(std::shared_ptr<PlannerConfig> config, std::shared_ptr<Environment> env);
  // 这用于设置高层路径（如 PRM 提供），供轨迹优化阶段参考
  void set_global_path(const std::vector<math::Pose> &path) {
    global_path_ = path;
  }

  bool Plan(const FullStates &prev_solution, const TrajectoryPoint &start, 
       const TrajectoryPoint &goal, iris::IRISProblem &iris_problem, 
       FullStates &result, double& coarse_time, double& solve_time, 
       bool show_cr, const std::vector<std::vector<std::vector<double>>>& hyperparam_set);
  bool Plan_car_like(const FullStates &prev_solution, const double offset, 
       FullStates &result, double& solve);
  bool Plan_diff_drive(const FullStates &guess, const FullStates &prev_solution,
       const TrajectoryPoint &start, const TrajectoryPoint &goal, FullStates &result, 
       const int robot_index, double& max_error, double& solve_time);
  bool Plan_car_like_replan(const FullStates &guess, const FullStates &prev_solution,
       FullStates &result, const int robot_index, double& infeasible, 
       double& solution_car_like);
       
//  实现多机器人联合优化（即 formation level trajectory planning），与 Zhang 等 2025 提出的 “
// joint OCP with homotopy selection + height correction” 结构一致，算法 1、算法 2 中体现清晰。
//  特别适配非完整模型（如车辆约束）：       
//      trajectory feasibility      
//      homotopy class consistency    
//      object height checking
  bool Plan_fm(
  const std::vector<FullStates> &prev_sol, 
  const std::vector<TrajectoryPoint> &start_set, 
  const std::vector<TrajectoryPoint> &goal_set, 
  iris::IRISProblem &iris_problem, 
  std::vector<FullStates> &result, 
  std::vector<double>& coarse_time_set, 
  std::vector<double>& solve_time_set, 
  bool show_cr, 
  const std::vector<math::Polygon2d>& polys_inflat,
  const std::vector<std::vector<std::vector<std::vector<double>>>>& hyperparam_sets,
  std::vector<ros::Publisher> path_pub_set,
  int& warm_start,
  double& cost,
  int& solve_success,
  double& e_max, double& e_avg,
  double& avg, double& std);
  void GenerateHeightCons(const std::vector<FullStates>& guess, std::shared_ptr<Environment> env, std::vector<double>& height_cons);

private:
  std::shared_ptr<PlannerConfig> config_;
  std::shared_ptr<Environment> env_;
  std::shared_ptr<IOptimizer> problem_;

  std::vector<math::Pose> global_path_;

  CoarsePathPlanner coarse_path_planner_;

  bool CheckGuessFeasibility(const FullStates &guess);

  FullStates StitchPreviousSolution(const FullStates &solution, const TrajectoryPoint &start);

  FullStates GenerateGuessFromPath(const std::vector<math::Pose> &path, const TrajectoryPoint &start, const int step_num, bool ratio);

  bool CheckCarKinematic(const FullStates &current_result, const std::vector<double> offset_car);

  bool CheckDiffDriveKinematic(const FullStates &current_result, const std::vector<double> offset, const std::vector<double> rephi);

  FullStates ResamplePath(const std::vector<math::Pose> &path, const int step_num, bool ratio) const;

  std::vector<double> GenerateOptimalTimeProfileSegment(const std::vector<double> &stations, double start_time) const;

  bool CheckHeightCons(const std::vector<formation_planner::FullStates> traj_set, const std::vector<double> height_cons,
     const std::vector<std::vector<double>> vertice_set, std::vector<double>& height);
  void DeriveHeight(const std::vector<formation_planner::FullStates> traj_set, const std::vector<std::vector<double>> vertice_set,
  std::vector<double> &height);
};

}

#endif //SRC_formation_planner_H
