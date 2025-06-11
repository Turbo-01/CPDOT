//
// Created by weijian on 17/11/23.
//
// 建图	       UpdateCostmapObstacles    	提取 ROS costmap 构造 polygon 障碍
// 膨胀处理	    InflateObstacle	           生成 IRIS 的输入多边形
// 碰撞检测	    CheckPoseCollision 等	     FK/trajectory 过程中的安全验证
// 同伦约束	    CheckHomotopyConstraints	 控制 robot 是否绕过障碍时保持 formation 拓扑不变
// SFC 构造	   generateSFC	              支持 multi-robot 同步优化（生成路径约束）
// 几何辅助	    SolveEquationSystem 等	   用于路径可视性、障碍穿越路径判断

// 我们可以结合论文和源码来系统学习 environment.h 文件。这个文件是多机器人系统在进行路径规划
// 时的环境感知模块，其职责是提供地图障碍信息、可行性判断、形状膨胀、凸空间生成（SFC）等功能。
// 被 FormationPlanner, CoarsePathPlanner, LightweightProblem .h文件-等多个核心模块调用
#ifndef SRC_ENVIRONMENT_H
#define SRC_ENVIRONMENT_H
#include <vector>
#include <costmap_2d/costmap_2d.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ros/ros.h>

#include "math/polygon2d.h"
#include "planner_config.h"

#include "decomp_geometry/polyhedron.h"
#include "decomp_ros_msgs/PolyhedronArray.h"
#include <decomp_ros_utils/data_ros_utils.h>
#include <decomp_util/ellipsoid_decomp.h>

namespace formation_planner {

class Environment {
public:
  explicit Environment(std::shared_ptr<PlannerConfig> config): config_(std::move(config)) {}

  std::vector<math::Polygon2d> &polygons() { return polygons_; }
  std::vector<math::Vec2d> &points() { return points_; };
  std::vector<double> &heights() {return heights_; };

  struct EquationSystemResult {
    bool hasSolution;
    double x;
    double y;
  };
  // 在轨迹生成过程中，必须逐时间步检测路径与障碍是否碰撞
  // 检查的是机器人包围盒（AABox）、单点（pose）、布料顶点等
  bool CheckPoseCollision(double time, math::Pose pose) const;

  bool CheckVerticeCollision(double time, math::Pose pose) const;

  bool CheckHomotopyConstraints(double time, math::Pose pose, std::vector<std::vector<std::vector<double>>> hyperparam_set) const;

  bool CheckSpatialEnvelopes(double time, math::Pose pose) const;

  bool GenerateCorridorBox(double time, double x, double y, double radius, math::AABox2d &result) const;

  bool CheckBoxCollision(double time, const math::AABox2d &box) const;

  // 把 ROS costmap 转为 polygon 表示
  // 进行 obstacle inflation：加入机器人尺寸余量
  void UpdateCostmapObstacles(const costmap_2d::Costmap2D *costmap);
  std::vector<math::Vec2d> InflateObstacle(const std::vector<math::Vec2d>& vertices, double inflationRadius);
  
  // 用于直线交点求解，例如判断路径是否与障碍物边界相交（路径简化 & 同伦分析用）
  // 也用于 FK 模块中 slack/taut 判断条件几何构造
  EquationSystemResult SolveEquationSystem(double a1, double b1, double c1, double a2, double b2, double c2);
  
  // 第 IV 节强调：路径规划需保证轨迹在选定同伦类内，不能发生折叠/交叉
  // 第 V 节对每个机器人生成 SFC（Safe Flight Corridor），用于优化约束项（例如 Ax<b）
  void generateSFC(const std::vector<Eigen::Vector2d>& path, 
    const std::vector<math::Polygon2d>& obstacles, 
    const double bbox_width, 
    std::vector<std::vector<std::vector<double>>>& hPolys, 
    std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>>& keyPts, 
    std::vector<std::vector<math::Vec2d>>& poly_vertices_set);

  std::vector<Eigen::Vector2d> interpolatePoints(const Eigen::Vector2d& start, const Eigen::Vector2d& end, int num_points);

private:
  std::shared_ptr<PlannerConfig> config_;
  std::vector<math::Polygon2d> polygons_;  //多边形障碍
  std::vector<math::Vec2d> points_;        //点障碍
  std::vector<double> heights_;            //高度信息
};

}

#endif //SRC_ENVIRONMENT_H
